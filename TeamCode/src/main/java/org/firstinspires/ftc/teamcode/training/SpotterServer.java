package org.firstinspires.ftc.teamcode.training;

import com.google.gson.Gson;
import fi.iki.elonen.NanoHTTPD;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;
import static fi.iki.elonen.NanoHTTPD.Response.Status.*;

// Owned by Shot Lab, never registered globally. No motor, upload or file endpoints.
public class SpotterServer extends NanoHTTPD {
    public interface Assets { String read(String name) throws IOException; }
    private final Assets assets;
    private final ShotLog log;
    private final Gson gson = new Gson();
    private final String session = UUID.randomUUID().toString();
    private final String mode;
    private volatile boolean closed;
    private volatile boolean collecting;
    private volatile long lastAckNanos;
    private volatile boolean storageFailed;

    // Only a client echoing a live feed version counts, not an open socket or a label.
    public boolean spotterPresent() {
        long ack = lastAckNanos;
        return !closed && collecting && ack != 0 && System.nanoTime() - ack < 1_500_000_000L;
    }

    public boolean storageFailed() { return storageFailed; }
    private volatile List<ShotAdvisor.Target> targets=java.util.Collections.emptyList();
    private volatile String adviceStatus="Waiting for Shot Lab";
    private volatile long context;
    private volatile String driver = "INIT", driverWheel = "POLLEN";
    private volatile double speedFps;
    private volatile boolean spinning;

    public void driverStatus(String source, String wheel, double fps, boolean running) {
        if (source.equals(driver) && wheel.equals(driverWheel) && fps == speedFps && spinning == running) return;
        driver = source;
        driverWheel = wheel;
        speedFps = fps;
        spinning = running;
        context++;
    }

    public void advise(String status,List<ShotAdvisor.Target> candidates) {
        targets=new ArrayList<>(candidates);
        adviceStatus=status;
        context++;
    }

    protected ShotAdvisor.Advice choose(List<Shot> rows) {
        return ShotAdvisor.choose(rows,targets);
    }

    protected String practiceArea() { return null; }

    public SpotterServer(String host, int port, Assets assets, ShotLog log, boolean fixture) {
        super(host,port);
        this.assets=assets;
        this.log=log;
        mode=fixture ? "fixture" : log.practiceOnly() ? "practice" : "robot";
        collecting=!"robot".equals(mode);
    }

    public void started() { collecting=true; }

    @Override public void stop() {
        closed=true;
        super.stop();
    }

    private Response reply(Response.Status status,String type,String body) {
        Response r = newFixedLengthResponse(status,type+"; charset=UTF-8",body);
        r.addHeader("Cache-Control","no-store");
        r.addHeader("X-Frame-Options","DENY");
        r.addHeader("X-Content-Type-Options","nosniff");
        r.addHeader("Content-Security-Policy","default-src 'self'; style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'");
        return r;
    }

    protected void simulate(Map<String,String> args) throws IOException {
        throw new IllegalArgumentException();
    }

    @Override public Response serve(IHTTPSession request) {
        String path=request.getUri();
        try {
            if (closed) return reply(GONE,"text/plain","Stopped");
            if (request.getMethod()==Method.GET) {
                if (path.equals("/")) return reply(OK,"text/html",assets.read("index.html"));
                if (path.equals("/app.js")) return reply(OK,"application/javascript",assets.read("app.js"));
                if (path.equals("/style.css")) return reply(OK,"text/css",assets.read("style.css"));
                if (path.equals("/mode")) return reply(OK,"text/plain",mode);
            }
            Map<String,String> h=request.getHeaders();
            Map<String,String> args=new HashMap<>();
            for (Map.Entry<String,List<String>> entry:request.getParameters().entrySet()) {
                if (entry.getValue().size()!=1) throw new IllegalArgumentException();
                args.put(entry.getKey(),entry.getValue().get(0));
            }
            if (path.equals("/feed") && request.getMethod()==Method.GET) {
                String since = args.get("since");
                if (collecting && session.equals(h.get("x-spotter-session"))
                        && since != null && since.startsWith(session + ":true:")
                        && since.endsWith(":" + log.revision()))
                    lastAckNanos = System.nanoTime();
                return feed(since);
            }
            if (request.getMethod()!=Method.POST || !session.equals(h.get("x-spotter-session")))
                return reply(FORBIDDEN,"text/plain","Session changed");
            if (path.equals("/simulate") && log.practiceOnly()) {
                simulate(args);
            } else if (path.equals("/run") && log.selectable()) {
                if (args.size()!=3 || args.get("id")==null) throw new IllegalArgumentException();
                if (closed || !log.selectRun(args.get("id"),flag(args.get("include")),Long.parseLong(args.get("revision"))))
                    return reply(CONFLICT,"text/plain","Run not changed. Stop the shooter and refresh the list.");
            } else if (path.equals("/label")) {
                if (args.size()!=6) throw new IllegalArgumentException();
                Shot.Outcome outcome=Shot.Outcome.valueOf(args.get("outcome"));
                Shot.Note note=Shot.Note.valueOf(args.get("note"));
                boolean up=flag(args.get("up")), done=flag(args.get("done"));
                if (!done && outcome!=Shot.Outcome.UNKNOWN) throw new IllegalArgumentException();
                long edited=Long.parseLong(args.get("edited"));
                Shot found=null;
                for (Shot shot:log.snapshot()) if (shot.id.equals(args.get("id"))) found=shot;
                if (found==null || found.editedMs!=edited || closed || !log.review(found,outcome,note,up,done))
                    return reply(CONFLICT,"text/plain","Shot changed. Review the latest label.");
            } else return reply(NOT_FOUND,"text/plain","Not available");
            return feed(null);
        } catch (IllegalArgumentException | NullPointerException ex) {
            return reply(BAD_REQUEST,"text/plain","Invalid entry");
        } catch (IOException ex) {
            storageFailed = true;
            return reply(INTERNAL_ERROR,"text/plain","Storage error. Check Shot Lab.");
        }
    }

    private static boolean flag(String s) {
        if (!"true".equals(s) && !"false".equals(s)) throw new IllegalArgumentException();
        return Boolean.parseBoolean(s);
    }

    private Response feed(String since) {
        boolean active=collecting;
        long revision=log.revision();
        String version=session+":"+active+":"+context+":"+revision;
        // NanoHTTPD gzips text even for empty responses. A 204 must have no body.
        if (version.equals(since)) return reply(NO_CONTENT,"application/octet-stream","");
        List<Shot> rows;
        Set<String> excluded;
        synchronized (log) {
            rows=log.snapshot();
            excluded=log.excludedRuns();
        }
        List<Shot> selected=new ArrayList<>(rows);
        selected.removeIf(s->excluded.contains(s.runId));
        Map<String,Object> data=new HashMap<>();
        data.put("session",session);
        data.put("mode",mode);
        data.put("collecting",active);
        data.put("version",version);
        data.put("revision",revision);
        if (log.practiceOnly()) data.put("practiceArea",practiceArea());
        data.put("cellXIn",ShotGeometry.CELL_X);
        data.put("cellYIn",ShotGeometry.CELL_Y);
        data.put("bad",log.unreadable());
        data.put("shots",rows);
        if (log.selectable()) {
            data.put("currentRun",log.currentRun);
            data.put("excludedRuns",excluded);
            data.put("runLocked",log.locked());
            data.put("driver",driver);
            data.put("driverWheel",driverWheel);
            data.put("speedFps",speedFps);
        }
        if (active) {
            ShotAdvisor.Advice advice=choose(selected);
            if (advice!=null) data.put("advice",advice);
            else data.put("adviceStatus",targets.isEmpty()?adviceStatus:"Review queued shots or check field clearance");
        }
        List<Boolean> usable=new ArrayList<>();
        List<String> reasons=new ArrayList<>();
        for (Shot s:rows) {
            String reason=excluded.contains(s.runId) ? "Run excluded" : s.exclusionReason();
            usable.add(reason==null);
            reasons.add(reason);
        }
        if (log.selectable()) data.put("reasons",reasons);
        data.put("usable",usable);
        for (int depth=0; depth<=(log.practiceOnly()?9:0); depth+=3) {
            List<Shot> group=new ArrayList<>();
            for (Shot s:selected) if (!log.practiceOnly() || s.aimDepthIn!=null && s.aimDepthIn==depth) group.add(s);
            for (Shot.Wheel w:Shot.Wheel.values()) data.put(w.name()+depth,ShotCurve.fit(group,w).chartRows());
        }
        return reply(OK,"application/json",gson.toJson(data));
    }
}
