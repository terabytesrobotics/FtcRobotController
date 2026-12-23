package org.firstinspires.ftc.teamcode.training;

import com.google.gson.Gson;
import fi.iki.elonen.NanoHTTPD;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;
import static fi.iki.elonen.NanoHTTPD.Response.Status.*;

// Owned by Shot Lab, never registered globally. No motor, upload or file endpoints.
public class SpotterServer extends NanoHTTPD {
    public interface Assets { String read(String name) throws IOException; }
    private final Assets assets;
    private final ShotLog log;
    private final Gson gson = new Gson();
    private final String session = UUID.randomUUID().toString();
    private final String pin;
    private final String mode;
    private volatile boolean closed;
    private volatile boolean collecting;
    private volatile List<ShotAdvisor.Target> targets=java.util.Collections.emptyList();
    private volatile String adviceStatus="Waiting for Shot Lab";
    private volatile long context;

    public void advise(String status,List<ShotAdvisor.Target> candidates) {
        targets=new ArrayList<>(candidates);
        adviceStatus=status;
        context++;
    }

    protected ShotAdvisor.Advice choose(List<Shot> rows) {
        return ShotAdvisor.choose(rows,targets);
    }

    protected String practiceArea() { return null; }

    public SpotterServer(String host, int port, Assets assets, ShotLog log, String pin, boolean fixture) {
        super(host,port);
        this.assets=assets;
        this.log=log;
        this.pin=pin;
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
            if (!pin.equals(h.get("x-spotter-pin"))) return reply(UNAUTHORIZED,"text/plain","Pair again");
            Map<String,String> args=new HashMap<>();
            for (Map.Entry<String,List<String>> entry:request.getParameters().entrySet()) {
                if (entry.getValue().size()!=1) throw new IllegalArgumentException();
                args.put(entry.getKey(),entry.getValue().get(0));
            }
            if (path.equals("/feed") && request.getMethod()==Method.GET) {
                return feed(args.get("since"));
            }
            if (request.getMethod()!=Method.POST || !session.equals(h.get("x-spotter-session")))
                return reply(FORBIDDEN,"text/plain","Session changed");
            if (path.equals("/simulate") && log.practiceOnly()) {
                simulate(args);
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
        List<Shot> rows=log.snapshot();
        Map<String,Object> data=new HashMap<>();
        data.put("session",session);
        data.put("mode",mode);
        data.put("collecting",active);
        data.put("version",version);
        data.put("revision",revision);
        if (log.practiceOnly()) data.put("practiceArea",practiceArea());
        data.put("bad",log.unreadable());
        data.put("shots",rows);
        if (active) {
            ShotAdvisor.Advice advice=choose(rows);
            if (advice!=null) data.put("advice",advice);
            else data.put("adviceStatus",targets.isEmpty()?adviceStatus:"Review queued shots or check field clearance");
        }
        List<Boolean> usable=new ArrayList<>();
        for (Shot s:rows) usable.add(s.usable());
        data.put("usable",usable);
        for (int depth=0; depth<=(log.practiceOnly()?9:0); depth+=3) {
            List<Shot> group=new ArrayList<>();
            for (Shot s:rows) if (!log.practiceOnly() || s.aimDepthIn!=null && s.aimDepthIn==depth) group.add(s);
            for (Shot.Wheel w:Shot.Wheel.values()) data.put(w.name()+depth,ShotCurve.fit(group,w).rows);
        }
        return reply(OK,"application/json",gson.toJson(data));
    }
}
