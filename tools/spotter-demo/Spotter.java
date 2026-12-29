import org.firstinspires.ftc.teamcode.training.*;
import java.awt.Desktop;
import java.io.IOException;
import java.net.URI;
import java.nio.file.*;
import java.util.Map;

public final class Spotter {
    static String asset(String name) throws IOException {
        return Files.readString(Path.of("../../TeamCode/src/main/assets/spotter",name));
    }

    static final class Driver extends SpotterServer {
        final Practice driver = new Practice(new java.util.Random());
        final ShotLog memory;
        private volatile String area;
        Driver(ShotLog memory,int port) {
            super("127.0.0.1",port,Spotter::asset,memory,false);
            this.memory=memory;
            select("RED Audience");
        }

        private void select(String choice) {
            var available=Practice.targets().stream()
                    .filter(t->(t.alliance+" "+t.cell).equals(choice)).toList();
            if (available.isEmpty()) throw new IllegalArgumentException();
            area=choice;
            advise("",available);
        }

        @Override protected String practiceArea() { return area; }

        @Override protected void simulate(Map<String,String> args) throws IOException {
            synchronized (memory) {
                if (args.size()==2 && "area".equals(args.get("action"))) {
                    select(args.get("area"));
                    return;
                }
                if (args.size()!=3 || !area.equals(args.get("area"))
                        || !Long.toString(memory.revision()).equals(args.get("revision")))
                    throw new IllegalArgumentException("Refresh the practice feed");
                if ("starter".equals(args.get("action"))) driver.starter(memory,area);
                else if ("one".equals(args.get("action"))) {
                    var advice=choose(memory.snapshot());
                    if (advice==null) throw new IllegalArgumentException();
                    memory.append(driver.attempt(memory,advice));
                } else throw new IllegalArgumentException("Refresh the practice feed");
            }
        }
    }

    public static void main(String[] args) throws Exception {
        boolean fixture=args.length>0 && args[0].equals("fixture");
        SpotterServer server;
        ShotLog journal=null;
        if(fixture) {
            var file=Files.createTempFile(Path.of("build"),"test-hub-",".jsonl").toFile();
            file.deleteOnExit();
            // Exercise the same journal and HTTP routes; never read a robot file.
            var dip=Shot.create();
            dip.timeMs=System.currentTimeMillis()-1800000;
            dip.wheel=Shot.Wheel.POLLEN;
            dip.source="DIP";
            dip.alliance="BLUE";
            dip.cell="Non-audience";
            // Reserve the first feasible 36 in pollen probe, so a correction changes advice.
            dip.xIn=-20-40/Math.sqrt(2);
            dip.yIn=12+40/Math.sqrt(2);
            dip.headingDeg=-45.0;
            dip.pollenForwardIn=4.0;
            dip.pivotForwardIn=4.0;
            dip.nectarForwardIn=-4.0;
            dip.pollenLeftIn=dip.nectarLeftIn=0.0;
            dip.pollenCommandDeg=dip.nectarCommandDeg=0.0;
            dip.rangeIn=36.0;
            dip.aimErrorDeg=0.0;
            dip.upConfirmed=false;
            dip.targetFps=42;
            dip.measuredFps=42.0;
            dip.steadyFps=42.0;
            dip.preDipFps=41.5;
            dip.trace=new double[][]{{-300,42},{-225,42},{-150,42},{-40,41.5},{0,35},{80,37},{200,40},{310,42}};
            new ShotLog(file).append(dip);
            var log=new ShotLog(file);
            journal=log;
            log.enableRunSelection(java.util.Collections.emptySet(),ids->{});
            var s=Shot.create();
            s.wheel=Shot.Wheel.NECTAR;
            s.timeMs=System.currentTimeMillis();
            s.source="FEED_ONLY";
            log.append(s);
            server=new SpotterServer("127.0.0.1",18182,Spotter::asset,log,true);
            server.driverStatus("Manual","POLLEN",46.75,false);
            server.advise("",java.util.List.of(new ShotAdvisor.Target(
                    Shot.Wheel.POLLEN,"BLUE","Non-audience",-20,12.0,4,0,46.75)));
        } else server=new Driver(new ShotLog(),args.length==0 ? 0 : 18181);
        server.start(3000,false);
        var uri=URI.create("http://127.0.0.1:"+server.getListeningPort()+"/");
        System.out.println("Shot Spotter · "+(fixture?"TEST FIXTURE":"PRACTICE")+" · "+uri+"   Close console to stop.");
        if(args.length==0 && Desktop.isDesktopSupported()) Desktop.getDesktop().browse(uri);
        if (fixture) {
            // Stand in for OpMode events; there is intentionally no HTTP injection endpoint.
            var input=new java.util.Scanner(System.in);
            while(input.hasNextLine()) {
                String action=input.nextLine();
                if ("spin".equals(action) || "manual".equals(action)) {
                    boolean spin="spin".equals(action);
                    journal.setSpinning(spin);
                    server.driverStatus(spin?"Follow · provisional":"Manual","POLLEN",spin?45.94:46.75,spin);
                    continue;
                }
                if ("hold".equals(action)) {
                    server.advise("Check field pose",java.util.List.of());
                    continue;
                }
                if ("switch".equals(action)) {
                    server.advise("",java.util.List.of(new ShotAdvisor.Target(
                            Shot.Wheel.NECTAR,"BLUE","Audience",20,12.0,-4,0,46.75)));
                    continue;
                }
                if (!"event".equals(action) && !"different".equals(action)) continue;
                var event=Shot.create();
                event.wheel=Shot.Wheel.NECTAR;
                event.source="MANUAL";
                event.timeMs=System.currentTimeMillis();
                if ("different".equals(action)) {
                    event.alliance="BLUE";
                    event.cell="Audience";
                    event.xIn=40.0;
                    event.yIn=12.0;
                    event.headingDeg=180.0;
                    event.rangeIn=24.0;
                    event.aimErrorDeg=0.0;
                    event.upConfirmed=true;
                    event.targetFps=38;
                    event.measuredFps=37.8;
                }
                journal.append(event);
            }
            server.stop();
        }
    }
}
