package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.subsystem.PollenBar;

public final class CellGateCheck {
    private static void frame(CellGate g, int id, long ms, double stamp, double height) {
        g.clearFrame();
        // Inverse of 45 degree assumed pitch, apparent 50 in forward.
        for (int i=0; i<2; i++)
            g.observe(id+i, i == 0 ? -6.5 : -2.75, (43-(height-3))/Math.sqrt(2),
                    (43+(height-3))/Math.sqrt(2));
        g.resolve(ms, stamp, 20);
    }

    // Replay recorded min/max geometry; the CSV lacks image timestamps and individual corners.
    private static void replay(String path) throws Exception {
        CellGate g = new CellGate(Robot.Alliance.RED, true);
        int held = 0;
        try (java.io.BufferedReader in = new java.io.BufferedReader(new java.io.FileReader(path))) {
            java.util.List<String> h = java.util.Arrays.asList(in.readLine().split(","));
            String line;
            while ((line = in.readLine()) != null) {
                String[] r = line.split(",");
                if (!r[h.indexOf("wheel")].equals("POLLEN") || !Boolean.parseBoolean(r[h.indexOf("enabled")])) continue;
                long ms = Long.parseLong(r[h.indexOf("videoMs")]);
                int tags = Integer.parseInt(r[h.indexOf("matchingTags")]);
                g.clearFrame();
                for (int i=0; i<tags; i++) {
                    double f = Double.parseDouble(r[h.indexOf("tagForwardIn")]) - 7;
                    double z = Double.parseDouble(r[h.indexOf(i == 0 ? "tagMinZIn" : "tagMaxZIn")]) - 3;
                    g.observe(34+i, Double.parseDouble(r[h.indexOf("tagAbsRightIn")]),
                            (f-z)/Math.sqrt(2), (f+z)/Math.sqrt(2));
                }
                g.resolve(ms, ms+1, Long.parseLong(r[h.indexOf("cameraAgeMs")]));
                if (r[h.indexOf("feedGate")].contains("Lost UP")) {
                    assert g.open() && g.status().startsWith("Held UP") : ms;
                    held++;
                }
            }
        }
        assert held == 4;
        System.out.println("Red Auto: retained UP at all four recorded one-tag interruptions");
    }

    public static void main(String[] args) throws Exception {
        if (args.length > 0) replay(args[0]);
        for (int id : new int[]{30,34,38,42}) {
            CellGate g = new CellGate(id < 38 ? Robot.Alliance.RED : Robot.Alliance.BLUE,
                    id == 34 || id == 38);
            for (int t=0; t<=350; t+=50) {
                frame(g, id, t, t+1, 32);
                assert !g.open();
            }
            for (int t=400; t<=700; t+=50) {
                frame(g, id, t, t+1, 44);
                assert g.open() == (t>=650);
            }
            frame(g, id, 850, 701, 44);
            assert g.open() && g.status().startsWith("Held UP");
            for (int t=900; t<=1300; t+=50) frame(g,id==42?30:id+4,t,t+1,44);
            assert g.open();
            for (int t=1400; t<=1700; t+=50) frame(g,id,t,t+1,44);
            assert g.open();
            g.resolve(1710,1701,250);
            assert g.open();
            g.cameraFault();
            assert g.open();
            g.clearFrame();
            g.observe(id,0,0,0);
            g.observe(id+1,0,0,0);
            g.resolve(1800,1801,1);
            assert g.open();
            for (int t=1900; t<=2300; t+=50) frame(g,id,t,t+1,40);
            assert !g.open();
            g.reset();
            assert !g.open();
            g.update(3000, null);
            assert !g.open();
        }
        // Red C1 measured camera-space translations (m); frame times here are synthetic.
        CellGate red = new CellGate(Robot.Alliance.RED, true);
        PreloadAuto auto = new PreloadAuto(Robot.Alliance.RED, PreloadAuto.Plan.UP);
        auto.start(true, 0);
        for (int t = 0; t <= 250; t += 50) {
            red.clearFrame();
            red.observe(34, -.199009/.0254, .035801/.0254, 1.494857/.0254);
            red.observe(35, -.111072/.0254, .036668/.0254, 1.517872/.0254);
            red.observe(36, .023202/.0254, .035641/.0254, 1.521875/.0254);
            red.resolve(t, t+1, 10);
            auto.tick(t, auto.start, true, true, 1, red.open());
            assert auto.feed() == (t == 250);
        }
        red.update(300, null);
        auto.tick(300, auto.start, true, true, 1, red.open());
        assert red.open() && auto.feed();
        frame(red,34,330,331,38);
        auto.tick(330, auto.start, true, true, 1, red.open());
        assert !red.open() && !auto.feed();
        for (int t = 350; t <= 700; t += 50) {
            red.clearFrame();
            for (int i=34; i<=35; i++) red.observe(i, 0, -3/Math.sqrt(2), 79/Math.sqrt(2));
            red.resolve(t, t+1, 10);
            assert !red.open() && red.status().contains("Forward");
        }
        assert !PollenBar.validPair(-1,.5) && !PollenBar.validPair(.5,.5);
        assert PollenBar.validPair(.8,.2) && PollenBar.validPair(.1,.6);
        assert !PollenBar.validPair(Double.NaN,.4);
        System.out.println("Four clusters: low, stable high, frozen, wrong, stale, zero pose and transition; bar bounds passed");
    }
}
