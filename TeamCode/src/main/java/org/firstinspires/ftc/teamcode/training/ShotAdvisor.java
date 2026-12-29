package org.firstinspires.ftc.teamcode.training;

import java.util.ArrayList;
import java.util.List;
import static java.lang.Math.*;

// Read-only experiment design. No Robot, motor, trajectory or prediction dependencies.
public final class ShotAdvisor {
    public static final class Target {
        public final Shot.Wheel wheel;
        public final String alliance, cell;
        public final double x, y, forward, left, seedFps;

        // Signed CELL in field inches; selected pivot in robot inches. Zero aim trim.
        public Target(Shot.Wheel wheel, String alliance, String cell, double x, double y,
                      double forward, double left, double seedFps) {
            this.wheel=wheel; this.alliance=alliance; this.cell=cell;
            this.x=x; this.y=y; this.forward=forward; this.left=left; this.seedFps=seedFps;
        }
    }

    public static final class Advice {
        public Shot.Wheel wheel;
        public String alliance, cell, reason;
        public double xIn, yIn, headingDeg;
        public int rangeIn, speedFps, trials, makes, nearby;
        public Double probability, low, high;
        public boolean supportedRange;
        private transient double score;
    }

    private static final int[] APPROACHES = {0,15,-15,30,-30,45,-45,60,-60};
    private static final int[] RANGES = {42,36,48,30,54,60,66,24,72,78,ShotCurve.MIN_RANGE_IN,ShotCurve.MAX_RANGE_IN};

    public static Advice choose(List<Shot> rows, List<Target> targets) {
        // Practice depth experiments have separate curves. Propose center aim only.
        List<Shot> center=new ArrayList<>();
        for (Shot s:rows) if (s.aimDepthIn==null || s.aimDepthIn==0) center.add(s);
        Advice best=null;
        for (Shot.Wheel wheel:Shot.Wheel.values()) {
            ShotCurve curve=null;
            for (Target target:targets) {
                if (target.wheel!=wheel || !Double.isFinite(target.seedFps) || target.seedFps<=0) continue;
                if (curve==null) curve=ShotCurve.fit(center,wheel);
                best=search(center,target,curve,best);
            }
        }
        return best;
    }

    // Compute the REAL pivot in F first. Reflecting the chassis first would reverse
    // handedness and put a nonzero robot-left pivot on the wrong side.
    static double[] canonicalPivot(Shot s) {
        if (s.xIn==null || s.yIn==null || s.headingDeg==null
                || !("Audience".equals(s.cell)||"Non-audience".equals(s.cell))
                || !("RED".equals(s.alliance)||"BLUE".equals(s.alliance))) return null;
        double h=toRadians(s.headingDeg);
        double px=s.xIn+s.pivotForwardIn*cos(h)-s.pivotLeftIn*sin(h);
        double py=s.yIn+s.pivotForwardIn*sin(h)+s.pivotLeftIn*cos(h);
        if (!Double.isFinite(px)||!Double.isFinite(py)) return null;
        // Canonical frame: +X audience, +Y blue. Signs belong to the CELL, not the bot.
        return new double[]{"Audience".equals(s.cell)?px:-px, "BLUE".equals(s.alliance)?py:-py};
    }

    private static Advice search(List<Shot> rows, Target t, ShotCurve curve, Advice best) {
        int sign="Audience".equals(t.cell)?1:-1;
        int wall="BLUE".equals(t.alliance)?1:-1;
        if (!("Audience".equals(t.cell)||"Non-audience".equals(t.cell))
                || !("RED".equals(t.alliance)||"BLUE".equals(t.alliance))
                || !(sign*t.x>0) || !("RED".equals(t.alliance)?t.y<0:t.y>0)
                || abs(t.forward)>12 || abs(t.left)>12) return best;
        List<double[]> covered=new ArrayList<>(), waiting=new ArrayList<>();
        for (Shot s:rows) {
            if (s.wheel!=t.wheel || (s.reviewed && !s.usable())) continue;
            double[] point=canonicalPivot(s);
            if (point!=null) (s.reviewed ? covered : waiting).add(point);
        }
        // Finite test commands, not measurement bins.
        int top=(int)floor(t.seedFps/2)*2;
        for (int range:RANGES) {
            ShotCurve.Row row=curve.at(range);
            List<Integer> probes=new ArrayList<>();
            for (int step=0;step<4;step++) {
                int speed=top-step*2;
                if (speed>0 && !pending(rows,t.wheel,range,speed)) probes.add(speed);
            }
            if (probes.isEmpty()) continue;
            for (int angle:APPROACHES) {
                // Put the firing pivot on the desired ray. Point robot forward at the CELL.
                double ux=sign*cos(toRadians(angle)), uy=wall*sin(toRadians(angle));
                double x=t.x+(range+t.forward)*ux-t.left*uy;
                double y=t.y+(range+t.forward)*uy+t.left*ux;
                // Conservative outer lanes: avoid the central supports and perimeter fixtures.
                if (!(sign*x>=41 && abs(x)<=50 && wall*y>0 && abs(y)<=50)) continue;
                double px=sign*(t.x+range*ux), py=wall*(t.y+range*uy);
                int nearby=0;
                boolean reserved=false;
                for (double[] p:waiting) if (hypot(px-p[0],py-p[1])<8) reserved=true;
                if (reserved) continue;
                for (double[] p:covered) if (hypot(px-p[0],py-p[1])<12) nearby++;
                for (int speed:probes) {
                    Advice a=rank(curve,row,range,speed,nearby);
                    if (best!=null && best.score>=a.score) continue;
                    a.wheel=t.wheel; a.alliance=t.alliance; a.cell=t.cell;
                    a.xIn=x; a.yIn=y; a.headingDeg=toDegrees(atan2(-uy,-ux));
                    best=a;
                }
            }
        }
        return best;
    }

    private static boolean pending(List<Shot> rows, Shot.Wheel wheel, int range, int speed) {
        for (Shot s:rows) {
            if (s.reviewed || s.wheel!=wheel || s.rangeIn==null || s.measuredFps==null) continue;
            if (ShotCurve.inRange(s.rangeIn) && abs(s.rangeIn-range)<ShotCurve.DISTANCE_RADIUS
                    && abs(s.measuredFps-speed)<ShotCurve.SPEED_RADIUS)
                return true;
        }
        return false;
    }

    private static Advice rank(ShotCurve curve, ShotCurve.Row row, int range, int speed, int nearby) {
        Advice a=new Advice();
        a.rangeIn=range; a.speedFps=speed; a.nearby=nearby;
        ShotCurve.Estimate e=curve.estimate(range,speed);
        a.supportedRange=row.target!=null;
        boolean supported=e!=null && e.supported;
        boolean neighbor=row.best!=null && row.best.supported && abs(row.best.speed-speed)<=2.5;
        if (e!=null) {
            a.trials=e.attempts; a.makes=e.makes; a.probability=e.probability;
            a.low=e.low; a.high=e.high;
        }

        // Heuristic points, not probabilities. Seek a second supported speed, not one lucky make.
        double width=a.trials==0 ? 1 : a.high-a.low;
        boolean promising=e!=null && e.probability>=.66 && !supported;
        a.score=3.0/(1+nearby) + 2*width + 1.0/(1+(e==null ? 0 : e.weight));
        if (a.supportedRange) a.score-=3;
        if (supported) a.score-=3;
        if (!a.supportedRange && !supported) {
            if (neighbor) a.score+=3;
            // Equivalent areas share a coverage penalty, so retain enough weight for replication.
            if (promising) a.score+=4;
            if (row==null || row.eligible==0) a.score+=.5;
        }
        if (a.trials>0 && a.high<=.5) a.score-=2;
        if (a.supportedRange) a.reason="Explore a range with a band";
        else if (neighbor && !supported) a.reason="Test beside a supported speed";
        else if (promising) a.reason="Repeat promising evidence";
        else if (row==null || row.eligible==0) a.reason="Explore an untested range";
        else if (a.trials==0) a.reason="Try an untested speed";
        else a.reason="Reduce uncertainty";
        return a;
    }
}
