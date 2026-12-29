import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.ShotAdvisor;
import java.util.List;
import java.util.ArrayList;
import org.firstinspires.ftc.teamcode.training.ShotDetector;
import org.firstinspires.ftc.teamcode.training.ShotLog;
import java.io.IOException;
import java.util.Random;
import static java.lang.Math.*;
import static org.firstinspires.ftc.teamcode.training.ShotGeometry.*;

final class Practice {
    private final Random random;
    private static final String[] MISSES = {
        "Hit the side and fell out", "Landed short", "Went long", "Wide left",
        "Wide right", "Went high", "Went low", "Bounced back out"
    };

    Practice(Random random) { this.random = random; }

    private double between(double lo, double hi) {
        return lo + (hi-lo)*random.nextDouble();
    }

    private static double wrap(double degrees) {
        return toDegrees(atan2(sin(toRadians(degrees)), cos(toRadians(degrees))));
    }

    // Use the turret's own pivot, not the robot center, for the commanded turn.
    private static double command(Shot s, double forward, Mouth.Point aim) {
        double x = s.xIn + forward*cos(toRadians(s.headingDeg));
        double y = s.yIn + forward*sin(toRadians(s.headingDeg));
        double required = wrap(toDegrees(atan2(aim.y()-y, aim.x()-x)) - s.headingDeg);
        return max(-15, min(15, required+s.trimDeg));
    }

    private void place(Shot s, boolean starter, String area) {
        boolean red = starter ? area.startsWith("RED ") : random.nextBoolean();
        boolean audience = starter ? area.endsWith(" Audience") : random.nextBoolean();
        s.alliance = red ? "RED" : "BLUE";
        s.cell = audience ? "Audience" : "Non-audience";
        s.aimDepthIn = starter || random.nextDouble()<.8 ? 0.0 : 3.0*(1+random.nextInt(3));
        s.pollenForwardIn = POLLEN_FORWARD;
        s.nectarForwardIn = NECTAR_FORWARD;
        s.pollenLeftIn = s.nectarLeftIn = 0.0;
        boolean pollen = s.wheel == Shot.Wheel.POLLEN;
        s.pivotForwardIn = pollen ? POLLEN_FORWARD : NECTAR_FORWARD;
        var center = Mouth.aim(red, audience, 0);
        var aim = Mouth.aim(red, audience, s.aimDepthIn);
        // Sample the release, then back out the chassis center. Keep room for the body.
        do {
            // Repeat a useful range often enough to accumulate evidence across approaches.
            s.rangeIn = starter ? between(41.8,42.2) : random.nextDouble()<.35 ? between(39.1,44.9)
                    : between(ShotCurve.MIN_RANGE_IN,ShotCurve.MAX_RANGE_IN);
            double approach = toRadians(starter ? (red?-1:1)*between(20,60) : between(-67,67));
            double rx = center.x() + (audience ? 1 : -1)*s.rangeIn*cos(approach);
            double ry = center.y() + s.rangeIn*sin(approach);
            double bearing = toDegrees(atan2(aim.y()-ry,aim.x()-rx));
            double yaw = !starter && random.nextDouble()<.12 ? between(-24,24) : between(-14,14);
            s.headingDeg = wrap(bearing+yaw);
            s.xIn = rx-s.pivotForwardIn*cos(toRadians(s.headingDeg));
            s.yIn = ry-s.pivotForwardIn*sin(toRadians(s.headingDeg));
            s.requiredDeg = wrap(bearing-s.headingDeg);
        } while (starter ? abs(s.xIn)<41 || abs(s.xIn)>50 || abs(s.yIn)>50
                         : abs(s.xIn)>59 || abs(s.yIn)>59);
        s.trimDeg = between(-2,2);
        s.pollenCommandDeg = command(s,POLLEN_FORWARD,aim);
        s.nectarCommandDeg = command(s,NECTAR_FORWARD,aim);
        s.commandedDeg = pollen ? s.pollenCommandDeg : s.nectarCommandDeg;
        s.aimErrorDeg = wrap(s.commandedDeg-s.requiredDeg);
    }

    private void trace(Shot s) {
        // Script both channels for the detector; these are not physical current measurements.
        ShotDetector detector = new ShotDetector(s.wheel);
        double loss = between(.14,.31);
        double decay = between(5,9) + (s.wheel==Shot.Wheel.NECTAR ? 2 : 0);
        s.trace = new double[46][2];
        // Keep confirmation at t=0: pollen needs a second low sample.
        int dipStart = s.wheel == Shot.Wheel.POLLEN ? 9 : 10;
        int hit = -1;
        for (int i=0; i<s.trace.length; i++) {
            int k = i-dipStart;
            double fps = k<0 ? s.measuredFps + .055*sin(k+1)
                    : s.targetFps*(1-loss*exp(-max(0,k-1)/decay)*(k==0?.8:1));
            double syntheticAmps = k == 0 ? 4.5 : 2.0;
            if (detector.sample(i*20,true,s.targetFps,fps,syntheticAmps)) hit=i;
            s.trace[i][1] = fps;
        }
        if (hit<1) throw new IllegalStateException("Practice dip not detected");
        for(int i=0;i<s.trace.length;i++) s.trace[i][0]=(i-hit)*20;
        double fpsPerRpm = PI*96/304.8/60;
        s.targetRpm = s.targetFps/fpsPerRpm;
        s.measuredRpm = s.measuredFps/fpsPerRpm;
        s.impactRpm = s.trace[hit][1]/fpsPerRpm;
    }

    // Cues stand in for the spotter's view, never for a label or a predicted crossing.
    private String cue(Shot s, double nominal) {
        double roll = random.nextDouble();
        if (roll<.05) return "View blocked";
        if (roll<.08) {
            s.upConfirmed = false;
            return random.nextBoolean() ? "Hive was tipping" : "Cell was down";
        }
        double chance = .78 - .07*abs(s.measuredFps-nominal) - .07*abs(s.aimErrorDeg);
        if (random.nextDouble()<chance) return random.nextBoolean() ? "Settled inside" : "Stayed inside";
        return MISSES[random.nextInt(MISSES.length)];
    }

    static List<ShotAdvisor.Target> targets() {
        List<ShotAdvisor.Target> targets=new ArrayList<>();
        for (Shot.Wheel wheel:Shot.Wheel.values()) {
            for (boolean red:new boolean[]{true,false}) for (boolean audience:new boolean[]{true,false}) {
                var center=Mouth.aim(red,audience,0);
                targets.add(new ShotAdvisor.Target(wheel,red?"RED":"BLUE",audience?"Audience":"Non-audience",
                        center.x(),center.y(),wheel==Shot.Wheel.POLLEN ? POLLEN_FORWARD : NECTAR_FORWARD,0,46.75));
            }
        }
        return targets;
    }

    Shot attempt(ShotLog memory, ShotAdvisor.Advice a) {
        if (!memory.practiceOnly()) throw new IllegalArgumentException("Practice only");
        return generate(memory,a.wheel,-1,a,null);
    }

    // Unconstrained draws retained for the distribution and detector stress checks.
    Shot next(ShotLog memory) {
        return generate(memory,random.nextBoolean() ? Shot.Wheel.POLLEN : Shot.Wheel.NECTAR,-1,null,null);
    }

    void starter(ShotLog memory, String area) throws IOException {
        if (!memory.practiceOnly() || memory.size()!=0) throw new IllegalArgumentException("Start a new session");
        Shot.Wheel wheel = random.nextBoolean() ? Shot.Wheel.POLLEN : Shot.Wheel.NECTAR;
        for (int i=0;i<10;i++) memory.append(generate(memory,wheel,i,null,area));
    }

    private Shot generate(ShotLog memory, Shot.Wheel wheel, int starterIndex, ShotAdvisor.Advice a, String area) {
        boolean starter = starterIndex>=0;
        Shot s = Shot.create();
        s.source = "SIMULATION";
        s.timeMs = System.currentTimeMillis();
        s.wheel = wheel;
        s.upConfirmed = true;
        if (a==null) place(s,starter,area);
        else {
            s.alliance=a.alliance;
            s.cell=a.cell;
            s.aimDepthIn=0.0;
            s.xIn=a.xIn;
            s.yIn=a.yIn;
            s.headingDeg=a.headingDeg;
            s.pollenForwardIn=POLLEN_FORWARD;
            s.nectarForwardIn=NECTAR_FORWARD;
            s.pollenLeftIn=s.nectarLeftIn=0.0;
            s.pivotForwardIn=wheel==Shot.Wheel.POLLEN ? POLLEN_FORWARD : NECTAR_FORWARD;
            var center=Mouth.aim("RED".equals(s.alliance),"Audience".equals(s.cell),0);
            double dx=center.x()-s.xIn-s.pivotForwardIn*cos(toRadians(s.headingDeg));
            double dy=center.y()-s.yIn-s.pivotForwardIn*sin(toRadians(s.headingDeg));
            s.rangeIn=hypot(dx,dy);
            s.requiredDeg=wrap(toDegrees(atan2(dy,dx))-s.headingDeg);
            s.pollenCommandDeg=command(s,POLLEN_FORWARD,center);
            s.nectarCommandDeg=command(s,NECTAR_FORWARD,center);
            s.commandedDeg=wheel==Shot.Wheel.POLLEN ? s.pollenCommandDeg : s.nectarCommandDeg;
            s.aimErrorDeg=wrap(s.commandedDeg-s.requiredDeg);
        }
        s.releaseHeightIn = round(between(15,17)*10)/10.0;
        s.elevationDeg = round(between(68,72)*10)/10.0;
        s.transfer = round(between(.40,.44)*100)/100.0;
        // Illustrative speed prior, independent of the displayed trajectory solver.
        double nominal = 38 + .16*(s.rangeIn-30) + .2*s.aimDepthIn + (wheel==Shot.Wheel.NECTAR ? 1 : 0);
        if (starter) {
            // Repeat two test speeds at a fixed mark; leave the last call to the spotter.
            s.targetFps = starterIndex<5 ? 40 : 42;
            s.practiceCue = "Settled inside";
            if (starterIndex<9) {
                s.outcome = Shot.Outcome.SUCCESS;
                s.note = Shot.Note.SETTLED;
            }
        } else {
            var group = memory.snapshot().stream().filter(t->s.aimDepthIn.equals(t.aimDepthIn)).toList();
            double base = ShotCurve.fit(group,wheel).predict(s.rangeIn);
            if (Double.isFinite(base)) s.modelFps = base;
            s.following = a==null && s.modelFps!=null && abs(s.aimErrorDeg)<=ShotCurve.MAX_AIM_ERROR_DEG;
            s.explorationFps = s.following ? between(-2,2) : 0;
            s.targetFps = a!=null ? a.speedFps : s.following ? base+s.explorationFps : nominal + between(-4,4);
        }
        s.measuredFps = s.targetFps + (starter ? between(-.06,.06) : between(-.45,.45));
        if (!starter) s.practiceCue = cue(s,nominal);
        trace(s);
        return s;
    }
}
