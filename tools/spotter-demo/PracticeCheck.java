import java.util.HashSet;
import java.util.Random;
import org.firstinspires.ftc.teamcode.training.*;
import static java.lang.Math.*;

public final class PracticeCheck {
    private static void adaptive(Practice driver) throws Exception {
        var log = new ShotLog();
        var targets = Practice.targets();
        var first = ShotAdvisor.choose(log.snapshot(),targets);
        assert first.trials==0 && first.low==null && !first.supportedRange;
        assert ShotAdvisor.choose(log.snapshot(),java.util.List.of())==null;
        for (var t:targets) {
            var a=ShotAdvisor.choose(log.snapshot(),java.util.List.of(t));
            assert a!=null && a.wheel==t.wheel && a.cell.equals(t.cell) && a.alliance.equals(t.alliance);
            assert abs(a.xIn)>=41 && abs(a.xIn)<=50 && abs(a.yIn)<=50;
            assert signum(a.xIn)==signum(t.x) && signum(a.yIn)==signum(t.y);
            if (a.wheel==first.wheel) {
                assert abs(abs(a.xIn)-abs(first.xIn))<1e-8;
                assert abs(abs(a.yIn)-abs(first.yIn))<1e-8;
                assert abs(cos(toRadians(a.headingDeg))*signum(t.x)-cos(toRadians(first.headingDeg)))<1e-8;
                assert abs(sin(toRadians(a.headingDeg))*signum(t.y)+sin(toRadians(first.headingDeg)))<1e-8;
            }
            Shot s=driver.attempt(log,a);
            assert abs(s.rangeIn-a.rangeIn)<1e-8 && abs(s.aimErrorDeg)<1e-8;
            assert abs(s.commandedDeg)<1e-8 && !s.usable() && !s.reviewed;
        }
        var s=driver.attempt(log,first);
        log.append(s);
        var waiting=ShotAdvisor.choose(log.snapshot(),targets);
        assert waiting.wheel!=first.wheel || waiting.rangeIn!=first.rangeIn || waiting.speedFps!=first.speedFps;
        assert log.fit(first.wheel).at(first.rangeIn).eligible==0;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.WRONG_CELL,true);
        assert ShotAdvisor.choose(log.snapshot(),targets).trials==0;
        log.label(0,Shot.Outcome.UNKNOWN,Shot.Note.UNKNOWN,true);
        assert ShotAdvisor.choose(log.snapshot(),targets).xIn==first.xIn;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        var made=ShotAdvisor.choose(log.snapshot(),targets);
        assert made.trials==1 && made.makes==1 && made.low!=null;
        assert made.nearby==1; // The other three mirror images aren't novel locations.
        log.label(0,Shot.Outcome.FAILURE,Shot.Note.HIGH,true);
        var miss=ShotAdvisor.choose(log.snapshot(),targets);
        assert miss.rangeIn!=made.rangeIn || miss.speedFps!=made.speedFps || miss.wheel!=made.wheel;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        assert ShotAdvisor.choose(log.snapshot(),targets).xIn==made.xIn;

        // Deliberately supply known test labels, ignoring practice cues and flight predictions.
        for(int i=1;i<200;i++) {
            var a=ShotAdvisor.choose(log.snapshot(),targets);
            var shot=driver.attempt(log,a);
            assert shot.targetFps==a.speedFps && abs(shot.rangeIn-a.rangeIn)<1e-8;
            assert !shot.usable() && shot.outcome==Shot.Outcome.UNKNOWN;
            log.append(shot);
            log.label(i,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
            if (!Double.isFinite(log.fit(a.wheel).predict(a.rangeIn))) continue;
            var learned=ShotAdvisor.choose(log.snapshot(),targets);
            assert !learned.supportedRange;
            var before=log.fit(a.wheel).estimate(a.rangeIn,shot.measuredFps);
            log.label(i,Shot.Outcome.FAILURE,Shot.Note.LOW,true);
            var after=log.fit(a.wheel).estimate(a.rangeIn,shot.measuredFps);
            assert after.probability<before.probability && after.makes==before.makes-1;
            assert after.attempts==before.attempts;
            log.label(i,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
            assert log.fit(a.wheel).estimate(a.rangeIn,shot.measuredFps).probability==before.probability;
            System.out.println("Adaptive: first supported range after "+log.size()+" controlled makes; correction and undo passed");
            return;
        }
        throw new AssertionError("Never reached a supported band");
    }

    public static void main(String[] args) throws Exception {
        adaptive(new Practice(new Random(17)));
        var driver = new Practice(new Random(2026));
        var memory = new ShotLog();
        var cues = new HashSet<String>();
        var depths = new HashSet<Double>();
        var headings = new HashSet<Integer>();
        var speeds = new HashSet<Integer>();
        int[] counts = new int[8];
        int limited=0, center=0, unconfirmed=0;
        double minRange=100, maxRange=0, minSpeed=100, maxSpeed=0;
        for (int i=0;i<5000;i++) {
            Shot s=driver.next(memory);
            boolean pollen=s.wheel==Shot.Wheel.POLLEN;
            boolean red=s.alliance.equals("RED"), audience=s.cell.equals("Audience");
            counts[(pollen?4:0)+(red?2:0)+(audience?1:0)]++;
            assert !s.reviewed && s.outcome==Shot.Outcome.UNKNOWN && s.note==Shot.Note.UNKNOWN;
            assert s.source.equals("SIMULATION") && !s.usable();
            assert abs(s.xIn)<=59 && abs(s.yIn)<=59 && (s.xIn>0)==audience;
            assert abs(s.pollenCommandDeg)<=15 && abs(s.nectarCommandDeg)<=15;
            assert s.commandedDeg==(pollen?s.pollenCommandDeg:s.nectarCommandDeg);
            double x=s.xIn+s.pivotForwardIn*cos(toRadians(s.headingDeg));
            double y=s.yIn+s.pivotForwardIn*sin(toRadians(s.headingDeg));
            var c=Mouth.aim(red,audience,0);
            var aim=Mouth.aim(red,audience,s.aimDepthIn);
            assert abs(hypot(c.x()-x,c.y()-y)-s.rangeIn)<1e-8;
            double delta=atan2(aim.y()-y,aim.x()-x)-toRadians(s.headingDeg+s.requiredDeg);
            assert abs(cos(delta)-1)<1e-8;
            assert abs(s.aimErrorDeg-(s.commandedDeg-s.requiredDeg))<1e-8;
            if (abs(s.aimErrorDeg)>3) limited++;
            assert s.trace.length==46 && s.trace[0][0]==-200 && s.trace[45][0]==700;
            assert s.trace[pollen ? 8 : 9][1]==s.measuredFps && s.trace[10][0]==0;
            if (pollen) assert s.trace[9][1]<s.measuredFps;
            assert s.trace[10][1]<s.measuredFps && s.trace[45][1]>s.trace[10][1];
            assert abs(s.trace[45][1]-s.targetFps)<.03*s.targetFps;
            assert s.targetRpm>0 && s.targetRpm<6000;
            assert abs(s.targetRpm*PI*96/304.8/60-s.targetFps)<1e-8;
            if (s.aimDepthIn==0) center++;
            if (!s.upConfirmed) unconfirmed++;
            depths.add(s.aimDepthIn);
            headings.add((int)floor(s.headingDeg/30));
            speeds.add((int)floor(s.targetFps));
            cues.add(s.practiceCue);
            minRange=min(minRange,s.rangeIn);maxRange=max(maxRange,s.rangeIn);
            minSpeed=min(minSpeed,s.targetFps);maxSpeed=max(maxSpeed,s.targetFps);
        }
        for (int count:counts) assert count>400 && count<900;
        assert limited>50 && center>3500 && center<4500 && unconfirmed>50;
        assert depths.size()==4 && headings.size()>=10 && speeds.size()>=12 && cues.size()>=12;
        assert minRange>=20 && minRange<21 && maxRange>75 && maxRange<=80;
        System.out.printf("5000 random shots: wheel x quadrant %s, %.1f-%.1f in, %.1f-%.1f ft/s, %d heading bins, %d cues%n",
                java.util.Arrays.toString(counts), minRange,maxRange,minSpeed,maxSpeed,headings.size(),cues.size());
        for (int i=0;i<50;i++) {
            var log=new ShotLog();
            var area=Practice.targets().get(i%4);
            driver.starter(log,area.alliance+" "+area.cell);
            for (Shot s:log.snapshot()) {
                assert s.alliance.equals(area.alliance) && s.cell.equals(area.cell);
                assert signum(s.xIn)==signum(area.x) && signum(s.yIn)==signum(area.y);
            }
            var wheel=log.get(9).wheel;
            assert !Double.isFinite(log.fit(wheel).predict(42));
            log.label(9,Shot.Outcome.SUCCESS,Shot.Note.UNKNOWN,true);
            assert Double.isFinite(log.fit(wheel).predict(42));
            log.label(9,Shot.Outcome.FAILURE,Shot.Note.HIGH,true);
            assert !Double.isFinite(log.fit(wheel).predict(42));
        }
        System.out.println("50 randomized starter sets: label and correction passed");
    }
}
