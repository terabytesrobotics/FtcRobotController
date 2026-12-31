package org.firstinspires.ftc.teamcode.vision;

import static java.lang.Math.*;

/** Read-only, pose-conditioned image classifier. +1: audience CELL up, -1: far CELL up. */
public final class HiveVision {
    public static final int W = 160, H = 120;
    // Limelight 3A uncropped image. The field pose is in inches and CCW radians.
    private static final double FX = 80 / tan(toRadians(54.5 / 2)), FY = 60 / tan(toRadians(21));
    // CAD-derived approximate CELL rim in inches: transverse, vertical relative to pivot.
    private static final double[][] RIM = {{-9,-1.5},{9,-1.5},{10,0},{10,6},{0,12.6},{-10,6},{-10,0}};
    // Logistic fit from HiveSim fit, rounded to six places. Synthetic scores are not field odds.
    private static final double[] WEIGHTS = {-5.026689, 6.578395, -2.119594, 1.174965,
            2.296604, 1.017406, 6.397758};

    static final class Camera {
        final double x,y,c,s;
        Camera(double x, double y, double heading) {
            c = cos(heading);
            s = sin(heading);
            this.x = x + 7*c;
            this.y = y + 7*s;
        }

        // From F to robot, then the lens (+right,+down,+optical), pitched up 45 degrees.
        double[] pixel(double xF, double yF, double zF) {
            double dx = xF - x, dy = yF - y;
            double f = dx*c + dy*s, up = zF - 3;
            double depth = (f + up) / sqrt(2);
            if (depth < 5) return null;
            return new double[]{80 + FX*(dx*s-dy*c)/depth, 60 + FY*(f-up)/sqrt(2)/depth};
        }
    }

    // Measure directional contrast across projected rails, penalizing isolated clutter.
    private static final class Rails {
        int n, aligned;
        double sum;
        void line(int[] gray, double[] a, double[] b) {
            if (a == null || b == null) return;
            double dx = b[0]-a[0], dy = b[1]-a[1], length = hypot(dx,dy);
            if (length < 4) return;
            double nx = -dy/length, ny = dx/length;
            for (double t=1; t<length; t+=2) {
                double x = a[0]+t*ny, y = a[1]-t*nx;
                if (x<5 || x>=W-5 || y<5 || y>=H-5) continue;
                double best=0;
                for (int k=-3; k<=3; k++) {
                    int i = (int)round(x+k*nx) + W*(int)round(y+k*ny);
                    int gx = gray[i+1]-gray[i-1], gy = gray[i+W]-gray[i-W];
                    double strength = abs(gx*nx+gy*ny) - .6*abs(gy*nx-gx*ny);
                    best = max(best,strength*(1-.12*abs(k)));
                }
                n++;
                if (best > 32) aligned++;
                sum += min(1,best/90);
            }
        }
        double score() { return n < 20 ? 0 : (sum+aligned)/(2*n); }
    }

    // Test both opposing openings of the same HIVE at a hypothesized hinge angle.
    static double[] edges(int[] gray, Camera cam, boolean red, int tilt) {
        Rails rim = new Rails(), lengthwise = new Rails();
        double y = red ? -12.75 : 12.75;
        for (int end : new int[]{1,-1}) {
            double angle = toRadians(tilt*end), c = cos(angle), s = sin(angle);
            double[] prev = null;
            for (int i=0; i<=RIM.length; i++) {
                double[] v=RIM[i%RIM.length];
                double[] front=cam.pixel(end*(21.4*c-v[1]*s), y+v[0], 43.95+21.4*s+v[1]*c);
                rim.line(gray,prev,front);
                if (i<RIM.length)
                    lengthwise.line(gray,front,cam.pixel(end*(9.55*c-v[1]*s), y+v[0],43.95+9.55*s+v[1]*c));
                prev=front;
            }
        }
        return new double[]{rim.score(), lengthwise.score(), min(1,rim.n/32.)};
    }

    static double[] features(double[] up, double[] down, double[] level) {
        return new double[]{1,up[0],up[1],up[0]-down[0],up[1]-down[1],
                up[0]-level[0],up[1]-level[1]};
    }

    static double score(double[] x, double[] w) {
        double z=0;
        for(int i=0;i<x.length;i++) z+=x[i]*w[i];
        return 1/(1+exp(-z));
    }

    static int classify(int[] gray, Camera cam, boolean red) {
        double[] up=edges(gray,cam,red,30), down=edges(gray,cam,red,-30), level=edges(gray,cam,red,0);
        double a=score(features(up,down,level),WEIGHTS);
        double b=score(features(down,up,level),WEIGHTS);
        if (max(a,b)<.85 || abs(a-b)<.65 || (a>b ? up : down)[2]<.75) return 0;
        return a>b ? 1 : -1;
    }

    static final class Memory {
        int confirmed, candidate, votes;
        long lastSeen, lastFrame = -1;
        void observe(int result, long ms) {
            if (ms <= lastFrame) return;
            if (candidate!=result || ms-lastFrame>600) votes=0;
            lastFrame=ms;
            candidate=result;
            if (result!=0 && ++votes>=3) {
                confirmed=result;
                lastSeen=ms;
            }
        }
        String describe(long ms) {
            if (confirmed==0) return "UNKNOWN";
            long age=max(0,ms-lastSeen);
            String side=confirmed>0 ? "Audience UP" : "Far UP";
            return side + (age<=600 && candidate==confirmed && votes>=3 ? " | live" :
                    " | held " + age/1000 + "s");
        }
    }
}
