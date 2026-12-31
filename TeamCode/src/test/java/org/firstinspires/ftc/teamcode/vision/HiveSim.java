package org.firstinspires.ftc.teamcode.vision;

import static java.lang.Math.*;
import static org.firstinspires.ftc.teamcode.vision.HiveVision.*;
import java.awt.*;
import java.awt.image.BufferedImage;
import java.util.*;
import javax.imageio.ImageIO;
import java.io.File;

/** Desktop JBR only. Pinhole rendering of two independent 3-D hinge assemblies. */
public final class HiveSim {
    private final Random rng = new Random(4149);
    private final BufferedImage frame = new BufferedImage(W,H,BufferedImage.TYPE_INT_RGB);
    private final int[] pixels=new int[W*H];
    private Graphics2D g;
    private double x,y,yaw,pitch,focal;
    private double rand(double n) {return n*(rng.nextDouble()*2-1);}

    // Independent renderer uses camera world axes, angles in radians.
    private Point project(double X,double Y,double Z) {
        double f=(X-x)*cos(yaw)+(Y-y)*sin(yaw), r=(X-x)*sin(yaw)-(Y-y)*cos(yaw);
        double d=f*cos(pitch)+(Z-3)*sin(pitch);
        if(d<6)return null;
        return new Point((int)round(80+focal*r/d),(int)round(60+focal*(f*sin(pitch)-(Z-3)*cos(pitch))/d));
    }
    private void line(Point a,Point b) {
        if(a!=null&&b!=null)g.drawLine(a.x,a.y,b.x,b.y);
    }
    private void hive(int side,double tilt) {
        // Rim profile in mm rounded independently from simulator/biobuzz_sim/hive-panels.json.
        int[][] profile={{-229,-38},{229,-38},{256,-10},{256,149},{243,172},
                {15,318},{-15,318},{-243,172},{-256,149},{-256,-10}};
        double c=cos(toRadians(tilt)),s=sin(toRadians(tilt)), lateral=12.75*side;
        int ink=10+rng.nextInt(70);
        g.setColor(new Color(ink,ink,ink));
        g.setStroke(new BasicStroke(1.2f+rng.nextFloat()*2));
        for(int end:new int[]{-1,1}) {
            Point[] back=null;
            for(int depth:new int[]{240,543}) {
                Point[] ring=new Point[profile.length];
                for(int i=0;i<ring.length;i++){
                    double localX=end*depth/25.4, localZ=profile[i][1]/25.4;
                    ring[i]=project(c*localX-s*localZ,lateral+profile[i][0]/25.4,
                            43.95+s*localX+c*localZ);
                    if(back!=null && i!=4 && i!=7)line(back[i],ring[i]);
                }
                for(int i=0;i<ring.length;i++)line(ring[i],ring[(i+1)%ring.length]);
                back=ring;
            }
        }
        g.setStroke(new BasicStroke(2));
        line(project(-10*c,lateral,43.95-10*s),project(10*c,lateral,43.95+10*s));
    }
    private int[] render(double rx,double ry,double h,double red,double blue,boolean hard) {
        double jitter=hard?1.5:1;
        yaw=h+toRadians(rand(1)*jitter);
        pitch=toRadians(45+rand(1.1)*jitter);
        x=rx+7*cos(yaw)+rand(.55)*jitter;
        y=ry+7*sin(yaw)+rand(.55)*jitter;
        focal=155+rand(3)*jitter;
        g=frame.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        int bg=105+rng.nextInt(135);
        g.setColor(new Color(bg,bg,bg));
        g.fillRect(0,0,W,H);
        g.setColor(Color.DARK_GRAY);
        for(int i=0;i<(hard?12:6);i++)g.drawLine(rng.nextInt(W),rng.nextInt(H),rng.nextInt(W),rng.nextInt(H));
        for(int sign:new int[]{-1,1})line(project(0,sign*28,0),project(0,sign*28,47));
        if(Double.isFinite(red))hive(-1,red);
        if(Double.isFinite(blue))hive(1,blue);
        if(rng.nextBoolean()){
            g.setColor(Color.GRAY);
            g.fillRect(rng.nextInt(W),rng.nextInt(H),hard?46:30,35);
        }
        g.setColor(Color.GREEN);
        g.drawLine(75,60,85,60);
        g.drawLine(80,55,80,65);
        g.dispose();
        frame.getRGB(0,0,W,H,pixels,0,W);
        for(int i=0;i<pixels.length;i++)pixels[i]=max(0,min(255,(pixels[i]&255)+rng.nextInt(13)-6));
        return pixels;
    }

    private final ArrayList<double[]> train=new ArrayList<>();
    private final ArrayList<Integer> labels=new ArrayList<>();
    private int correct,wrong,unknown,negative,fp;
    private void drive(int routes, boolean test) {
        for(int route=0;route<routes;route++){
            int end=route%2==0?1:-1;
            double startY=rand(56),endY=rand(56),startX=43+rand(19),endX=43+rand(19);
            double yawBias=rand(22);
            for(int k=0;k<12;k++){
                double u=k/11., x=end*(startX+(endX-startX)*u), y=startY+(endY-startY)*u;
                double h=atan2(-y,-x)+toRadians(yawBias+18*sin(2*PI*u));
                for(boolean red:new boolean[]{true,false}) {
                    double tilt=(rng.nextBoolean()?30:-30)+rand(test?3:2);
                    if(k%5==0)tilt=rand(17);
                    if(k%7==0)tilt=Double.NaN;
                    double other=rng.nextBoolean()?30:-30;
                    int[] image=render(x,y,h,red?tilt:other,red?other:tilt,test);
                    Camera cam=new Camera(x,y,h);
                    double[] a=edges(image,cam,red,30),b=edges(image,cam,red,-30);
                    int truth=abs(tilt)>25 ? (tilt>0?1:-1) : 0;
                    if((truth>0?a:b)[2]<.75)truth=0;
                    if(!test){
                        double[] level=edges(image,cam,red,0);
                        train.add(features(a,b,level)); labels.add(truth==1?1:0);
                        train.add(features(b,a,level)); labels.add(truth==-1?1:0);
                    }else{
                        int predicted=classify(image,cam,red);
                        if(truth==0){negative++; if(predicted!=0)fp++;}
                        else if(predicted==0)unknown++;
                        else if(truth==predicted)correct++;
                        else wrong++;
                    }
                }
            }
        }
    }
    private void fit(){
        drive(200,false);
        double[] w=new double[7];
        Random shuffle=new Random(42);
        for(int pass=0;pass<140;pass++)for(int n=0;n<train.size();n++){
            int i=shuffle.nextInt(train.size());
            double[] sample=train.get(i);
            double error=labels.get(i)-score(sample,w);
            for(int j=0;j<w.length;j++)w[j]+=.08/(1+pass/25.)*(error*sample[j]-.0001*w[j]);
        }
        System.out.println("Synthetic views "+train.size()/2+" weights "+Arrays.toString(w));
    }

    private static void require(boolean ok,String what){
        if(!ok)throw new AssertionError(what);
    }

    private void sequence(){
        for(int heading:new int[]{0,90,-90,180}){
            double h=toRadians(heading);
            Camera c=new Camera(-48*cos(h),-48*sin(h),h);
            double[] pivot=c.pixel(0,0,44);
            require(abs(pivot[0]-80)<.001 && abs(pivot[1]-60)<.001,"camera center");
            double[] left=c.pixel(-5*sin(h),5*cos(h),44);
            require(left[0]<80,"image handedness");
            for(boolean red:new boolean[]{true,false})for(int tilt:new int[]{-30,30}){
                int[] gray=render(-48*cos(h),-48*sin(h),h,tilt,-tilt,false);
                int predicted=classify(gray,c,red);
                require(predicted==0 || predicted==Integer.signum(red?tilt:-tilt),"wrong cardinal tilt");
            }
        }
        // Approach each side; reverse perspective, turn away, then reacquire after a tip.
        for(int side:new int[]{1,-1})for(boolean red:new boolean[]{true,false}){
            Memory memory=new Memory();
            long ms=0;
            for(int tilt:new int[]{30,-30}){
                for(int i=0;i<25;i++){
                    double x=side*(62-.45*i), y=(red?-12:12)+3*sin(i*.25);
                    double h=(side>0?PI:0)+.06*sin(i*.3);
                    int[] gray=render(x,y,h,red?tilt:30,red?-30:tilt,false);
                    memory.observe(classify(gray,new Camera(x,y,h),red),ms+=250);
                }
                require(memory.confirmed==Integer.signum(tilt),"missed moving acquisition");
                for(int i=0;i<12;i++){
                    double h=side>0?0:PI;
                    int[] gray=render(side*50,0,h,30,-30,true);
                    memory.observe(classify(gray,new Camera(side*50,0,h),red),ms+=250);
                }
                require(memory.confirmed==Integer.signum(tilt) && memory.describe(ms).contains("held"),
                        "lost last observation while turned away");
            }
        }
        System.out.println("Both approaches, each HIVE, held through 3 s unseen, then reacquired reversed tilt");
    }

    public static void main(String[] args)throws Exception{
        HiveSim sim=new HiveSim();
        if(args.length>0&&args[0].equals("fit")){sim.fit();return;}
        sim.rng.setSeed(8675309);
        sim.drive(80,true);
        System.out.printf("held out: correct %d, reversed %d, abstain %d; negatives %d, false calls %d%n",
                sim.correct,sim.wrong,sim.unknown,sim.negative,sim.fp);
        BufferedImage sheet=new BufferedImage(4*W,4*H,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=sheet.createGraphics();
        for(int i=0;i<16;i++){
            int side=i%2==0?1:-1;
            double x=62*side,y=(i%4<2?-12:12),h=side==1?PI:0;
            int red=i/8==0?1:-1,blue=(i/4)%2==0?1:-1;
            Camera camera=new Camera(x,y,h);
            int[] im=sim.render(x,y,h,30*red,30*blue,false);
            g.drawImage(sim.frame,i%4*W,i/4*H,null);
            System.out.printf("wall %.0f %.0f red %+d blue %+d -> %+d %+d%n",x,y,red,blue,
                    classify(im,camera,true),classify(im,camera,false));
        }
        g.dispose();
        ImageIO.write(sheet,"png",new File("TeamCode/build/hive-views.png"));
        require(sim.correct>700 && sim.wrong<10 && sim.fp<20,"synthetic regression");
        sim.sequence();
    }
}
