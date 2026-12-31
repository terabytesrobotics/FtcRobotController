package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.io.BufferedInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.concurrent.TimeUnit;

/** TeleOp observer only. No hardware commands or camera configuration. */
public final class HivePreview {
    private final HiveVision.Memory red = new HiveVision.Memory(), blue = new HiveVision.Memory();
    private final byte[] jpeg = new byte[256*1024];
    private final int[] gray = new int[HiveVision.W*HiveVision.H];
    private final Thread worker = new Thread(this::watch, "Hive preview");
    private volatile Pose2D pose;
    private volatile long poseMs;
    private volatile String status = "Starting";
    private volatile boolean stopped;
    private long lastImage = -1;

    public HivePreview() {
        worker.setPriority(Thread.MIN_PRIORITY);
        worker.start();
    }

    private static long now() { return TimeUnit.NANOSECONDS.toMillis(System.nanoTime()); }

    public void report(Pose2D current, Telemetry telemetry) {
        pose = current;
        long ms=poseMs=now();
        String r, b;
        synchronized (this) {
            r=red.describe(ms);
            b=blue.describe(ms);
        }
        telemetry.addData("HIVE / Red", r);
        telemetry.addData("HIVE / Blue", b);
        telemetry.addData("HIVE / Experimental", status);
    }

    public void stop() {
        stopped=true;
        worker.interrupt(); // No network wait on the OpMode thread.
    }

    private void watch() {
        while (!stopped) {
            long delay=200;
            try {
                if (pose==null || now()-poseMs>250) status="No live field pose";
                else readPreview();
            } catch (IOException | RuntimeException fault) {
                status="Preview unavailable: "+fault.getClass().getSimpleName();
                delay=1000;
            }
            try { Thread.sleep(delay); }
            catch (InterruptedException done) { return; }
        }
    }

    // Fetch only the first complete JPEG. Do not build a backlog of frames while driving.
    private void readPreview() throws IOException {
        HttpURLConnection conn=(HttpURLConnection)new URL("http://172.29.0.1:5800/").openConnection();
        conn.setConnectTimeout(350);
        conn.setReadTimeout(350);
        conn.setInstanceFollowRedirects(false);
        conn.setUseCaches(false);
        conn.setRequestProperty("Connection","close");
        long start=now();
        int size;
        try (InputStream stream=new BufferedInputStream(conn.getInputStream())) {
            size=firstJpeg(stream,jpeg);
        } finally { conn.disconnect(); }
        long ms=now();
        Pose2D p=pose;
        if (stopped || p==null || ms-poseMs>250 || ms-start>250) {
            status="Late image or pose";
            return;
        }
        java.util.zip.CRC32 checksum=new java.util.zip.CRC32();
        checksum.update(jpeg,0,size);
        if(checksum.getValue()==lastImage) {
            status="Repeated preview";
            return;
        }
        lastImage=checksum.getValue();
        BitmapFactory.Options opt=new BitmapFactory.Options();
        opt.inJustDecodeBounds=true;
        BitmapFactory.decodeByteArray(jpeg,0,size,opt);
        if(opt.outWidth<160 || opt.outHeight<120 || opt.outWidth>1920 ||
                opt.outWidth*3!=opt.outHeight*4) throw new IOException("Expected 4:3");
        opt.inJustDecodeBounds=false;
        opt.inSampleSize=Integer.highestOneBit(opt.outWidth/160);
        Bitmap bitmap=BitmapFactory.decodeByteArray(jpeg,0,size,opt);
        if(bitmap==null)throw new IOException("JPEG decode");
        try {
            Bitmap small=Bitmap.createScaledBitmap(bitmap,HiveVision.W,HiveVision.H,true);
            try { small.getPixels(gray,0,HiveVision.W,0,0,HiveVision.W,HiveVision.H); }
            finally { if(small!=bitmap)small.recycle(); }
        } finally { bitmap.recycle(); }

        for(int i=0;i<gray.length;i++){
            int rgb=gray[i];
            gray[i]=((rgb>>16 & 255)+2*(rgb>>8 & 255)+(rgb & 255))/4;
        }
        HiveVision.Camera camera=new HiveVision.Camera(p.getX(DistanceUnit.INCH),
                p.getY(DistanceUnit.INCH),p.getHeading(AngleUnit.RADIANS));
        int r=HiveVision.classify(gray,camera,true), b=HiveVision.classify(gray,camera,false);
        synchronized(this) {
            red.observe(r,ms);
            blue.observe(b,ms);
        }
        status="Image + pose | fetch "+(ms-start)+" ms";
    }

    static int firstJpeg(InputStream stream,byte[] buffer) throws IOException {
        int size=0, prev=-1;
        for(int read=0;read<buffer.length;read++){
            int value=stream.read();
            if(value<0)break;
            if(size==0) {
                if(prev==255 && value==216){
                    buffer[size++]=(byte)255;
                    buffer[size++]=(byte)216;
                }
            } else {
                buffer[size++]=(byte)value;
                if(prev==255 && value==217)return size;
            }
            prev=value;
        }
        throw new IOException("Missing or oversized preview");
    }
}
