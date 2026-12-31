package org.firstinspires.ftc.teamcode.vision;

import java.io.ByteArrayInputStream;
import java.io.IOException;

public final class HivePreviewCheck {
    public static void main(String[] args) throws Exception {
        byte[] part={10,13,-1,-40,2,3,4,-1,-39,13,-1,-40,2,-1,-39};
        byte[] image=new byte[32];
        assert HivePreview.firstJpeg(new ByteArrayInputStream(part),image)==7;
        assert image[0]==-1 && image[1]==-40 && image[6]==-39;
        for (int n:new int[]{0,6,8}) {
            try {
                HivePreview.firstJpeg(new ByteArrayInputStream(part,0,n),image);
                throw new AssertionError("partial JPEG");
            } catch (IOException expected) { }
        }
        HiveVision.Memory red=new HiveVision.Memory(), blue=new HiveVision.Memory();
        red.observe(1,1);
        red.observe(1,1);
        red.observe(1,201);
        assert red.confirmed==0;
        red.observe(1,401);
        assert red.describe(402).contains("live") && blue.confirmed==0;
        red.observe(-1,601);
        red.observe(-1,801);
        assert red.describe(801).contains("Audience UP | held");
        red.observe(0,1001);
        red.observe(-1,5001);
        assert red.confirmed==1;
        red.observe(-1,5201);
        red.observe(-1,5401);
        assert red.describe(5402).contains("Far UP | live");
        assert red.describe(10500).contains("held 5s");
        assert blue.describe(10500).equals("UNKNOWN");
        System.out.println("Preview framing, partial reads, confirmation, aging and independent state passed");
    }
}
