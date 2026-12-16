package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

public class FileUtils {
    public static void writeFile(String filename, String data) {
        File file = AppUtil.getInstance().getSettingsFile(filename);

        ReadWriteFile.writeFile(file, data);
    }

    public static String readFile(String filename) {
        File file = AppUtil.getInstance().getSettingsFile(filename);

        if (!file.exists()) {
            return "FILENOTFOUND";
        }

        return ReadWriteFile.readFile(file);
    }
}
