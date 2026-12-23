package org.firstinspires.ftc.teamcode.training;

import com.google.gson.Gson;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

// Immutable journal: a correction is another complete row with the same UUID.
public final class ShotLog {
    public static File file() {
        return AppUtil.getInstance().getSettingsFile("biobuzz-shots-v1.jsonl");
    }

    private final Gson gson = new Gson();
    private final File file;
    private final List<Shot> shots = new ArrayList<>();
    private int unreadable;
    private volatile long revision;
    private volatile long labels;

    // Explicitly fileless. Only the desktop driver creates this log.
    public ShotLog() { file = null; }
    public boolean practiceOnly() { return file == null; }

    public ShotLog(File file) throws IOException {
        this.file = file;
        if (!file.exists()) return;
        Map<String, Shot> latest = new LinkedHashMap<>();
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) {
                if (line.trim().isEmpty()) continue;
                try {
                    Shot shot = gson.fromJson(line, Shot.class);
                    if (shot == null || shot.id == null || shot.wheel == null || shot.outcome == null
                            || shot.note == null || shot.timeMs <= 0 || shot.id.isEmpty() || simulated(shot)) {
                        unreadable++;
                    } else {
                        if (shot.outcome != Shot.Outcome.UNKNOWN) shot.reviewed = true;
                        latest.put(shot.id, shot);
                    }
                } catch (RuntimeException malformed) {
                    unreadable++;
                }
            }
        }
        shots.addAll(latest.values());
    }

    public int unreadable() { return unreadable; }
    public synchronized int size() { return shots.size(); }
    public synchronized Shot get(int index) { return shots.get(index); }
    public long revision() { return revision; }
    public long labels() { return labels; }
    public synchronized List<Shot> snapshot() { return new ArrayList<>(shots); }

    private static boolean simulated(Shot shot) {
        return "SIMULATION".equals(shot.source) || "SYNTHETIC".equals(shot.source) || shot.practiceCue != null;
    }

    private void write(Shot shot) throws IOException {
        if (practiceOnly()) {
            if (!"SIMULATION".equals(shot.source)) throw new IOException("Not a practice shot");
            return;
        }
        if (simulated(shot)) throw new IOException("Practice cannot write to the Hub");
        String row = gson.toJson(shot);
        try (FileWriter out = new FileWriter(file, true)) {
            // A leading newline isolates any interrupted previous write.
            if (file.length() > 0) out.write("\n");
            out.write(row);
        }
    }

    public synchronized void append(Shot shot) throws IOException {
        if (shot.outcome != Shot.Outcome.UNKNOWN) shot.reviewed = true;
        write(shot);
        shots.add(shot);
        revision++;
    }

    public synchronized void label(int index, Shot.Outcome outcome, Shot.Note note, boolean up) throws IOException {
        review(get(index), outcome, note, up, true);
    }

    // An HTTP edit and a gamepad edit must never silently overwrite one another.
    public synchronized boolean review(Shot expected, Shot.Outcome outcome, Shot.Note note, boolean up,
                                       boolean reviewed) throws IOException {
        int index = indexOf(expected.id);
        if (index < 0 || get(index).editedMs != expected.editedMs) return false;
        Shot edited = copy(get(index));
        edited.outcome = outcome;
        edited.note = note;
        edited.upConfirmed = up;
        edited.reviewed = reviewed;
        edited.editedMs = Math.max(expected.editedMs+1, System.currentTimeMillis());
        write(edited);
        shots.set(index, edited);
        revision++;
        labels++;
        return true;
    }

    private int indexOf(String id) {
        for (int i=shots.size()-1; i>=0; i--) if (id.equals(shots.get(i).id)) return i;
        return -1;
    }

    private Shot copy(Shot shot) { return gson.fromJson(gson.toJson(shot), Shot.class); }

    public synchronized void finishTrace(String id, double[][] samples) throws IOException {
        int index = indexOf(id);
        if (index < 0) return;
        Shot updated = copy(get(index));
        updated.trace = samples;
        write(updated);
        shots.set(index, updated);
        revision++;
    }

    public ShotCurve fit(Shot.Wheel wheel) { return ShotCurve.fit(snapshot(), wheel); }

    public void export(File destination, String template, ShotCurve pollen, ShotCurve nectar) throws IOException {
        Map<String, Object> data = new LinkedHashMap<>();
        data.put("shots", snapshot());
        data.put("POLLEN", pollen);
        data.put("NECTAR", nectar);
        try (FileWriter out = new FileWriter(destination)) {
            out.write(template.replace("/*SHOT_DATA*/", gson.toJson(data)));
        }
    }
}
