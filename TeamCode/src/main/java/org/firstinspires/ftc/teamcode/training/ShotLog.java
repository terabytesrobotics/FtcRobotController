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
import java.util.HashSet;
import java.util.Set;
import java.util.UUID;
import java.util.function.Consumer;

// Immutable journal: a correction is another complete row with the same UUID.
public final class ShotLog {
    public static File file() {
        return AppUtil.getInstance().getSettingsFile("biobuzz-shots-v1.jsonl");
    }

    private final Gson gson = new Gson();
    private final File file;
    private final boolean recording;
    private final List<Shot> shots = new ArrayList<>();
    final String currentRun = UUID.randomUUID().toString();
    private final Set<String> excluded = new HashSet<>();
    private Consumer<Set<String>> saveSelection;
    private boolean spinning;
    private int unreadable;
    private volatile long revision;
    private volatile long labels;

    // Explicitly fileless. Only the desktop driver creates this log.
    public ShotLog() { file = null; recording = false; }
    public boolean practiceOnly() { return file == null; }

    public ShotLog(File file) throws IOException {
        this(file, null);
    }

    public ShotLog(File file, File flightDirectory) throws IOException {
        this(file, flightDirectory, true);
    }

    // Only for a newly created, empty per-run file; never the Shot Lab learning journal.
    static ShotLog forRecording(File file) throws IOException {
        if (!file.isFile() || file.length() != 0) throw new IOException("Expected new recording");
        return new ShotLog(file, null, false);
    }

    private ShotLog(File file, File flightDirectory, boolean load) throws IOException {
        this.file = file;
        recording = !load;
        if (!load) return;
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
                        applyReviewConvention(shot);
                        latest.put(shot.id, shot);
                    }
                } catch (RuntimeException malformed) {
                    unreadable++;
                }
            }
        }
        shots.addAll(latest.values());
        // Old journals lack run IDs. Detector filenames give INIT times without
        // reading multi-MB CSVs. Prefer those over guesses from time between shots.
        java.util.TreeSet<Long> starts = new java.util.TreeSet<>();
        String[] files = flightDirectory == null ? null : flightDirectory.list();
        if (files != null) for (String name : files) {
            if (!name.matches("detector-[0-9]{13}-.*[.]csv")) continue;
            starts.add(Long.parseLong(name.substring(9, 22)));
        }
        Shot previous = null;
        for (Shot shot : shots) {
            ShotGeometry.reinterpret(shot);
            if (shot.runId == null || shot.runId.isEmpty() || shot.runId.startsWith("legacy-")) {
                Long start = starts.floor(shot.timeMs);
                boolean same = previous != null && previous.runId.startsWith("legacy-")
                        && shot.timeMs >= previous.timeMs && shot.timeMs - previous.timeMs <= 300_000
                        && (start == null || start <= previous.timeMs);
                shot.runId = same ? previous.runId : "legacy-" + shot.id;
            }
            previous = shot;
        }
    }

    // Only manual Shot Lab opts in. Never remove journal rows or change other OpModes' fits.
    public synchronized void enableRunSelection(Set<String> saved, Consumer<Set<String>> persist) {
        if (practiceOnly()) throw new IllegalStateException("Practice is isolated");
        saveSelection = persist;
        excluded.addAll(saved);
        excluded.remove(currentRun);
    }

    public synchronized void setSpinning(boolean value) { spinning = value; }
    synchronized boolean selectable() { return saveSelection != null; }
    synchronized boolean locked() { return spinning; }
    synchronized Set<String> excludedRuns() { return new HashSet<>(excluded); }
    synchronized boolean included(Shot shot) { return !excluded.contains(shot.runId); }

    synchronized boolean selectRun(String run, boolean include, long expectedRevision) {
        if (!selectable() || spinning || revision != expectedRevision || run == null || currentRun.equals(run))
            return false;
        boolean known = false;
        for (Shot shot : shots) if (run.equals(shot.runId)) { known = true; break; }
        if (!known) return false;
        if (include ? excluded.remove(run) : excluded.add(run)) {
            saveSelection.accept(new HashSet<>(excluded));
            revision++;
            labels++;
        }
        return true;
    }

    public synchronized List<Shot> learningRows() {
        List<Shot> rows = snapshot();
        if (!excluded.isEmpty()) rows.removeIf(s -> excluded.contains(s.runId));
        return rows;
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
        if (recording) {
            try (java.io.FileOutputStream out = new java.io.FileOutputStream(file, true)) {
                out.write((row + "\n").getBytes(java.nio.charset.StandardCharsets.UTF_8));
                out.getFD().sync();
            }
            return;
        }
        try (FileWriter out = new FileWriter(file, true)) {
            // A leading newline isolates any interrupted previous write.
            if (file.length() > 0) out.write("\n");
            out.write(row);
        }
    }

    // Interpret historical yes/no labels in memory; never rewrite the journal on load.
    private static void applyReviewConvention(Shot shot) {
        if (shot.outcome != Shot.Outcome.UNKNOWN) shot.reviewed = true;
        if (shot.reviewed) shot.upConfirmed = shot.scoredAttempt();
    }

    public synchronized void append(Shot shot) throws IOException {
        shot.runId = currentRun;
        applyReviewConvention(shot);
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
        applyReviewConvention(edited);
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

    public synchronized void finishTrace(String id, double[][] samples, double[][] currentSamples) throws IOException {
        int index = indexOf(id);
        if (index < 0) return;
        Shot updated = copy(get(index));
        updated.trace = samples;
        updated.currentTrace = currentSamples;
        write(updated);
        shots.set(index, updated);
        revision++;
    }

    public ShotCurve fit(Shot.Wheel wheel) { return ShotCurve.fit(learningRows(), wheel); }

    public void export(File destination, String template, ShotCurve pollen, ShotCurve nectar) throws IOException {
        Map<String, Object> data = new LinkedHashMap<>();
        data.put("shots", learningRows());
        data.put("POLLEN", pollen.chartRows());
        data.put("NECTAR", nectar.chartRows());
        try (FileWriter out = new FileWriter(destination)) {
            out.write(template.replace("/*SHOT_DATA*/", gson.toJson(data)));
        }
    }
}
