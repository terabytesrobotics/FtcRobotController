package org.firstinspires.ftc.teamcode.training;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.io.IOException;
import java.util.Locale;

// Keep the selected shot stable as the driver fires. Advance only on a spotter action.
public final class ShotReview {
    private final ShotLog log;
    private int cursor;

    public ShotReview(ShotLog log) {
        this.log = log;
        cursor = Math.max(0, log.size() - 1);
    }

    public Shot selected() { return log.size() == 0 ? null : log.get(cursor); }

    // FTC buffers presses until consumed. Never apply a pre-shot or driving key to a later label.
    public static void clearButtons(Gamepad pad) {
        pad.aWasPressed();
        pad.bWasPressed();
        pad.xWasPressed();
        pad.leftBumperWasPressed();
        pad.rightBumperWasPressed();
        pad.dpadUpWasPressed();
        pad.dpadDownWasPressed();
        pad.dpadLeftWasPressed();
        pad.dpadRightWasPressed();
    }

    public boolean edit(Gamepad pad) throws IOException {
        if (log.size() == 0) {
            clearButtons(pad);
            return false;
        }
        if (pad.dpadUpWasPressed()) cursor = Math.max(0, cursor - 1);
        if (pad.dpadDownWasPressed()) cursor = Math.min(log.size() - 1, cursor + 1);
        if (pad.rightBumperWasPressed()) cursor = log.size() - 1;
        Shot s = log.get(cursor);
        boolean made = pad.aWasPressed(), missed = pad.bWasPressed(), skip = pad.xWasPressed();
        if (!made && !missed && !skip) return false;
        Shot.Outcome outcome = skip ? Shot.Outcome.UNKNOWN : missed ? Shot.Outcome.FAILURE : Shot.Outcome.SUCCESS;
        boolean up = !skip;
        if (s.outcome == outcome && s.note == Shot.Note.UNKNOWN && s.upConfirmed == up && s.reviewed) return false;
        return log.review(s, outcome, Shot.Note.UNKNOWN, up, true);
    }

    public void display(Telemetry telemetry) {
        telemetry.addData("Spotter", "Up/down select | RB latest | A made B missed X skip");
        telemetry.addData("Review", "A/B confirm raised CELL | X skip down, uncertain or invalid");
        if (log.size() == 0) {
            telemetry.addData("Shots", "Empty - start anywhere with a known field pose");
            return;
        }
        int first = Math.max(0, Math.min(cursor - 2, log.size() - 5));
        for (int i = first; i < Math.min(log.size(), first + 5); i++) {
            Shot s = log.get(i);
            telemetry.addData(String.format(Locale.US, "Shot %d", i - first + 1),
                    String.format(Locale.US, "%s #%d %s %s %.1f ft/s %s %s",
                            i == cursor ? ">" : " ", i + 1, s.wheel,
                            s.rangeIn == null ? "? in" : Math.round(s.rangeIn) + " in",
                            s.measuredFps, s.outcome, s.upConfirmed ? "UP" : "?"));
        }
        Shot selected = log.get(cursor);
        telemetry.addData("Selected", (cursor + 1) + "/" + log.size() + " " + selected.source
                + " " + selected.alliance + " " + selected.cell
                + (selected.usable() && log.included(selected) ? " | included" : " | log only"));
    }
}
