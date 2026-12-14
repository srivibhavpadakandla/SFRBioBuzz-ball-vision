package org.firstinspires.ftc.teamcode.robot.helperClasses;

/** A beam break only counts as working once it has been seen both clear and blocked. */
public final class BeamCheck {
    private boolean seenClear = false;
    private boolean seenBlocked = false;

    public void update(boolean blocked) {
        seenBlocked |= blocked;
        seenClear |= !blocked;
    }

    public boolean isChecked() {
        return seenClear && seenBlocked;
    }

    public String text() {
        if (isChecked()) {
            return "seen clear and blocked";
        }
        return seenBlocked ? "blocked the whole time: take the ball out, or check the wiring"
                : "pass a ball through it";
    }
}
