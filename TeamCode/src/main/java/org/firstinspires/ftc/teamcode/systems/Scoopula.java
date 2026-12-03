package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.SystemConstants;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The scoopula (depollinator). It is a CONTINUOUS-ROTATION servo with no position sensor (operator 2026-12-03), so
 * "down" and "up" are timed moves: run at SCOOP_DOWN_POWER for SCOOP_DOWN_MS to go down, SCOOP_UP_POWER for
 * SCOOP_UP_MS to go up, then hold with the matching hold power. Every value is set on the /tune dashboard
 * (Mechanism Tuner, Turrets &amp; servos tab) and exported to SystemConstants.Scoopula.
 *
 * <p>The class keeps an ESTIMATE of where the scoopula is (0 = up, 1 = down) from how long it has run each way, so
 * letting go of the button halfway down brings it back up for only the time it went down. The estimate starts at
 * UP: <b>the scoopula must be up when the OpMode is initialised</b>. Nothing measures it, so if it is knocked or
 * slips, the estimate is wrong until the next full move ends against a hard stop.
 *
 * <p>Call {@link #update} every loop. Until the values are calibrated, or while SystemConstants.Scoopula.ENABLED is
 * false, it writes 0 power (does not move).
 */
public class Scoopula {
    private final CRServo servo;
    private double est = 0;           // 0 = up, 1 = down (estimate)
    private int moving = 0;           // +1 down, -1 up, 0 holding: the command that ran since the last update
    private long lastNs = 0;
    private double lastPower = Double.NaN;

    public Scoopula(HardwareMap hardwareMap) {
        // tryGet: with the scoopula disabled the device may be gone from the config; null = never write.
        servo = SystemConstants.Scoopula.ENABLED
                ? hardwareMap.get(CRServo.class, "scoopula")
                : hardwareMap.tryGet(CRServo.class, "scoopula");
    }

    /** down = true: go down (and stay); false: go up (and stay). Call every loop. */
    public void update(boolean down) {
        long now = System.nanoTime();
        // A gap longer than 0.1 s (first call, a paused loop) is not credited as travel.
        double dtMs = lastNs == 0 ? 0 : Math.min(100, (now - lastNs) / 1e6);
        lastNs = now;
        if (moving > 0) {
            est = Math.min(1, est + dtMs / SystemConstants.Scoopula.SCOOP_DOWN_MS);
        } else if (moving < 0) {
            est = Math.max(0, est - dtMs / SystemConstants.Scoopula.SCOOP_UP_MS);
        }
        double power;
        if (!SystemConstants.Scoopula.ENABLED || !calibrated()) {
            moving = 0;
            power = 0;
        } else if (down && est < 1) {
            moving = 1;
            power = SystemConstants.Scoopula.SCOOP_DOWN_POWER;
        } else if (!down && est > 0) {
            moving = -1;
            power = SystemConstants.Scoopula.SCOOP_UP_POWER;
        } else {
            moving = 0;
            power = down ? SystemConstants.Scoopula.SCOOP_DOWN_HOLD : SystemConstants.Scoopula.SCOOP_UP_HOLD;
        }
        write(power);
    }

    /** Tell the class where the scoopula really is (true = down), e.g. after moving it by hand. */
    public void assume(boolean down) {
        est = down ? 1 : 0;
        moving = 0;
    }

    /** Stops the servo (0 power). The next update() resumes from the current estimate. */
    public void stop() {
        moving = 0;
        lastNs = 0;
        write(0);
    }

    /** Raw power, for calibration jogs (Mechanism Tuner). Clears the move in progress; the estimate is unchanged. */
    public void setRawPower(double power) {
        moving = 0;
        lastNs = 0;
        write(power);
    }

    /** Estimated position: 0 = up, 1 = down. */
    public double estimate() {
        return est;
    }

    public boolean isMoving() {
        return moving != 0;
    }

    public double power() {
        return Double.isNaN(lastPower) ? 0 : lastPower;
    }

    /** True once both moves have a power and a time (the shipped defaults are 0 = not calibrated). */
    public static boolean calibrated() {
        return SystemConstants.Scoopula.SCOOP_DOWN_MS > 0 && SystemConstants.Scoopula.SCOOP_UP_MS > 0
                && SystemConstants.Scoopula.SCOOP_DOWN_POWER != 0 && SystemConstants.Scoopula.SCOOP_UP_POWER != 0;
    }

    private void write(double power) {
        power = Math.max(-1, Math.min(1, power));
        if (servo != null && power != lastPower) {
            servo.setPower(power);
            lastPower = power;
        }
    }
}
