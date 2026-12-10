package org.firstinspires.ftc.teamcode.modules;

/**
 * Right-trigger shot, compute only (no hardware). Shooter feeds it the turret / flywheel / camera state each loop
 * and applies trimDeg() to the turret and feeding() to the intakes + gate.
 *
 * AIM    trigger held, turret on its odometry aim (trim reset to 0) until it is aimed.
 * LOOK   one camera look: the first frame taken after the turret was aimed. A hive -> trim by its correction and
 *        SETTLE; none within cameraWaitS -> FIRE on odometry alone (never blocks the driver).
 * SETTLE wait for the turret to be aimed again with the trim.
 * FIRE   open the gate + run the intakes when readyToShoot; close if it stops being ready once the gate has been
 *        open minGateOpenS; reopen when ready. No second camera look until the trigger is let go.
 * Trigger released -> IDLE: gate shut, intakes off, trim back to 0.
 *
 * Turret degrees are + LEFT (Turret.bearingToGoalDeg); the camera's correction is + RIGHT (HiveTags), hence the
 * minus in LOOK. Host check: tools/mechtune/ShotSequenceCheck.java.
 */
public class ShotSequence {
    public enum Phase { IDLE, AIM, LOOK, SETTLE, FIRE }

    // Copied from SystemConstants.Shooter by Shooter every loop (Dashboard-live); defaults match it.
    public boolean useCamera = true;
    public double cameraWaitS = 0.35;
    public double maxTrimDeg = 8;
    public double minGateOpenS = 0.3;

    private Phase phase = Phase.IDLE;
    private double trimDeg;
    private boolean feeding;
    private long lookStartNanos;
    private long gateOpenedNanos;
    private boolean cameraUsed;
    private double lastCorrectionDeg = Double.NaN;

    /**
     * @param hiveSeen          an own-alliance ACTIVE CELL is in view (HiveTags.find)
     * @param hiveCorrectionDeg its correction, + = turn right
     * @param hiveFrameNanos    when that frame was taken (System.nanoTime base)
     */
    public void update(long nowNanos, boolean pressed, boolean turretAimed, boolean readyToShoot,
                       boolean hiveSeen, double hiveCorrectionDeg, long hiveFrameNanos) {
        if (!pressed) {
            phase = Phase.IDLE;
            feeding = false;
            trimDeg = 0;
            return;
        }
        switch (phase) {
            case IDLE:
                phase = Phase.AIM;
                trimDeg = 0;
                cameraUsed = false;
                lastCorrectionDeg = Double.NaN;
                // fall through: the turret may already be aimed
            case AIM:
                if (!turretAimed) break;
                if (!useCamera) {
                    phase = Phase.FIRE;
                    break;
                }
                phase = Phase.LOOK;
                lookStartNanos = nowNanos;
                break;
            case LOOK:
                if (hiveSeen && hiveFrameNanos >= lookStartNanos) {
                    lastCorrectionDeg = hiveCorrectionDeg;
                    trimDeg = Math.max(-maxTrimDeg, Math.min(maxTrimDeg, trimDeg - hiveCorrectionDeg));
                    cameraUsed = true;
                    phase = Phase.SETTLE;
                } else if ((nowNanos - lookStartNanos) / 1e9 >= cameraWaitS) {
                    phase = Phase.FIRE;
                }
                break;
            case SETTLE:
                // a trim of a fraction of a degree can leave the turret "aimed" on the very next loop; that is fine
                if (turretAimed) phase = Phase.FIRE;
                break;
            case FIRE:
                break;
        }
        if (phase == Phase.FIRE) {
            if (!feeding && readyToShoot) {
                feeding = true;
                gateOpenedNanos = nowNanos;
            } else if (feeding && !readyToShoot && (nowNanos - gateOpenedNanos) / 1e9 >= minGateOpenS) {
                feeding = false;
            }
        } else {
            feeding = false;
        }
    }

    public Phase phase() {
        return phase;
    }

    /** Turret trim from the camera, degrees, + left. */
    public double trimDeg() {
        return trimDeg;
    }

    /** Gate open + intakes feeding. */
    public boolean feeding() {
        return feeding;
    }

    /** This trigger pull got a camera correction (false = shooting on odometry alone). */
    public boolean cameraUsed() {
        return cameraUsed;
    }

    /** The camera's correction this pull, + right; NaN if none. */
    public double lastCorrectionDeg() {
        return lastCorrectionDeg;
    }

    /** True while the sequence wants a camera frame: Shooter only asks HiveTags then. */
    public boolean looking() {
        return phase == Phase.LOOK;
    }
}
