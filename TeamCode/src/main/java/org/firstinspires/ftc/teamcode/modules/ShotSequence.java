package org.firstinspires.ftc.teamcode.modules;

public class ShotSequence {
    public enum Phase {
        IDLE,
        AIM,
        LOOK,
        SETTLE,
        FIRE
    }

    public boolean useCamera = true;
    public double cameraWaitS = 0.35;
    public double minGateOpenS = 0.3;

    private Phase phase = Phase.IDLE;
    private boolean feeding = false;
    private boolean cameraUsed = false;
    private boolean snapPoseNow = false;
    private long lookStartNanos = 0;
    private long gateOpenedNanos = 0;

    public void update(
            long nowNanos,
            boolean triggerHeld,
            boolean turretAimed,
            boolean readyToShoot,
            boolean hiveSeen,
            long hiveFrameNanos
    ) {
        snapPoseNow = false;

        if (!triggerHeld) {
            reset();
            return;
        }

        if (phase == Phase.IDLE) {
            startNewPull();
        }

        switch (phase) {
            case AIM:
                aim(nowNanos, turretAimed);
                break;
            case LOOK:
                look(nowNanos, hiveSeen, hiveFrameNanos);
                break;
            case SETTLE:
                settle(turretAimed);
                break;
            default:
                break;
        }

        updateFeeding(nowNanos, readyToShoot);
    }

    private void reset() {
        phase = Phase.IDLE;
        feeding = false;
    }

    private void startNewPull() {
        phase = Phase.AIM;
        cameraUsed = false;
    }

    private void aim(long nowNanos, boolean turretAimed) {
        if (!turretAimed) {
            return;
        }

        if (useCamera) {
            phase = Phase.LOOK;
            lookStartNanos = nowNanos;
        } else {
            phase = Phase.FIRE;
        }
    }

    private void look(long nowNanos, boolean hiveSeen, long frameNanos) {
        boolean frameIsFresh = frameNanos >= lookStartNanos;

        if (hiveSeen && frameIsFresh) {
            snapPoseNow = true;
            cameraUsed = true;
            phase = Phase.SETTLE;
            return;
        }

        if (secondsBetween(lookStartNanos, nowNanos) >= cameraWaitS) {
            phase = Phase.FIRE;
        }
    }

    private void settle(boolean turretAimed) {
        if (turretAimed) {
            phase = Phase.FIRE;
        }
    }

    private void updateFeeding(long nowNanos, boolean readyToShoot) {
        if (phase != Phase.FIRE) {
            feeding = false;
            return;
        }

        if (!feeding && readyToShoot) {
            feeding = true;
            gateOpenedNanos = nowNanos;
            return;
        }

        boolean gateOpenLongEnough = secondsBetween(gateOpenedNanos, nowNanos) >= minGateOpenS;
        if (feeding && !readyToShoot && gateOpenLongEnough) {
            feeding = false;
        }
    }

    private static double secondsBetween(long startNanos, long endNanos) {
        return (endNanos - startNanos) / 1e9;
    }

    public Phase phase() {
        return phase;
    }

    public boolean feeding() {
        return feeding;
    }

    public boolean cameraUsed() {
        return cameraUsed;
    }

    public boolean snapPoseNow() {
        return snapPoseNow;
    }

    public boolean looking() {
        return phase == Phase.LOOK;
    }
}
