package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.SystemConstants.HiveVision;
import org.firstinspires.ftc.teamcode.pipelines.HivePipeline;

public class HiveAim {

    public enum State { IDLE, LOOKING, SETTLING, READY }

    public State state = State.IDLE;
    public double correctionDeg;
    public double lastAngleDeg;
    public int tries;
    public boolean sawHive;

    private long startNanos;
    private long waitUntilNanos;

    public void start() {
        if (!HiveVision.KEEP_CORRECTION) correctionDeg = 0;
        state = State.LOOKING;
        tries = 0;
        sawHive = false;
        startNanos = System.nanoTime();
        waitUntilNanos = startNanos + ms(HiveVision.FRAME_LATENCY_MS);
    }

    public void update(HivePipeline.Result r) {
        long now = System.nanoTime();
        if (state == State.SETTLING && now >= waitUntilNanos) state = State.READY;
        if (state != State.LOOKING) return;
        if (now - startNanos > ms(HiveVision.TIMEOUT_MS)) {
            state = State.READY;
            return;
        }
        if (r == null || r.timeNanos < waitUntilNanos || !r.found) return;
        sawHive = true;
        lastAngleDeg = r.angleDeg;
        if (Math.abs(r.angleDeg) <= HiveVision.AIM_TOL_DEG) {
            state = State.READY;
            return;
        }
        correctionDeg -= HiveVision.GAIN * r.angleDeg;
        tries++;
        if (tries >= HiveVision.MAX_TRIES) {
            state = State.SETTLING;
            waitUntilNanos = now + ms(HiveVision.SETTLE_MS);
            return;
        }
        waitUntilNanos = now + ms(HiveVision.SETTLE_MS + HiveVision.FRAME_LATENCY_MS);
    }

    public boolean ready() {
        return state == State.READY;
    }

    public void done() {
        state = State.IDLE;
    }

    public void clearCorrection() {
        correctionDeg = 0;
    }

    private static long ms(double v) {
        return (long) (v * 1e6);
    }
}
