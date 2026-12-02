package org.firstinspires.ftc.teamcode.auto.modules;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.AutoConstants;

/**
 * Back-and-forth at a FLOWER with the scoopula (depollinator) down, so the POLLEN falls out onto it (operator
 * 2026-12-02). The robot holds the insert pose, backs straight out FLOWER_WIGGLE_BACK_IN along its heading, pushes
 * back in, FLOWER_WIGGLE_CYCLES times, FLOWER_WIGGLE_HALF_MS per move, and ends holding the insert pose.
 *
 * <p>Geometry (CAD "Full Bot.step", 2026-12-02; robot centre = CAD origin, which the Pinpoint offsets confirm): the
 * intake rollers reach 10.1 in ahead of the centre, and the scoopula wedge, down on the tiles, 10.7 - 12.2 in. At the
 * autos' flower poses the rollers stop 0.2 - 0.5 in short of the FLOWER and the wedge is ~1.5 - 2 in inside its
 * footprint (field/biobuzz_field.json). The default 1.5 in back-off takes the wedge almost out and back in.
 *
 * <p>Pure sequencing on the follower's hold; call {@link #update} every loop until it returns true.
 */
public final class FlowerWiggle {
    private final Pose in;
    private final Pose out;
    private final long halfMs;
    private final int moves;
    private long startMs = -1;
    private int lastPhase = -1;

    public FlowerWiggle(Pose insertPose) {
        in = insertPose;
        double back = AutoConstants.Autonomous.FLOWER_WIGGLE_BACK_IN;
        double h = insertPose.heading();
        out = new Pose(insertPose.x() - back * Math.cos(h), insertPose.y() - back * Math.sin(h), h);
        halfMs = Math.max(50, Math.round(AutoConstants.Autonomous.FLOWER_WIGGLE_HALF_MS));
        moves = 2 * Math.max(0, AutoConstants.Autonomous.FLOWER_WIGGLE_CYCLES);
    }

    /** True once every move is done (and the follower is holding the insert pose again). */
    public boolean update(Follower follower, long nowMs) {
        if (startMs < 0) {
            startMs = nowMs;
        }
        int phase = (int) Math.min(moves, (nowMs - startMs) / halfMs);   // even = out, odd = back in
        if (phase != lastPhase) {
            follower.hold(phase < moves && phase % 2 == 0 ? out : in);
            lastPhase = phase;
        }
        return phase >= moves;
    }
}
