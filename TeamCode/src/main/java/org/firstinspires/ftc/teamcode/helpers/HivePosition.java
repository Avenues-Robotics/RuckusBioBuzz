package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.SystemConstants;

import com.pedropathing.math.Pose;

public class HivePosition {


    public HivePosition() {}

    /** The bare rule, no hysteresis: the upper end (UP) at y >= HALF_Y. Turret uses {@link #upper(Pose, Boolean)}. */
    public static Pose target(Pose robot, Alliance alliance) {
        return target(alliance, robot.y() >= SystemConstants.HivePosition.HALF_Y);
    }

    public static Pose target(Alliance alliance, boolean upper) {
        if (alliance == Alliance.RED) {
            return upper ? new Pose(SystemConstants.HivePosition.RED_UP_X, SystemConstants.HivePosition.RED_UP_Y)
                    : new Pose(SystemConstants.HivePosition.RED_DOWN_X, SystemConstants.HivePosition.RED_DOWN_Y);
        }
        return upper ? new Pose(SystemConstants.HivePosition.BLUE_UP_X, SystemConstants.HivePosition.BLUE_UP_Y)
                : new Pose(SystemConstants.HivePosition.BLUE_DOWN_X, SystemConstants.HivePosition.BLUE_DOWN_Y);
    }

    /**
     * The upper end or not, with hysteresis: {@code previous} (null = no previous choice: the bare rule) is kept
     * until the robot is more than HALF_Y_HYSTERESIS_IN past HALF_Y on the other side.
     */
    public static boolean upper(Pose robot, Boolean previous) {
        double y = robot.y(), half = SystemConstants.HivePosition.HALF_Y;
        double band = Math.max(0, SystemConstants.HivePosition.HALF_Y_HYSTERESIS_IN);
        if (previous == null) return y >= half;
        if (previous && y < half - band) return false;
        if (!previous && y > half + band) return true;
        return previous;
    }
}
