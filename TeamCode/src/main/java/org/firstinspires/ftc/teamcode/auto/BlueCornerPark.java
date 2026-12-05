package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.modules.CornerParkAuto;
import org.firstinspires.ftc.teamcode.auto.modules.PathStep;
import org.firstinspires.ftc.teamcode.helpers.Alliance;

/** Park-only AUTO from the blue corner into the blue LOADING ZONE (see CornerParkAuto for the legality check). */
@Config
@Configurable
@Autonomous(name = "Blue Corner Park", group = "Auto")
public class BlueCornerPark extends CornerParkAuto {
    // Start: blue wall + audience wall corner (red's start point-mirrored).
    public static PathStep START = new PathStep(132.400, 7.600, 180.000);
    // Clearance: red mirrored: 6 in forward (-x) and 6 in off the audience wall, before the drive down to the zone.
    public static PathStep CLEAR = new PathStep(126.400, 13.600, 180.000);
    // Park: red's park point-mirrored: 6 in off the blue wall, ~4 in into the blue LOADING ZONE.
    public static PathStep PARK = new PathStep(126.500, 35.500, 180.000);
    /** Wait this long after START before driving (e.g. to let the partner's auto go first). */
    public static double START_DELAY_S = 0;
    /** Fraction of the follower's max path speed. */
    public static double PATH_SPEED = 0.6;

    @Override protected Alliance alliance() { return Alliance.BLUE; }
    @Override protected Pose startPose() { return START.toPose(); }
    @Override protected Pose clearPose() { return CLEAR.toPose(); }
    @Override protected Pose parkPose() { return PARK.toPose(); }
    @Override protected double startDelayS() { return START_DELAY_S; }
    @Override protected double pathSpeed() { return PATH_SPEED; }
}
