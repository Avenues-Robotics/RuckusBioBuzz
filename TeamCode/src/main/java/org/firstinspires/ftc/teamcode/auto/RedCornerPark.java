package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.modules.CornerParkAuto;
import org.firstinspires.ftc.teamcode.auto.modules.PathStep;
import org.firstinspires.ftc.teamcode.helpers.Alliance;

/** Park-only AUTO from the red corner into the red LOADING ZONE (see CornerParkAuto for the legality check). */
@Config
@Configurable
@Autonomous(name = "Red Corner Park", group = "Auto")
public class RedCornerPark extends CornerParkAuto {
    // Start: shoved into the red wall + far wall corner, facing the hives (+x): footprint x 0.1-18.1, y 126.4-141.4.
    public static PathStep START = new PathStep(9.100, 133.900, 0.000);
    // Clearance: 6 in forward (+x) and 6 in off the far wall, before the drive down to the zone.
    public static PathStep CLEAR = new PathStep(15.100, 127.900, 0.000);
    // Park: footprint x 6-24 (6 in off the red wall: LEAVE), y 98.5-113.5 - zone x 0-11.4, y 94.6-117.7 (PARK).
    public static PathStep PARK = new PathStep(15.000, 106.000, 0.000);
    /** Wait this long after START before driving (e.g. to let the partner's auto go first). */
    public static double START_DELAY_S = 0;
    /** Fraction of the follower's max path speed. */
    public static double PATH_SPEED = 0.6;

    @Override protected Alliance alliance() { return Alliance.RED; }
    @Override protected Pose startPose() { return START.toPose(); }
    @Override protected Pose clearPose() { return CLEAR.toPose(); }
    @Override protected Pose parkPose() { return PARK.toPose(); }
    @Override protected double startDelayS() { return START_DELAY_S; }
    @Override protected double pathSpeed() { return PATH_SPEED; }
}
