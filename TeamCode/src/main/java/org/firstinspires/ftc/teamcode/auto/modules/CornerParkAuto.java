package org.firstinspires.ftc.teamcode.auto.modules;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PinpointGuard;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Park-only AUTO (2026-12-04, qual backup): start in the alliance's corner next to its LOADING ZONE, wait
 * {@link #startDelayS()}, drive one straight line into the zone, hold. No mechanisms move. Subclasses
 * RedCornerPark / BlueCornerPark give the poses (Dashboard-editable PathSteps there).
 *
 * <p>Start legality, Competition Manual G304 (checked 2026-12-04 against cm-html): own ALLIANCE side (red
 * columns A-C = x < 70.75), touching the perimeter wall, not touching a FLOWER, NOT in the LOADING ZONE, inside
 * 18 in, 4 POLLEN pre-loads touching the robot (drive team places them). Red corner = red wall (x = 0) and far
 * wall (y = 141.5); robot 18 long x 15 wide, heading 0 = long side along the far wall. Red LOADING ZONE
 * measured off biobuzz.webp (0.13 in/px): x 0-11.4, y 94.6-117.7 - the start footprint (y >= 126.4) clears it by
 * ~8.7 in; the nearest FLOWERs are 43.6 in along the far wall and ~47 in down the red wall.
 *
 * <p>Scoring, manual 10.5.4: PARK = at least partially in the LOADING ZONE, LEAVE = no longer touching the
 * perimeter wall, both judged at the end of AUTO. The park pose keeps the footprint 4 in off the red wall and
 * ~7 in into the zone. Blue = red point-mirrored through the field centre.
 */
public abstract class CornerParkAuto extends OpMode {
    protected abstract Alliance alliance();
    protected abstract Pose startPose();
    protected abstract Pose parkPose();
    protected abstract double startDelayS();
    /** Fraction of Foresight's max path speed for the drive (1 = none applied). */
    protected abstract double pathSpeed();

    private Follower follower;
    private PinpointGuard pinpointGuard;
    private final ElapsedTime sinceStart = new ElapsedTime();
    private boolean driving;
    private boolean parked;

    @Override
    public void init() {
        Constants.requireForesightMeasured();
        PoseStorage.clear();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startPose());
        pinpointGuard = new PinpointGuard(hardwareMap);
        pinpointGuard.begin();
        telemetry.addData("Corner park", alliance() + ": start " + fmt(startPose()) + " -> park " + fmt(parkPose()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.localizer.update();   // actuator-silent, as the solo autos
        if (pinpointGuard.update()) {
            follower.setPose(startPose());
        }
        telemetry.addData("Pinpoint", pinpointGuard.status());
        telemetry.addData("Place", alliance() + " corner " + fmt(startPose())
                + ": touching BOTH walls, 4 POLLEN touching the robot, then INIT and do not touch it");
        telemetry.addData("Start delay (s)", startDelayS());
        telemetry.update();
    }

    @Override
    public void start() {
        pinpointGuard.finish();
        follower.setPose(startPose());
        sinceStart.reset();
        driving = false;
        parked = false;
    }

    @Override
    public void loop() {
        follower.update();
        if (!driving && sinceStart.seconds() >= startDelayS()) {
            Path line = Paths.line(startPose(), parkPose()).heading(Interpolator.linear(startPose(), parkPose()));
            follower.holdEnd.set(true);
            follower.follow(withPathSpeed(line, pathSpeed()));
            driving = true;
        }
        if (driving && !parked && !follower.isBusy()) {
            parked = true;
        }
        Pose p = follower.pose();
        telemetry.addData("State", !driving ? "waiting " + String.format(java.util.Locale.US, "%.1f s",
                Math.max(0, startDelayS() - sinceStart.seconds())) : parked ? "PARKED (holding)" : "driving");
        telemetry.addData("Pose", fmt(p));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower == null) {
            return;
        }
        follower.manual(DrivePowers.zero());
        follower.update();
        PoseStorage.pose = follower.pose();
    }

    private Path withPathSpeed(Path path, double speed) {
        if (speed >= 1.0 || !(follower.algorithm() instanceof Foresight)) {
            return path;
        }
        return path.with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(Math.max(0.1, speed)));
    }

    private static String fmt(Pose p) {
        return String.format(java.util.Locale.US, "(%.1f, %.1f, %.0f deg)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
