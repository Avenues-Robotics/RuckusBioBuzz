package org.firstinspires.ftc.teamcode.auto.modules;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PinpointGuard;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.systems.Turret;

/**
 * Park-only AUTO (2026-12-04, qual backup): the robot is shoved into the alliance's corner next to its LOADING
 * ZONE, facing the hives (red heading 0 = +x, blue 180). Wait {@link #startDelayS()}, step diagonally forward
 * off both walls to the CLEAR point, then straight into the zone, heading held the whole way, and hold. The
 * pollen turret is pre-positioned at Turret.RESET_POSE (0.8, as TeleOp relocalize parks it) during INIT -
 * allowed by R103 ("initializing an OpMode that pre-positions servos"), motionless once INIT completes (G304.H) -
 * and held there. Nothing else moves. Subclasses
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
 * perimeter wall, both judged at the end of AUTO. The park pose keeps the footprint 6 in off the red wall and
 * ~5 in into the zone. Blue = red point-mirrored through the field centre.
 */
public abstract class CornerParkAuto extends OpMode {
    protected abstract Alliance alliance();
    protected abstract Pose startPose();
    /** Diagonal clearance step off both walls before the drive to the zone. */
    protected abstract Pose clearPose();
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
        parkTurret();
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
        // Operator flow (2026-12-04): INIT with the robot sitting still (turret goes to 0.8 and holds - the Axon is
        // powered from here on), wait for Pinpoint OK, THEN shove it into the corner. Moving it after OK is fine:
        // start() sets the start pose again. Moving it BEFORE OK spoils the gyro bias (FINDINGS 2026-12-04).
        telemetry.addData("Place", pinpointGuard.status().startsWith("OK")
                ? "NOW shove it into the " + alliance() + " corner " + fmt(startPose())
                        + ", facing the hives, touching BOTH walls, 4 POLLEN touching it"
                : pinpointGuard.status().startsWith("NOT READY")
                        ? "Pinpoint FAILED - press STOP and INIT again, robot still"
                        : "WAIT - keep the robot still until Pinpoint says OK, then place it");
        telemetry.addData("Start delay (s)", startDelayS());
        telemetry.update();
    }

    @Override
    public void start() {
        pinpointGuard.finish();
        follower.setPose(startPose());
        parkTurret();
        sinceStart.reset();
        driving = false;
        parked = false;
    }

    @Override
    public void loop() {
        follower.update();
        if (!driving && sinceStart.seconds() >= startDelayS()) {
            Interpolator hold = Interpolator.constant(startPose());   // keep facing the hives
            Path route = Paths.path(
                    Paths.line(startPose(), clearPose()).heading(hold),
                    Paths.line(clearPose(), parkPose()).heading(hold));
            follower.holdEnd.set(true);
            follower.follow(withPathSpeed(route, pathSpeed()));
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

    /** Pollen turret to RESET_POSE through Turret's PWM range, so 0.8 is the same angle TeleOp parks at. */
    private void parkTurret() {
        Servo s = hardwareMap.tryGet(Servo.class, "pollenTurretServo");
        if (s == null) {
            return;
        }
        Turret.configurePwm(s);
        double lo = Math.min(SystemConstants.Turret.POLLEN_TURRET_MIN, SystemConstants.Turret.POLLEN_TURRET_MAX);
        double hi = Math.max(SystemConstants.Turret.POLLEN_TURRET_MIN, SystemConstants.Turret.POLLEN_TURRET_MAX);
        s.setPosition(Math.max(Math.max(0, lo), Math.min(Math.min(1, hi), SystemConstants.Turret.RESET_POSE)));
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
