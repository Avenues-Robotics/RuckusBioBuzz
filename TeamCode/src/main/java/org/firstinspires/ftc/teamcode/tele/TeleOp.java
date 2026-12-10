package org.firstinspires.ftc.teamcode.tele;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;
import org.firstinspires.ftc.teamcode.systems.Shooter;

/**
 * Shooting only (no drive yet). Init: driver 1 or 2 X = BLUE, B = RED. Start pose from the auto (PoseStorage) or
 * SystemConstants.TeleOp *_START_*. Hold driver 1 RIGHT TRIGGER to shoot: turret on its odometry aim, one camera
 * micro-adjustment on your alliance's up-facing CELL, then the gate opens and both intakes feed. Let go = gate shut,
 * intakes off. The follower only tracks the pose here (IDLE mode: drive motors stopped).
 */
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends OpMode {
    private Follower follower;
    private HiveTags hiveTags;
    private Shooter shooter;
    private Alliance alliance = Alliance.RED;
    private Pose autoPose;
    private long lastLoopNanos;
    private double dtMeanMs;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        autoPose = PoseStorage.take();
        if (SystemConstants.TeleOp.HIVE_CAMERA) hiveTags = new HiveTags(hardwareMap, false);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x || gamepad2.x) alliance = Alliance.BLUE;
        if (gamepad1.b || gamepad2.b) alliance = Alliance.RED;
        if (hiveTags != null) hiveTags.setCamera();
        telemetry.addData("Alliance (X blue, B red)", alliance);
        telemetry.addData("Start pose", autoPose != null ? "from auto" : "SystemConstants.TeleOp " + alliance + "_START");
        telemetry.addData("Hive camera", hiveTags == null ? "off" : hiveTags.status
                + (hiveTags.portal == null ? "" : " " + hiveTags.portal.getCameraState()));
        telemetry.addLine("Hold RIGHT TRIGGER to shoot");
    }

    @Override
    public void start() {
        follower.setPose(autoPose != null ? autoPose : startPose(alliance));
        shooter = new Shooter(hardwareMap, follower, alliance, hiveTags);
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            double dt = (now - lastLoopNanos) / 1e6;
            dtMeanMs = dtMeanMs == 0 ? dt : dtMeanMs + (dt - dtMeanMs) * 0.05;
        }
        lastLoopNanos = now;

        follower.update();
        if (hiveTags != null) hiveTags.setCamera();
        shooter.setShoot(gamepad1.right_trigger > SystemConstants.TeleOp.SHOOT_TRIGGER);
        shooter.update();

        Pose p = follower.pose();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Shot", shooter.phase() + (shooter.shooting() ? "  GATE OPEN" : ""));
        telemetry.addData("Camera", shooter.cameraUsed()
                ? String.format("%s corr %.2f deg -> trim %.2f deg", shooter.lastHive(), shooter.lastCameraCorrectionDeg(), shooter.cameraTrimDeg())
                : "no correction this pull");
        telemetry.addData("Turret", "%.1f deg%s%s", shooter.turretDeg(), shooter.turretAimed() ? " aimed" : "",
                shooter.turretCalibrated() ? "" : "  NOT CALIBRATED (Turret.TICKS_PER_DEG = 0)");
        telemetry.addData("Distance", "%.1f in", shooter.distance());
        telemetry.addData("Flywheel", "%.0f / %.0f%s", shooter.flywheelVelocity(), shooter.flywheelTarget(),
                shooter.canShootNow() ? " ready" : " not ready (speed, or distance outside HoodRegression.TABLE)");
        telemetry.addData("Hood", "%.1f deg", shooter.hoodDeg());
        telemetry.addData("Loop", "%.0f Hz (EMA of dt)", dtMeanMs > 0 ? 1000 / dtMeanMs : 0);
    }

    @Override
    public void stop() {
        if (hiveTags != null) hiveTags.close();
    }

    private static Pose startPose(Alliance alliance) {
        if (alliance == Alliance.BLUE) {
            return new Pose(SystemConstants.TeleOp.BLUE_START_X, SystemConstants.TeleOp.BLUE_START_Y,
                    Math.toRadians(SystemConstants.TeleOp.BLUE_START_HEADING_DEG));
        }
        return new Pose(SystemConstants.TeleOp.RED_START_X, SystemConstants.TeleOp.RED_START_Y,
                Math.toRadians(SystemConstants.TeleOp.RED_START_HEADING_DEG));
    }
}
