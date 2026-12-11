package org.firstinspires.ftc.teamcode.tele;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;
import org.firstinspires.ftc.teamcode.systems.Shooter;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends OpMode {
    private List<LynxModule> hubs;
    private Follower follower;
    private HiveTags hiveTags;
    private Shooter shooter;
    private Alliance alliance = Alliance.RED;
    private Pose poseFromAuto;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.createFollower(hardwareMap);
        poseFromAuto = PoseStorage.take();

        if (SystemConstants.TeleOp.HIVE_CAMERA) {
            hiveTags = new HiveTags(hardwareMap, false);
        }
    }

    @Override
    public void init_loop() {
        pickAlliance();
        updateCamera();
        showInitTelemetry();
    }

    @Override
    public void start() {
        follower.setPose(startingPose());
        shooter = new Shooter(hardwareMap, follower, alliance, hiveTags);
    }

    @Override
    public void loop() {
        clearBulkCache();
        follower.update();
        updateCamera();

        boolean shootHeld = gamepad1.right_trigger > SystemConstants.TeleOp.SHOOT_TRIGGER;
        shooter.setShoot(shootHeld);
        shooter.update();

        showTelemetry();
    }

    @Override
    public void stop() {
        if (hiveTags != null) {
            hiveTags.close();
        }
    }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    private void pickAlliance() {
        if (gamepad1.x || gamepad2.x) {
            alliance = Alliance.BLUE;
        }
        if (gamepad1.b || gamepad2.b) {
            alliance = Alliance.RED;
        }
    }

    private void updateCamera() {
        if (hiveTags != null) {
            hiveTags.setCamera();
        }
    }

    private Pose startingPose() {
        if (poseFromAuto != null) {
            return poseFromAuto;
        }

        if (alliance == Alliance.BLUE) {
            return new Pose(
                    SystemConstants.TeleOp.BLUE_START_X,
                    SystemConstants.TeleOp.BLUE_START_Y,
                    Math.toRadians(SystemConstants.TeleOp.BLUE_START_HEADING_DEG)
            );
        }

        return new Pose(
                SystemConstants.TeleOp.RED_START_X,
                SystemConstants.TeleOp.RED_START_Y,
                Math.toRadians(SystemConstants.TeleOp.RED_START_HEADING_DEG)
        );
    }

    private void showInitTelemetry() {
        telemetry.addData("Alliance (X blue, B red)", alliance);

        if (poseFromAuto != null) {
            telemetry.addData("Start pose", "from auto");
        } else {
            telemetry.addData("Start pose", alliance + " start in SystemConstants.TeleOp");
        }

        telemetry.addData("Hive camera", cameraStatus());
        telemetry.addLine("Hold RIGHT TRIGGER to shoot");
    }

    private String cameraStatus() {
        if (hiveTags == null) {
            return "off";
        }
        if (hiveTags.portal == null) {
            return hiveTags.status;
        }
        return hiveTags.status + " " + hiveTags.portal.getCameraState();
    }

    private void showTelemetry() {
        showPose();
        showShot();
        showCamera();
        showTurret();
        showFlywheelAndHood();
    }

    private void showPose() {
        Pose pose = shooter.pose();
        double headingDeg = Math.toDegrees(pose.heading());

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", pose.x(), pose.y(), headingDeg);
        telemetry.addData("Lead", "%.0f ms", SystemConstants.Shooter.LEAD_MS);
    }

    private void showShot() {
        telemetry.addData("Shot", shooter.phase());
        telemetry.addData("Gate", shooter.shooting() ? "OPEN" : "closed");
    }

    private void showCamera() {
        telemetry.addData("Camera hive", shooter.lastHive());
        telemetry.addData("Camera snap this pull", shooter.cameraUsed());
        telemetry.addData("Pose corrections", shooter.poseCorrections());
        telemetry.addData("Rejected frames", shooter.rejectedFrames());
        telemetry.addData("Last correction", "%.2f in", shooter.lastCorrectionIn());
        telemetry.addData("Offset not yet in odometry", "%.2f in", shooter.poseOffsetIn());
    }

    private void showTurret() {
        telemetry.addData("Turret", "%.1f deg", shooter.turretDeg());
        telemetry.addData("Turret aimed", shooter.turretAimed());

        if (!shooter.turretCalibrated()) {
            telemetry.addLine("Turret NOT CALIBRATED (Turret.TICKS_PER_DEG = 0)");
        }
    }

    private void showFlywheelAndHood() {
        telemetry.addData("Distance", "%.1f in", shooter.distance());
        telemetry.addData("Flywheel", "%.0f / %.0f", shooter.flywheelVelocity(), shooter.flywheelTarget());
        telemetry.addData("Flywheel ready", shooter.canShootNow());
        telemetry.addData("Hood", "%.1f deg", shooter.hoodDeg());
    }
}
