package org.firstinspires.ftc.teamcode.diagnostics.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.modules.ZoneCheck;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.systems.Turret;

import java.util.List;

@Config
@Configurable
@TeleOp(name = "ZoneCheckOpMode", group = "Diagnostics")
public class ZoneCheckOpMode extends LinearOpMode {
    public static boolean logPosition = false;

    private List<LynxModule> hubs;
    private Follower follower;
    private ZoneCheck zoneCheck;
    private Turret turret;
    private Alliance alliance = Alliance.RED;
    private Pose poseFromAuto;
    private MultipleTelemetry telem;

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        Telemetry dashboardTelemetry = FtcDashboard.getInstance().getTelemetry();
        telem = new MultipleTelemetry(telemetry, dashboardTelemetry != null ? dashboardTelemetry : telemetry);

        follower = Constants.createFollower(hardwareMap);
        poseFromAuto = PoseStorage.take();

        if (poseFromAuto != null) {
            follower.setPose(poseFromAuto);
        } else {
            follower.setPose(new Pose(0, 0, 0));
        }

        zoneCheck = new ZoneCheck(alliance, 0, SystemConstants.Zone.mapPollen);
        turret = new Turret(hardwareMap, follower, alliance);

        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            follower.update();

            if (gamepad1.x || gamepad2.x) {
                alliance = Alliance.BLUE;
                zoneCheck.setAlliance(alliance);
            }
            if (gamepad1.b || gamepad2.b) {
                alliance = Alliance.RED;
                zoneCheck.setAlliance(alliance);
            }

            double fwd = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            follower.manual(fwd, strafe, turn);

            Pose currentPose = follower.pose();
            boolean inZone = zoneCheck.inZone(currentPose);
            int[] quadrant = zoneCheck.getZone();

            if (gamepad1.a || gamepad2.a || logPosition) {
                telemetry.log().add("Logged Pose -> X: %.2f, Y: %.2f, Heading: %.2f, InZone: %b",
                    currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()), inZone);
                logPosition = false;
            }

            turret.update();

            telem.addData("Alliance", alliance);
            telem.addData("X", currentPose.x());
            telem.addData("Y", currentPose.y());
            telem.addData("Heading Deg", Math.toDegrees(currentPose.heading()));
            telem.addData("In Zone", inZone);
            telem.addData("Quadrant X", quadrant[0]);
            telem.addData("Quadrant Y", quadrant[1]);
            telem.update();
        }
    }
}
