package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;

@TeleOp(name = "Hive Tag Test", group = "Diagnostics")
public class HiveTagTest extends OpMode {
    private HiveTags hiveTags;
    private Alliance alliance = Alliance.RED;

    @Override
    public void init() {
        hiveTags = new HiveTags(hardwareMap, true);
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b) alliance = Alliance.RED;
        boolean cameraSet = hiveTags.setCamera();

        telemetry.addData("Alliance (X blue, B red)", alliance);
        telemetry.addData("Camera", hiveTags.portal == null ? hiveTags.status : hiveTags.status + " " + hiveTags.portal.getCameraState() + (cameraSet ? "" : " (exposure not set yet)"));
        telemetry.addData("FPS", hiveTags.portal == null ? 0 : hiveTags.portal.getFps());

        HiveTags.Hive target = hiveTags.find(alliance);
        if (target == null) {
            telemetry.addLine("TARGET: none");
        } else {
            telemetry.addData("TARGET", target.name);
            telemetry.addData("Turn turret deg (+ = right)", "%.2f", target.correctionDeg);
            telemetry.addData("Distance from turret in", "%.1f", target.distanceIn);
        }

        for (HiveTags.Hive hive : hiveTags.all()) {
            telemetry.addLine();
            telemetry.addLine(hive.name + (hive.active ? "  ACTIVE (facing up)" : "  not active (ignored)"));
            telemetry.addData("  opening tilt deg (+ up)", "%.1f", hive.tiltDeg);
            telemetry.addData("  tags seen %", hive.percentOfTags);
            telemetry.addData("  correction deg", "%.2f", hive.correctionDeg);
            telemetry.addData("  distance in", "%.1f", hive.distanceIn);
            telemetry.addData("  height above camera in", "%.1f", hive.heightAboveCameraIn);
            telemetry.addData("  frame age ms", "%.0f", hive.ageMs());
        }
    }

    @Override
    public void stop() {
        hiveTags.close();
    }
}
