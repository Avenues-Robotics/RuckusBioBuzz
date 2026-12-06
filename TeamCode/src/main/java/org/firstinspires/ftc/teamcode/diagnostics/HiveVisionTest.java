package org.firstinspires.ftc.teamcode.diagnostics;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.ClassFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.pipelines.HivePipeline;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.File;
import java.util.List;

@TeleOp(name = "Hive Vision Test", group = "Diagnostics")
public class HiveVisionTest extends OpMode {
    private final HivePipeline hive = new HivePipeline();
    private VisionPortal portal;
    private File folder;
    private int saved;
    private boolean lastA;

    @Override
    public void init() {
        WebcamName cam = hardwareMap.tryGet(WebcamName.class, SystemConstants.Camera.WEBCAM_NAME);
        if (cam == null) {
            List<WebcamName> all = ClassFactory.getInstance().getCameraManager().getAllWebcams();
            if (!all.isEmpty()) cam = all.get(0);
        }
        if (cam == null) {
            telemetry.addLine("No webcam found");
            return;
        }
        portal = new VisionPortal.Builder()
                .setCamera(cam)
                .setCameraResolution(new Size(SystemConstants.Camera.WIDTH, SystemConstants.Camera.HEIGHT))
                .addProcessor(hive)
                .build();
        folder = new File(AppUtil.FIRST_FOLDER, "hive");
        folder.mkdirs();
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        if (gamepad1.x) hive.alliance = Alliance.BLUE;
        if (gamepad1.b) hive.alliance = Alliance.RED;
        if (gamepad1.a && !lastA && folder != null) {
            saved++;
            hive.saveTo = new File(folder, "hive_" + hive.alliance + "_" + System.currentTimeMillis() + ".png").getPath();
        }
        lastA = gamepad1.a;

        HivePipeline.Result r = hive.result;
        telemetry.addData("Alliance (X blue, B red)", hive.alliance);
        telemetry.addData("Camera", portal == null ? "none" : portal.getCameraState());
        telemetry.addData("FPS", portal == null ? 0 : portal.getFps());
        telemetry.addData("Hive", r.found ? "FOUND" : "not found");
        telemetry.addData("Angle deg (+ = right)", "%.1f", r.angleDeg);
        telemetry.addData("Offset px", "%.0f", r.offsetPx);
        telemetry.addData("Box", "x %.0f y %.0f w %.0f h %.0f", r.boxX, r.boxY, r.boxW, r.boxH);
        telemetry.addData("Rim candidates", r.candidates);
        telemetry.addData("Pipeline ms per frame", "%.1f", r.processMs);
        telemetry.addData("Frames saved (A)", saved + " -> " + (folder == null ? "-" : folder.getPath()));
    }

    @Override
    public void stop() {
        if (portal != null) portal.close();
        hive.release();
    }
}
