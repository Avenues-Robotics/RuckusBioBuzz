package org.firstinspires.ftc.teamcode.diagnostics.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pipelines.tools.ColorTuner;
import org.firstinspires.ftc.vision.VisionPortal;

@Disabled
@TeleOp(name = "Color Tuner Test", group = "TeleOp")
public class colorTunerTest extends LinearOpMode {

    ColorTuner detector;
    VisionPortal portal;


    @Override
    public void runOpMode() {

        detector = new ColorTuner(telemetry); // pass telemetry here

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(detector)
                .build();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.update();
        }

        portal.close();
    }
}