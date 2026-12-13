package org.firstinspires.ftc.teamcode.logger.demoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.logger.java.Datalogger;

/*
This OpMode demonstrates Datalogger: it writes a CSV file you can download from the "Logs"
section of the logger web UI (or pull from /sdcard/FIRST/Datalogs on the robot).

  new Datalogger("a", "b")         creates the log; the columns are Time, a, b
                                   (the file is named after this OpMode)
  datalog.log(a, b)                writes one row (values in the same order as the columns)
  datalog.set("a", a)              or set values by name...
  datalog.writeLine()              ...and write a row when ready

The file is closed automatically when the OpMode stops. No hardware is needed.
*/

@TeleOp(name = "Datalogger Demo No Hardware", group = "Logger")
public class DataloggerDemoNoHardware extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Datalogger datalog = new Datalogger("Phase", "Loop", "Target", "Position", "Power");
        ElapsedTime runtime = new ElapsedTime();

        double position = 0;
        int loop = 0;

        // Rows can be written during INIT too.
        datalog.log("INIT", loop, 0, position, 0);
        telemetry.addLine("Datalogger Demo ready. Press START.");
        telemetry.update();

        waitForStart();
        datalog.resetTime(); // Time starts at 0 at START
        runtime.reset();

        while (opModeIsActive() && runtime.seconds() < 10.0) {
            double target = runtime.seconds() < 5.0 ? 1000 : 250; // a step halfway through
            double power = Math.max(-1, Math.min(1, 0.004 * (target - position)));
            position += power * 25 + (Math.random() - 0.5) * 4; // simple fake mechanism

            loop++;
            datalog.set("Phase", "RUNNING");
            datalog.set("Loop", loop);
            datalog.set("Target", target);
            datalog.set("Position", position);
            datalog.set("Power", power);
            datalog.writeLine();

            telemetry.addData("Position", "%.1f", position);
            telemetry.addData("Log file", datalog.getFile() != null ? datalog.getFile().getName() : "-");
            telemetry.update();
            sleep(20);
        }
    }
}
