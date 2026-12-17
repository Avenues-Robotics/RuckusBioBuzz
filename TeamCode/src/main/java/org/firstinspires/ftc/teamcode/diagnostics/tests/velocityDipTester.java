package org.firstinspires.ftc.teamcode.diagnostics.tests;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.logger.java.Datalogger;

@Config
@Configurable
public class velocityDipTester extends LinearOpMode {

        public static int targetVelocity = 0;
        private int lastTarget = targetVelocity;
        private int lastVelocity = 0;
        public static int tolerance = 50;
        public static int dipTolerance = 60;  // ticks/s drop from target to trigger dip detection
        private boolean reached = false;
        private boolean dipping = false;
        private double dipStartTime = 0;
        private int dipDepth = 0;
        private double recoveryTime = 0;
        private double dipDuration = 0;
        private final ElapsedTime runtime = new ElapsedTime();

    Datalogger datalog = new Datalogger("targetVelocity", "dipDepth", "dipDuration_s", "recoveryTime_s", "isDipping");

    @Override
    public void runOpMode() {
        DcMotorEx pollenTurret;
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pollenTurret");
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();

        while (opModeIsActive()) {
            int velocity = (int) pollenTurret.getVelocity();

            // Check if we've reached target (within tolerance)
            if (!reached) {
                reached = velocity >= targetVelocity - tolerance && velocity <= targetVelocity + tolerance;
            }

            // Detect dip: velocity drops by dipTolerance below the last value
            if (!dipping && !reached && velocity < lastVelocity - dipTolerance) {
                dipping = true;
                dipStartTime = runtime.seconds();
                dipDepth = lastVelocity - velocity;
            }

            // Track dip duration
            if (dipping) {
                dipDuration = runtime.seconds() - dipStartTime;

                // Recovery: velocity returns to within tolerance of target
                if (velocity >= targetVelocity - tolerance) {
                    dipping = false;
                    recoveryTime = runtime.seconds() - dipStartTime;
                }
            }

            lastTarget = targetVelocity;
            lastVelocity = velocity;

            // Use RUN_POWER mode to apply target as power (simplified approach)
            // For velocity control, use RUN_TO_POSITION or PID control
            double power = targetVelocity > 0 ? 0.5 : 0.0;  // simple power approximation
            pollenTurret.setPower(power);

            // Log the data
            datalog.log(targetVelocity, dipDepth, dipDuration, recoveryTime, dipping);
            datalog.writeLine();

            telemetry.addData("Target Velocity", targetVelocity);
            telemetry.addData("Actual Velocity", velocity);
            telemetry.addData("Reached Target", reached);
            telemetry.addData("Dipping", dipping);
            if (dipping) {
                telemetry.addData("Dip Depth", dipDepth);
                telemetry.addData("Dip Duration", dipDuration);
                telemetry.addData("Recovery Time", recoveryTime);
            }
            telemetry.update();
        }
    }
}