package org.firstinspires.ftc.teamcode.diagnostics.tests;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.logger.java.Datalogger;
import org.firstinspires.ftc.teamcode.utility.PIDF;

@Config
@Configurable
@TeleOp(name = "PIDFTuner", group = "Diagnostics")
public class PIDFTuner extends LinearOpMode {
    // Tunable via Dashboard / Panels
    public static int target = 0;
    public static double P = 0;
    public static double I = 0;
    public static double D = 0;
    public static double F = 0;
    public static double clampI = 200;
    public static double settlingBand = 0.02;   // fraction of target
    public static double minTolerance = 20;     // ticks/s floor so target = 0 can still settle
    public static double settleHoldMs = 100;    // must stay in band this long to count as settled

    // Step-response state
    private int lastTarget = Integer.MIN_VALUE; // guarantees the first loop counts as a new step
    private boolean rising = true;
    private boolean reached = false;
    private double riseTimeMs = -1;
    private double peak = 0;
    private double stepSize = 0;

    private double inBandSince = -1;
    private boolean settled = false;
    private double settlingTimeMs = -1;
    private double errorSum = 0;
    private int errorSamples = 0;
    Datalogger datalog = new Datalogger("P", "I", "D", "F", "Observation", "Overshoot(t/s)", "Risetime (ms)", "Settling time()", "Steady State Error(t/s)");

    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        PIDF pidf = new PIDF(P, I, D, F, clampI);
        DcMotorEx pollenTurret = hardwareMap.get(DcMotorEx.class, "pollenTurret");
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            pidf.newGains(P, I, D, F, clampI);
            double vel = pollenTurret.getVelocity();

            if (target != lastTarget) {
                rising = target > vel;
                stepSize = Math.abs(target - vel);
                peak = vel;
                reached = false;
                riseTimeMs = -1;
                settled = false;
                settlingTimeMs = -1;
                inBandSince = -1;
                errorSum = 0;
                errorSamples = 0;
                runtime.reset();
            }

            double now = runtime.milliseconds();

            if (!reached) {
                boolean crossed = rising ? vel >= target : vel <= target;
                if (crossed) {
                    reached = true;
                    riseTimeMs = now;
                }
            }

            if (reached) {
                peak = rising ? Math.max(peak, vel) : Math.min(peak, vel);
            }
            double overshoot = reached ? Math.max(0, rising ? peak - target : target - peak) : 0;
            double overshootPct = stepSize > 0 ? 100.0 * overshoot / stepSize : 0;

            double error = target - vel;
            double tolerance = Math.max(Math.abs(target) * settlingBand, minTolerance);
            if (Math.abs(error) <= tolerance) {
                if (inBandSince < 0) inBandSince = now;
                if (!settled && now - inBandSince >= settleHoldMs) {
                    settled = true;
                    settlingTimeMs = inBandSince;
                    errorSum = 0;
                    errorSamples = 0;
                }
                if (settled) {
                    errorSum += error;
                    errorSamples++;
                }
            } else {
                inBandSince = -1;
                settled = false;
            }

            pidf.setTarget(target);
            double pow = pidf.update(vel);
            pollenTurret.setPower(pow);

            telemetry.addData("Velocity", vel);
            telemetry.addData("Target Velocity", target);
            telemetry.addData("Power", pow);
            telemetry.addData("Runtime ms", now);
            telemetry.addData("Overshoot", overshoot);
            telemetry.addData("Overshoot %", overshootPct);
            telemetry.addData("Rise time ms", reached ? riseTimeMs : "Not reached");
            if (settled) {
                telemetry.addData("Settling time ms", settlingTimeMs);
                telemetry.addData("Steady state error", errorSum / errorSamples);
            } else {
                telemetry.addData("Settling time ms", "Not settled");
                telemetry.addData("Steady state error", "Not settled");
            }

            lastTarget = target;
            datalog.log(P, I, D, F,  overshoot, riseTimeMs, settlingTimeMs, errorSamples > 0 ? errorSum / errorSamples : 0);
            datalog.writeLine();
            telemetry.update();
        }

        pollenTurret.setPower(0);
    }
}