package org.firstinspires.ftc.teamcode.diagnostics.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.logger.java.Datalogger;
import org.firstinspires.ftc.teamcode.logger.java.LoggerTelemetry;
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
    public static boolean log = false;
    public static double F = 0;
    public static double clampI = 200;
    public static double settlingBand = 0.02;   // fraction of target
    public static double minTolerance = 20;     // ticks/s floor so target = 0 can still settle
    public static double settleHoldMs = 100;    // must stay in band this long to count as settled
    public static boolean reversed = false;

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
    public static int dipDrop = 60;  // ticks/s below target that triggers recovery measurement
    private MultipleTelemetry telem;
    private LoggerTelemetry grapher;
    Datalogger datalog = new Datalogger("P", "I", "D", "F", "Observation", "Overshoot(t/s)", "Risetime (ms)", "Settling time (ms)", "Steady State Error(t/s)", "Recovery Time (s)");

    private final ElapsedTime runtime = new ElapsedTime();
    private double recoveryTime2 = 0;
    private boolean recovering = false;
    private final ElapsedTime recoveryTime = new ElapsedTime();

    @Override
    public void runOpMode() {
        Telemetry dashboardTelemetry = FtcDashboard.getInstance().getTelemetry();
        telem = new MultipleTelemetry(telemetry, dashboardTelemetry != null ? dashboardTelemetry : telemetry);
        grapher = new LoggerTelemetry(telem, hardwareMap.appContext, "PIDFTuner");
        PIDF pidf = new PIDF(P, I, D, F, clampI);
        DcMotorEx pollenTurret = hardwareMap.get(DcMotorEx.class, "top");
        DcMotorEx pollenTurret2 = hardwareMap.get(DcMotorEx.class, "bottom");
        pollenTurret.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pollenTurret2.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenTurret2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            if(reversed){
                pollenTurret.setDirection(DcMotorSimple.Direction.FORWARD);
                pollenTurret2.setDirection(DcMotorSimple.Direction.FORWARD);
            }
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
                recovering = false;
                recoveryTime2 = 0;

                runtime.reset();
            }
            // Detect velocity dip: drop by dipDrop ticks/s from target (or from a reasonable baseline)
            // A dip is when velocity drops significantly below where it was expected to be
            // A dip is when velocity drops significantly below where it was expected to be
            if (!recovering && !settled && target > 0 && vel < target - dipDrop) {
                recoveryTime.reset();
                recovering = true;
            }
            // Recovery: velocity rises back to within dipDrop of target
            if (recovering && vel >= target - dipDrop/2) {
                recovering = false;
                recoveryTime2 = recoveryTime.seconds();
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
            pollenTurret2.setPower(pow);

            grapher.addGraph("velocity", vel, "target velocity", target);
            telem.addData("Velocity", vel);
            telem.addData("Target Velocity", target);
            telem.addData("Power", pow);
            telem.addData("Runtime ms", now);
            telem.addData("Overshoot", overshoot);
            telem.addData("Overshoot %", overshootPct);
            telem.addData("Rise time ms", reached ? riseTimeMs : "Not reached");
            telem.addData("Recovery Time s", recoveryTime2);
            if (settled) {
                telem.addData("Settling time ms", settlingTimeMs);
                telem.addData("Steady state error", errorSum / errorSamples);
            } else {
                telem.addData("Settling time ms", "Not settled");
                telem.addData("Steady state error", "Not settled");
            }
            // grapher.update() calls writeGraphRow() and then updates the base telemetry (telem)
            grapher.update();

            lastTarget = target;
            if(log) {
                datalog.log(P, I, D, F, target, overshoot, riseTimeMs, settlingTimeMs, errorSamples > 0 ? errorSum / errorSamples : 0, recoveryTime2);
                log = false;
            }
            datalog.writeLine();
        }

        pollenTurret.setPower(0);
        pollenTurret2.setPower(0);
    }
}