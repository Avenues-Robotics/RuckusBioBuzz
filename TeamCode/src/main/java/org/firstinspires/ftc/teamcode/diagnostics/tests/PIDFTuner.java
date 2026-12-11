package org.firstinspires.ftc.teamcode.diagnostics.tests;
import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utility.PIDF;
@Config
@Configurable
public class PIDFTuner extends LinearOpMode {
    public static int target = 0;
    private int lastTarget = target+1;
    private boolean reached = false;
    private boolean firstPass = false;
    private boolean above = true;

    private boolean peakingPositive;
    private int peak = 0;
    public static double P = 0;
    public static double I = 0;
    public static double D = 0;
    public static double F = 0;
    public static double clampI = 200;
    ElapsedTime runtime = new ElapsedTime();
    @Override
    public void runOpMode() {

        DcMotorEx pollenTurret;
        PIDF pidf = new PIDF(P,I,D,F, clampI);
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pollenTurret");
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();
        while (opModeIsActive()) {
            double vel = pollenTurret.getVelocity();
            int riseTime = 0;

            if(target != lastTarget){
                firstPass = true;
                if(lastTarget > target){
                    above = false;
                    peakingPositive = false;
                }else{
                    above = true;
                    peakingPositive = true;
                }
                reached = false;
                runtime.reset();
            }else if(above && !reached){
                if(vel > target) {
                    riseTime = (int)runtime.milliseconds();
                }
                reached = true;
            }else if(!above && !reached){
                if(vel < target) {
                    riseTime = (int)runtime.milliseconds();
                }
                reached = true;
            }
            if(reached && firstPass){
                if(above && peak < vel){
                    peak = (int) vel;
                }else if(!above && peak > vel) {
                    peak = (int) vel;
                }
            }



            pidf.setTarget(target);
            pidf.update(vel);
            telemetry.addData("Velocity", vel);
            telemetry.addData("Target Velocity", target);
            telemetry.addData("Runtime ms", runtime.milliseconds());
            telemetry.addData("Overshoot", above?peak-target:target-peak);
            if(riseTime != 0) {
                telemetry.addData("Rise time ms", riseTime);
            }
            telemetry.update();
            lastTarget = target;

        }

    }
}