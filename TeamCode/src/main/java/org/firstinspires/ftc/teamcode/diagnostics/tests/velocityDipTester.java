package org.firstinspires.ftc.teamcode.diagnostics.tests;
import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.logger.java.Datalogger;
import org.firstinspires.ftc.teamcode.utility.PIDF;
@Config
@Configurable
public class velocityDipTester extends LinearOpMode {

        public static int targetVelocity = 0;
        private int lastTarget = targetVelocity;
        private int lastVelocity = 0;
        public static int tolerance = 50;
        public static int dipTolerance = 50;
        private boolean reached = false;
        private boolean dipping = false;
        private double dipTime = 0;
        private int minDip = 0;
        private double recoveryTime = 0;
        private double lastDipTime = 0;
    Datalogger datalog = new Datalogger("Dip Time", "Velocity Drop From Target", "Recovery Time");



    @Override
    public void runOpMode() {
        DcMotorEx pollenTurret;
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pollenTurret");
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ElapsedTime timer = new ElapsedTime();



        waitForStart();
        while (opModeIsActive()) {
            int velocity = (int) pollenTurret.getVelocity();
            if(lastTarget != targetVelocity){
                reached = false;
            }
            if(!reached) {
                reached = velocity < targetVelocity + tolerance && velocity > targetVelocity - tolerance;
            }else{
                if(!dipping && velocity < lastVelocity-dipTolerance){//if dip occured
                    dipping = true;
                    lastDipTime = timer.seconds();
                }
            }
            if(dipping){
                if(lastVelocity < velocity){
                    dipTime = timer.seconds()-lastDipTime;
                    minDip = lastVelocity;
                }
                if(velocity >= targetVelocity){
                    dipping = false;
                    recoveryTime = timer.seconds()-lastDipTime;
                }
            }
            lastTarget=targetVelocity;
            lastVelocity = velocity;
            pollenTurret.setVelocity(targetVelocity);
            datalog.writeLine();
            telemetry.update();
        }

    }
}