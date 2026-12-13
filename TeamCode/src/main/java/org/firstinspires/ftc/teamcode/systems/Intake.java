package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.SystemConstants;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.helpers.Alliance;

public class Intake {
    private DcMotor intakeLeft, intakeRight;
    HardwareMap hardwareMap;
    private SystemConstants.Shooter.robotState currentState = SystemConstants.Shooter.robotState.STOP;
    private Gate gate;
    private int lastSign = 0;
    private long lastDriveNanos = 0;

    public Intake(HardwareMap hardwareMap, Gate gate) {
        this.hardwareMap = hardwareMap;
        this.gate = gate;

        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public SystemConstants.Shooter.robotState getState(){
        return currentState;
    }

    public void update(SystemConstants.Shooter.robotState state) {
        currentState = state;
        double power = 0;
        boolean gateOpen = false;
        if (state == SystemConstants.Shooter.robotState.INTAKE) {
            power = SystemConstants.Intake.INTAKE_FEED_POWER;
        } else if (state == SystemConstants.Shooter.robotState.REJECT) {
            power = -SystemConstants.Intake.INTAKE_FEED_POWER;
        }else if(state == SystemConstants.Shooter.robotState.SHOOT){
            power = SystemConstants.Intake.SHOOT_FEED_POWER;
            gateOpen = true;
        }
        if(gateOpen){
            gate.open();
        }else{
            gate.close();
        }
        if (SystemConstants.Intake.INTAKE_REVERSED) {
            power = -power;
        }
        double powerL = SystemConstants.Intake.INTAKE_LEFT_REVERSED ? -power : power;
        double powerR = SystemConstants.Intake.INTAKE_RIGHT_REVERSED ? -power : power;

        long now = System.nanoTime();
        int sign = (int) Math.signum(power);
        if (sign != 0 && lastSign != 0 && sign != lastSign && now - lastDriveNanos < SystemConstants.Intake.REVERSE_BRAKE_MS * 1e6) {
            powerL = 0;
            powerR = 0;
        } else if (sign != 0) {
            lastSign = sign;
            lastDriveNanos = now;
        }
        intakeLeft.setPower(powerL);
        intakeRight.setPower(powerR);
    }
}
