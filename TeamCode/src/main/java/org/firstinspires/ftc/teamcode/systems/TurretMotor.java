package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.SystemConstants.Names;
import org.firstinspires.ftc.teamcode.SystemConstants.Turret;

public class TurretMotor {
    public final DcMotorEx motor;
    private double targetDeg;
    private double integral;
    private long lastNanos;
    private double power;

    public TurretMotor(DcMotorEx motor) {
        this.motor = motor;
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zeroHere();
    }

    public TurretMotor(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotorEx.class, Names.TURRET));
    }

    public boolean calibrated() {
        return Turret.TICKS_PER_DEG > 0;
    }

    public double angleDeg() {
        return calibrated() ? motor.getCurrentPosition() / Turret.TICKS_PER_DEG : 0;
    }

    public double rateDegS() {
        return calibrated() ? motor.getVelocity() / Turret.TICKS_PER_DEG : 0;
    }

    public double ticks() {
        return motor.getCurrentPosition();
    }

    public double targetDeg() {
        return targetDeg;
    }

    public double power() {
        return power;
    }

    public void setTargetDeg(double deg) {
        targetDeg = Math.max(Turret.MIN_DEG, Math.min(Turret.MAX_DEG, deg));
    }

    public boolean atTarget() {
        return calibrated()
                && Math.abs(targetDeg - angleDeg()) <= Turret.AIM_TOL_DEG
                && Math.abs(rateDegS()) <= Turret.SETTLED_RATE_DEG_S;
    }

    public void zeroHere() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetDeg = 0;
        integral = 0;
    }

    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;
        if (!calibrated()) {
            setPower(0);
            return;
        }
        double error = targetDeg - angleDeg();
        integral = Math.max(-Turret.I_LIMIT, Math.min(Turret.I_LIMIT, integral + error * dt));
        double out = Turret.KP * error + Turret.KI * integral - Turret.KD * rateDegS();
        if (Math.abs(error) > Turret.AIM_TOL_DEG) out += Turret.KS * Math.signum(error);
        setPower(Math.max(-Turret.MAX_POWER, Math.min(Turret.MAX_POWER, out)));
    }

    public void setPower(double p) {
        motor.setDirection(Turret.REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        power = p;
        motor.setPower(p);
    }

    public void resetIntegral() {
        integral = 0;
    }
}
