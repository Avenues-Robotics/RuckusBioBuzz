package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.SystemConstants;

public class Flywheel {
    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private double target;
    private double written = Double.NaN;
    private double velocity;

    private double filteredVolts = Double.NaN;
    private double fScale = 1;
    private long lastVoltsNanos;

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, SystemConstants.Names.FLYWHEEL);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        writePidf();
    }

    public void setTarget(double ticksPerSecond) {
        target = Math.max(0, ticksPerSecond);
    }

    public void update() {
        compensateForBattery();
        motor.setDirection(SystemConstants.Flywheel.POLLEN_FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (target != written) {
            motor.setVelocity(target);
            written = target;
        }
        velocity = motor.getVelocity();
    }

    public double target() {
        return target;
    }

    public double velocity() {
        return velocity;
    }

    private void compensateForBattery() {
        if (!SystemConstants.Flywheel.F_VOLTAGE_COMP || battery == null) return;
        long now = System.nanoTime();
        double dt = (now - lastVoltsNanos) / 1e9;
        if (lastVoltsNanos != 0 && dt * 1000 < SystemConstants.Flywheel.F_COMP_UPDATE_MS) return;
        lastVoltsNanos = now;

        double volts = battery.getVoltage();
        if (volts < 6) return;
        double smoothing = Math.min(1, dt / Math.max(0.001, SystemConstants.Flywheel.F_COMP_TAU_S));
        filteredVolts = Double.isNaN(filteredVolts) ? volts : filteredVolts + (volts - filteredVolts) * smoothing;

        double scale = Math.max(0.85, Math.min(1.25, SystemConstants.Flywheel.F_NOMINAL_VOLTS / filteredVolts));
        if (Math.abs(scale - fScale) > 0.005 * fScale) {
            fScale = scale;
            writePidf();
        }
    }

    private void writePidf() {
        com.pedropathing.control.PIDFCoefficients pidf = SystemConstants.Flywheel.POLLEN_PIDF;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pidf.P, pidf.I, pidf.D, pidf.F * fScale));
    }
}
