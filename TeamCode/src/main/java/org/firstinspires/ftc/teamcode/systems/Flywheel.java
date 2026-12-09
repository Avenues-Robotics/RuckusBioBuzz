package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.SystemConstants;


import com.pedropathing.control.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.modules.Cache;
import org.firstinspires.ftc.teamcode.modules.ShootingRegression;

public class Flywheel {

    private final ShootingRegression regression;

    private final DcMotorEx pollenFlywheel;
    private final VelocityWriter pollenWriter;
    private double pollenTarget;
    private double pollenCommand;
    private double pollenVelocity;
    private final VoltageSensor battery;
    private double filteredVolts = Double.NaN;
    private double appliedFScale = 1.0;
    private long lastCompNs;
    private double speedOffset;
    public Flywheel(HardwareMap hardwareMap, Turret aiming) {
        regression = new ShootingRegression(aiming);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;

        pollenFlywheel = hardwareMap.get(DcMotorEx.class, "pollenTurret");

        pollenFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenFlywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        setVelocityPidf(pollenFlywheel, SystemConstants.Flywheel.POLLEN_PIDF);
        pollenWriter = new VelocityWriter(pollenFlywheel);
    }
    private static void setVelocityPidf(DcMotorEx flywheel, PIDFCoefficients pidf) {
        setVelocityPidf(flywheel, pidf, 1.0);
    }

    private static void setVelocityPidf(DcMotorEx flywheel, PIDFCoefficients pidf, double fScale) {
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new com.qualcomm.robotcore.hardware.PIDFCoefficients(pidf.P, pidf.I, pidf.D, pidf.F * fScale));
    }
    private void compensateF() {
        if (!SystemConstants.Flywheel.F_VOLTAGE_COMP || battery == null) return;
        long now = System.nanoTime();
        double dtS = lastCompNs == 0 ? 0 : (now - lastCompNs) / 1e9;
        if (lastCompNs != 0 && dtS * 1000 < SystemConstants.Flywheel.F_COMP_UPDATE_MS) return;
        lastCompNs = now;
        double v = battery.getVoltage();
        if (!(v > 6)) return;   // no reading / brownout: keep the last factor
        double tau = Math.max(1e-3, SystemConstants.Flywheel.F_COMP_TAU_S);
        filteredVolts = Double.isNaN(filteredVolts) ? v : filteredVolts + (v - filteredVolts) * Math.min(1, dtS / tau);
        double scale = Math.max(0.85, Math.min(1.25, SystemConstants.Flywheel.F_NOMINAL_VOLTS / filteredVolts));
        if (Math.abs(scale - appliedFScale) > 0.005 * appliedFScale) {
            setVelocityPidf(pollenFlywheel, SystemConstants.Flywheel.POLLEN_PIDF, scale);
            appliedFScale = scale;
        }
    }

    public void setSpeedOffset(double ticksPerSecond) {
        speedOffset = ticksPerSecond;
    }

    public void update(){
        compensateF();
        pollenTarget = Math.max(0, regression.shooterspeedpollen() + speedOffset);
        pollenCommand = pollenTarget;
        pollenWriter.set(pollenCommand, SystemConstants.Flywheel.POLLEN_FLYWHEEL_REVERSED);
        pollenVelocity = pollenFlywheel.getVelocity();
    }
    public double pollenVelocity() { return pollenVelocity; }
    public double pollenCommand() { return pollenCommand; }
    public double fScale() { return appliedFScale; }
    public boolean atSpeedPollen() { return atSpeedPollen(SystemConstants.Flywheel.AT_SPEED_FRACTION); }
    public boolean atSpeedPollen(double fraction) { return atSpeed(pollenVelocity, pollenTarget, fraction); }

    private static boolean atSpeed(double velocity, double target, double fraction) {
        return target > 0 && Math.abs(velocity - target) <= fraction * target;
    }

    private static final class VelocityWriter {
        private final DcMotorEx motor;
        private final Cache cache = new Cache();

        VelocityWriter(DcMotorEx motor) {
            this.motor = motor;
        }

        void set(double ticksPerSecond, boolean reversed) {
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            if (cache.changed(Cache.velocityKey(ticksPerSecond, reversed),
                    SystemConstants.Cache.VELOCITY_WRITES, SystemConstants.Cache.REFRESH_MS)) {
                motor.setVelocity(ticksPerSecond);
            }
        }
    }
}
