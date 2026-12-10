package org.firstinspires.ftc.teamcode.systems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.modules.HoodRegression;

public class Shooter {
    private final Turret turret;
    private final Flywheel flywheel;
    private final Hood hood;
    private final Gate gate;

    private boolean shootPressed;
    private double speedOffset;
    private double distance;
    private long gateOpenedNanos;
    private SystemConstants.Shooter.robotState robotState;

    public Shooter(HardwareMap hardwareMap, Follower follower, Alliance alliance) {
        turret = new Turret(hardwareMap, follower, alliance);
        flywheel = new Flywheel(hardwareMap);
        hood = new Hood(hardwareMap);
        gate = new Gate(hardwareMap);
    }

    public void update() {
        turret.update();
        distance = turret.distance();
        flywheel.setTarget(HoodRegression.targetSpeed(distance) + speedOffset);
        flywheel.update();

        hood.setAngle(HoodRegression.hood(distance, flywheel.velocity()));

        if (gate.isOpen()) {
            if (robotState != SystemConstants.Shooter.robotState.SHOOT || (gateOpenLongEnough() && !readyToShoot())){
                gate.close();
                robotState = SystemConstants.Shooter.robotState.STOP;
            }

        } else if (robotState == SystemConstants.Shooter.robotState.SHOOT && readyToShoot()) {
            gate.open();
            gateOpenedNanos = System.nanoTime();
            robotState = SystemConstants.Shooter.robotState.SHOOT;
        }

    }

    private boolean readyToShoot() {
        return turret.aimed() && HoodRegression.canShoot(distance, flywheel.velocity());
    }

    private boolean gateOpenLongEnough() {
        return (System.nanoTime() - gateOpenedNanos) / 1e9 >= SystemConstants.Shooter.MIN_GATE_OPEN_S;
    }

    public void setShoot(boolean pressed) {
        shootPressed = pressed;
    }

    public boolean shooting() {
        return gate.isOpen();
    }

    public void setAimOffsets(double goalDx, double goalDy, double speedOffset) {
        turret.setGoalOffset(goalDx, goalDy);
        this.speedOffset = speedOffset;
    }

    public void setAimPose(Pose robotPose) {
        turret.setAimPose(robotPose);
    }

    public void setLockForward(boolean lock) {
        turret.setLockForward(lock);
    }

    public void setTurretParked(boolean parked) {
        turret.setParked(parked);
    }

    public Pose goal(Pose robot) {
        return turret.goal(robot);
    }

    public double distance() {
        return distance;
    }

    public double flywheelTarget() {
        return flywheel.target();
    }

    public double flywheelVelocity() {
        return flywheel.velocity();
    }

    public double hoodDeg() {
        return hood.angleDeg();
    }

    public double turretDeg() {
        return turret.angleDeg();
    }

    public boolean turretAimed() {
        return turret.aimed();
    }
}
