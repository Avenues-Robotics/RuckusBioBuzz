package org.firstinspires.ftc.teamcode.systems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.SystemConstants.Shooter.robotState;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.modules.HoodRegression;
import org.firstinspires.ftc.teamcode.modules.ShotSequence;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;

public class Shooter {
    private final Turret turret;
    private final Flywheel flywheel;
    private final Hood hood;
    private final Gate gate;
    private final Intake intake;
    private final HiveTags hiveTags;
    private final Alliance alliance;
    private final ShotSequence sequence = new ShotSequence();

    private boolean triggerHeld = false;
    private robotState intakeWhenNotShooting = robotState.STOP;
    private double speedOffset = 0;
    private double distance = 0;
    private String lastHive = "";

    public Shooter(HardwareMap hardwareMap, Follower follower, Alliance alliance, HiveTags hiveTags) {
        this.turret = new Turret(hardwareMap, follower, alliance);
        this.flywheel = new Flywheel(hardwareMap);
        this.hood = new Hood(hardwareMap);
        this.gate = new Gate(hardwareMap);
        this.intake = new Intake(hardwareMap, gate);
        this.hiveTags = hiveTags;
        this.alliance = alliance;
    }

    public void update() {
        copySettingsIntoSequence();

        HiveTags.Hive hive = lookForHive();
        runSequence(hive);

        aimTurret();
        spinUpFlywheel();
        setHood();
        runIntake();
    }

    private void copySettingsIntoSequence() {
        sequence.useCamera = cameraAvailable() && SystemConstants.Shooter.CAMERA_NUDGE;
        sequence.cameraWaitS = SystemConstants.Shooter.CAMERA_WAIT_S;
        sequence.maxTrimDeg = SystemConstants.Shooter.MAX_CAMERA_TRIM_DEG;
        sequence.minGateOpenS = SystemConstants.Shooter.MIN_GATE_OPEN_S;
    }

    private boolean cameraAvailable() {
        return hiveTags != null && hiveTags.portal != null;
    }

    private HiveTags.Hive lookForHive() {
        if (!sequence.useCamera || !sequence.looking()) {
            return null;
        }

        HiveTags.Hive hive = hiveTags.find(alliance);
        if (hive != null) {
            lastHive = hive.name;
        }
        return hive;
    }

    private void runSequence(HiveTags.Hive hive) {
        boolean hiveSeen = hive != null;
        double correctionDeg = 0;
        long frameNanos = 0;

        if (hiveSeen) {
            correctionDeg = hive.correctionDeg;
            frameNanos = hive.frameNanos;
        }

        sequence.update(
                System.nanoTime(),
                triggerHeld,
                turret.aimed(),
                readyToShoot(),
                hiveSeen,
                correctionDeg,
                frameNanos
        );
    }

    private void aimTurret() {
        turret.setCameraTrimDeg(sequence.trimDeg());
        turret.update();
        distance = turret.distance();
    }

    private void spinUpFlywheel() {
        double targetSpeed = HoodRegression.targetSpeed(distance) + speedOffset;
        flywheel.setTarget(targetSpeed);
        flywheel.update();
    }

    private void setHood() {
        double hoodDeg = HoodRegression.hood(distance, flywheel.velocity());
        hood.setAngle(hoodDeg);
    }

    private void runIntake() {
        if (sequence.feeding()) {
            intake.update(robotState.SHOOT);
        } else {
            intake.update(intakeWhenNotShooting);
        }
    }

    private boolean readyToShoot() {
        return turret.aimed() && canShootNow();
    }

    public boolean canShootNow() {
        return HoodRegression.canShoot(distance, flywheel.velocity());
    }

    public void setShoot(boolean held) {
        triggerHeld = held;
    }

    public void setIdleIntake(robotState state) {
        if (state == robotState.SHOOT) {
            intakeWhenNotShooting = robotState.STOP;
        } else {
            intakeWhenNotShooting = state;
        }
    }

    public boolean shooting() {
        return gate.isOpen();
    }

    public ShotSequence.Phase phase() {
        return sequence.phase();
    }

    public double cameraTrimDeg() {
        return sequence.trimDeg();
    }

    public boolean cameraUsed() {
        return sequence.cameraUsed();
    }

    public double lastCameraCorrectionDeg() {
        return sequence.lastCorrectionDeg();
    }

    public String lastHive() {
        return lastHive;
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

    public boolean turretCalibrated() {
        return turret.calibrated();
    }
}
