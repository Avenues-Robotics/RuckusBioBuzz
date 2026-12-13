package org.firstinspires.ftc.teamcode.systems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.SystemConstants.Shooter.robotState;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.HivePosition;
import org.firstinspires.ftc.teamcode.modules.CameraPoseCorrection;
import org.firstinspires.ftc.teamcode.modules.HoodRegression;
import org.firstinspires.ftc.teamcode.modules.ShotSequence;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;

public class Shooter {
    private final Follower follower;
    private final Turret turret;
    private final Flywheel flywheel;
    private final Hood hood;
    private final Gate gate;
    private final Intake intake;
    private final HiveTags hiveTags;
    private final Alliance alliance;
    private final ShotSequence sequence = new ShotSequence();
    private final CameraPoseCorrection poseCorrection = new CameraPoseCorrection();

    private boolean triggerHeld = false;
    private robotState intakeWhenNotShooting = robotState.STOP;
    private double speedOffset = 0;
    private double distance = 0;
    private String lastHive = "";

    private double poseOffsetX = 0;
    private double poseOffsetY = 0;
    private long lastUsedFrameNanos = 0;
    private long lastCorrectionNanos = 0;
    private int poseCorrections = 0;
    private int rejectedFrames = 0;
    private double lastCorrectionIn = 0;

    public Shooter(HardwareMap hardwareMap, Follower follower, Alliance alliance, HiveTags hiveTags) {
        this.follower = follower;
        this.turret = new Turret(hardwareMap, follower, alliance);
        this.flywheel = new Flywheel(hardwareMap);
        this.hood = new Hood(hardwareMap);
        this.gate = new Gate(hardwareMap);
        this.intake = new Intake(hardwareMap, gate);
        this.hiveTags = hiveTags;
        this.alliance = alliance;
    }

    public void update() {
        turret.readSensors();
        copySettings();
        recordPose();

        HiveTags.Hive hive = lookForHive();
        runSequence(hive);
        correctPoseFromCamera(hive);
        saveOffsetIntoOdometryWhenStill();

        aimTurret();
        spinUpFlywheel();
        setHood();
        runIntake();
    }

    private void copySettings() {
        sequence.useCamera = cameraCorrectsPose() && SystemConstants.Shooter.CAMERA_NUDGE;
        sequence.cameraWaitS = SystemConstants.Shooter.CAMERA_WAIT_S;
        sequence.minGateOpenS = SystemConstants.Shooter.MIN_GATE_OPEN_S;

        poseCorrection.historySeconds = SystemConstants.CameraPose.HISTORY_S;
        poseCorrection.maxJumpIn = SystemConstants.CameraPose.MAX_JUMP_IN;
        poseCorrection.turretForwardIn = SystemConstants.Turret.FORWARD_IN;
        poseCorrection.turretLeftIn = SystemConstants.Turret.LEFT_IN;
    }

    private boolean cameraCorrectsPose() {
        boolean cameraAvailable = hiveTags != null && hiveTags.portal != null;
        return cameraAvailable && SystemConstants.CameraPose.ENABLED;
    }

    private void recordPose() {
        Pose pose = pose();
        poseCorrection.record(System.nanoTime(), pose.x(), pose.y(), pose.heading(), turret.angleDeg());
    }

    private HiveTags.Hive lookForHive() {
        if (!cameraCorrectsPose()) {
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
        long frameNanos = 0;

        if (hiveSeen) {
            frameNanos = hive.frameNanos;
        }

        sequence.update(
                System.nanoTime(),
                triggerHeld,
                turret.aimed(),
                readyToShoot(),
                hiveSeen,
                frameNanos
        );
    }

    private void correctPoseFromCamera(HiveTags.Hive hive) {
        if (hive == null) {
            return;
        }

        boolean snap = sequence.snapPoseNow();
        boolean newFrame = hive.frameNanos != lastUsedFrameNanos;
        boolean waitedLongEnough = millisSince(lastCorrectionNanos) >= SystemConstants.CameraPose.MIN_INTERVAL_MS;

        if (!snap && !(newFrame && waitedLongEnough)) {
            return;
        }

        Pose hivePosition = HivePosition.ofCluster(hive.name);
        if (hivePosition == null) {
            return;
        }

        lastUsedFrameNanos = hive.frameNanos;
        CameraPoseCorrection.Shift shift = poseCorrection.correction(
                hive.frameNanos,
                hivePosition.x(),
                hivePosition.y(),
                hive.forwardIn,
                hive.rightIn
        );

        if (shift == null) {
            rejectedFrames++;
            return;
        }

        double blend = snap ? 1.0 : SystemConstants.CameraPose.BLEND;
        movePose(shift.dx * blend, shift.dy * blend);
    }

    private void movePose(double dx, double dy) {
        poseOffsetX += dx;
        poseOffsetY += dy;
        poseCorrection.shiftHistory(dx, dy);

        lastCorrectionNanos = System.nanoTime();
        lastCorrectionIn = Math.hypot(dx, dy);
        poseCorrections++;
    }

    private void saveOffsetIntoOdometryWhenStill() {
        boolean hasOffset = poseOffsetX != 0 || poseOffsetY != 0;
        if (!hasOffset) {
            return;
        }

        Velocity velocity = follower.velocity();
        double speed = Math.hypot(velocity.vx, velocity.vy);
        if (speed > SystemConstants.CameraPose.STILL_SPEED_IN_S) {
            return;
        }

        Pose corrected = pose();
        follower.setPose(corrected);
        poseOffsetX = 0;
        poseOffsetY = 0;
    }

    private void aimTurret() {
        turret.setPoseOffset(poseOffsetX, poseOffsetY);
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

    private static double millisSince(long nanos) {
        return (System.nanoTime() - nanos) / 1e6;
    }

    public Pose pose() {
        Pose odometry = follower.pose();
        return new Pose(odometry.x() + poseOffsetX, odometry.y() + poseOffsetY, odometry.heading());
    }

    public void resetPoseCorrection() {
        poseOffsetX = 0;
        poseOffsetY = 0;
        poseCorrection.clear();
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

    public boolean cameraUsed() {
        return sequence.cameraUsed();
    }

    public String lastHive() {
        return lastHive;
    }

    public int poseCorrections() {
        return poseCorrections;
    }

    public int rejectedFrames() {
        return rejectedFrames;
    }

    public double lastCorrectionIn() {
        return lastCorrectionIn;
    }

    public double poseOffsetIn() {
        return Math.hypot(poseOffsetX, poseOffsetY);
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
