package org.firstinspires.ftc.teamcode.systems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.modules.HoodRegression;
import org.firstinspires.ftc.teamcode.modules.ShotSequence;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;

/**
 * Turret + flywheel + hood + gate + both intake motors. The flywheel always runs at the regression speed for the
 * odometry distance and the hood follows the measured speed. setShoot(true) (TeleOp: driver 1 right trigger) runs
 * modules/ShotSequence: odometry aim, one camera micro-adjustment (HiveTags, own alliance, ACTIVE CELL only), then
 * the gate opens and both intakes feed (Intake SHOOT) while the turret is aimed and HoodRegression.canShoot.
 * One Gate object: Intake drives it, so nothing else may open or close it.
 */
public class Shooter {
    private final Turret turret;
    private final Flywheel flywheel;
    private final Hood hood;
    private final Gate gate;
    private final Intake intake;
    private final HiveTags hiveTags;
    private final Alliance alliance;
    private final ShotSequence sequence = new ShotSequence();

    private boolean shootPressed;
    private SystemConstants.Shooter.robotState idleIntake = SystemConstants.Shooter.robotState.STOP;
    private double speedOffset;
    private double distance;
    private String lastHive = "";

    /** hiveTags may be null (no camera): the sequence then shoots on odometry alone. */
    public Shooter(HardwareMap hardwareMap, Follower follower, Alliance alliance, HiveTags hiveTags) {
        turret = new Turret(hardwareMap, follower, alliance);
        flywheel = new Flywheel(hardwareMap);
        hood = new Hood(hardwareMap);
        gate = new Gate(hardwareMap);
        intake = new Intake(hardwareMap, gate);
        this.hiveTags = hiveTags;
        this.alliance = alliance;
    }

    public void update() {
        sequence.useCamera = SystemConstants.Shooter.CAMERA_NUDGE && hiveTags != null && hiveTags.portal != null;
        sequence.cameraWaitS = SystemConstants.Shooter.CAMERA_WAIT_S;
        sequence.maxTrimDeg = SystemConstants.Shooter.MAX_CAMERA_TRIM_DEG;
        sequence.minGateOpenS = SystemConstants.Shooter.MIN_GATE_OPEN_S;

        HiveTags.Hive hive = sequence.looking() && sequence.useCamera ? hiveTags.find(alliance) : null;
        if (hive != null) lastHive = hive.name;
        sequence.update(System.nanoTime(), shootPressed, turret.aimed(), readyToShoot(),
                hive != null, hive == null ? 0 : hive.correctionDeg, hive == null ? 0 : hive.frameNanos);

        turret.setCameraTrimDeg(sequence.trimDeg());
        turret.update();
        distance = turret.distance();
        flywheel.setTarget(HoodRegression.targetSpeed(distance) + speedOffset);
        flywheel.update();
        hood.setAngle(HoodRegression.hood(distance, flywheel.velocity()));

        intake.update(sequence.feeding() ? SystemConstants.Shooter.robotState.SHOOT : idleIntake);
    }

    private boolean readyToShoot() {
        return turret.aimed() && HoodRegression.canShoot(distance, flywheel.velocity());
    }

    public void setShoot(boolean pressed) {
        shootPressed = pressed;
    }

    /** What the intakes do when not shooting (INTAKE / REJECT / STOP); SHOOT is ignored here. */
    public void setIdleIntake(SystemConstants.Shooter.robotState state) {
        idleIntake = state == SystemConstants.Shooter.robotState.SHOOT ? SystemConstants.Shooter.robotState.STOP : state;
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

    public boolean canShootNow() {
        return HoodRegression.canShoot(distance, flywheel.velocity());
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
