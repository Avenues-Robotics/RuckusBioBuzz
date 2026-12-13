package org.firstinspires.ftc.teamcode.systems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.HivePosition;

public class Turret {
    private final DcMotorEx motor;
    private Follower follower;
    private Alliance alliance;

    private double targetDeg;
    private double targetRateDegS;
    private double integral;
    private double power;
    private long lastNanos;
    private boolean unwinding;

    private Pose aimPose;
    private double goalOffsetX;
    private double goalOffsetY;
    private boolean lockForward;
    private boolean parked;
    private Boolean upperHive;

    public Turret(DcMotorEx motor) {
        this.motor = motor;
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zeroHere();
    }

    public Turret(HardwareMap hardwareMap, Follower follower, Alliance alliance) {
        this(hardwareMap.get(DcMotorEx.class, SystemConstants.Names.TURRET));
        this.follower = follower;
        this.alliance = alliance;
    }

    public void update() {
        if (follower != null) aim();
        hold();
    }

    private void aim() {
        boolean tracking = !parked && !lockForward;
        double wanted = parked ? SystemConstants.Turret.PARK_DEG : lockForward ? 0 : bearingToGoalDeg();
        double nearest = wanted + 360 * Math.round((targetDeg - wanted) / 360);
        double reachable = nearest;
        if (reachable > SystemConstants.Turret.MAX_DEG) reachable -= 360;
        if (reachable < SystemConstants.Turret.MIN_DEG) reachable += 360;
        if (reachable != nearest) unwinding = true;
        setTarget(reachable, tracking ? bearingRateDegS() : 0);
        if (unwinding && Math.abs(targetDeg - angleDeg()) <= SystemConstants.Turret.AIM_TOL_DEG) unwinding = false;
    }

    private void hold() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;
        if (!calibrated()) {
            setPower(0);
            return;
        }
        double error = targetDeg - angleDeg();
        double rateError = targetRateDegS - rateDegS();
        integral = clamp(integral + error * dt, SystemConstants.Turret.I_LIMIT);
        double out = SystemConstants.Turret.KP * error
                + SystemConstants.Turret.KPV * rateError
                + SystemConstants.Turret.KV * targetRateDegS
                + SystemConstants.Turret.KI * integral;
        if (Math.abs(error) > SystemConstants.Turret.AIM_TOL_DEG) out += SystemConstants.Turret.KS * Math.signum(error);
        setPower(clamp(out, SystemConstants.Turret.MAX_POWER));
    }

    public Pose goal(Pose robot) {
        upperHive = HivePosition.upper(robot, upperHive);
        Pose hive = HivePosition.target(alliance, upperHive);
        return new Pose(hive.x() + goalOffsetX, hive.y() + goalOffsetY);
    }

    public double distance() {
        Pose turret = turretPose();
        Pose goal = goal(robotPose());
        return Math.hypot(goal.x() - turret.x(), goal.y() - turret.y());
    }

    private double bearingToGoalDeg() {
        Pose turret = turretPose();
        Pose goal = goal(robotPose());
        double fieldAngle = Math.atan2(goal.y() - turret.y(), goal.x() - turret.x());
        return Math.toDegrees(AngleUnit.normalizeRadians(fieldAngle - turret.heading()));
    }

    private double bearingRateDegS() {
        if (aimPose != null) return 0;
        Pose turret = turretPose();
        Pose goal = goal(robotPose());
        double dx = goal.x() - turret.x();
        double dy = goal.y() - turret.y();
        double distanceSquared = Math.max(1, dx * dx + dy * dy);
        Velocity robot = follower.velocity();
        double fieldAngleRate = (dy * robot.vx - dx * robot.vy) / distanceSquared;
        return Math.toDegrees(fieldAngleRate - robot.omega);
    }

    private Pose robotPose() {
        return aimPose != null ? aimPose : follower.pose();
    }

    private Pose turretPose() {
        Pose robot = robotPose();
        double forward = SystemConstants.Turret.FORWARD_IN;
        double left = SystemConstants.Turret.LEFT_IN;
        double cos = Math.cos(robot.heading());
        double sin = Math.sin(robot.heading());
        return new Pose(robot.x() + forward * cos - left * sin, robot.y() + forward * sin + left * cos, robot.heading());
    }

    public boolean aimed() {
        return follower != null && aimPose == null && !parked && !unwinding && calibrated()
                && Math.abs(targetDeg - angleDeg()) <= SystemConstants.Turret.AIM_TOL_DEG;
    }

    public boolean unwinding() {
        return unwinding;
    }

    public void setAimPose(Pose robotPose) {
        aimPose = robotPose;
    }

    public void setGoalOffset(double dx, double dy) {
        goalOffsetX = dx;
        goalOffsetY = dy;
    }

    public void setLockForward(boolean lock) {
        lockForward = lock;
    }

    public void setParked(boolean parked) {
        this.parked = parked;
    }

    public boolean calibrated() {
        return SystemConstants.Turret.TICKS_PER_DEG > 0;
    }

    public double angleDeg() {
        return calibrated() ? motor.getCurrentPosition() / SystemConstants.Turret.TICKS_PER_DEG : 0;
    }

    public double rateDegS() {
        return calibrated() ? motor.getVelocity() / SystemConstants.Turret.TICKS_PER_DEG : 0;
    }

    public double ticks() {
        return motor.getCurrentPosition();
    }

    public double targetDeg() {
        return targetDeg;
    }

    public double targetRateDegS() {
        return targetRateDegS;
    }

    public double power() {
        return power;
    }

    public void setTargetDeg(double deg) {
        setTarget(deg, 0);
    }

    public void setTarget(double deg, double rateDegS) {
        targetDeg = Math.max(SystemConstants.Turret.MIN_DEG, Math.min(SystemConstants.Turret.MAX_DEG, deg));
        boolean atLimit = targetDeg != deg;
        targetRateDegS = atLimit ? 0 : rateDegS;
    }

    public boolean atTarget() {
        return calibrated()
                && Math.abs(targetDeg - angleDeg()) <= SystemConstants.Turret.AIM_TOL_DEG
                && Math.abs(rateDegS()) <= SystemConstants.Turret.SETTLED_RATE_DEG_S;
    }

    public void zeroHere() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetDeg = 0;
        targetRateDegS = 0;
        integral = 0;
    }

    public void resetIntegral() {
        integral = 0;
    }

    public void setPower(double p) {
        motor.setDirection(SystemConstants.Turret.REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        power = p;
        motor.setPower(p);
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
