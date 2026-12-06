package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.SystemConstants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.HivePosition;

public class Shooter {
    private final ElapsedTime shootTimer = new ElapsedTime();
    private final Turret aiming;
    private final Flywheel flywheel;
    private final HivePosition hivePosition;
    private Gate shooterGate;
    private boolean lockForward;
    private boolean manualShoot;

    private enum states {
            RESET, TRACK, SHOOT
    }
    states state = states.TRACK;

    public Shooter(HardwareMap hardwareMap, Follower follower, Alliance alliance, Gamepad gamepad) {
        hivePosition = new HivePosition();
        aiming = new Turret(hardwareMap, follower, new HivePosition(), alliance, gamepad);
        flywheel = new Flywheel(hardwareMap, aiming);
        shooterGate = new Gate(hardwareMap);
    }
    public void setAimPose(com.pedropathing.math.Pose robotPose) {
        aiming.setAimPose(robotPose);
    }

    public void setManualShoot(boolean shoot) {
        manualShoot = shoot;
    }

    public void setLockForward(boolean lock) {
        lockForward = lock;
        aiming.setLockForward(lock);
    }

    public boolean lockedForward() {
        return lockForward;
    }

    /** TeleOp driver 2: aim-point shift (field frame, in) and flywheel y-intercept (ticks/s). */
    public void setAimOffsets(double goalDx, double goalDy, double speedOffset) {
        aiming.setGoalOffset(goalDx, goalDy);
        flywheel.setSpeedOffset(speedOffset);
    }

    /** The point the shooter aims at for a robot at {@code robot} (hive + driver 2's offset). */
    public Pose goal(Pose robot) {
        return aiming.goal(robot);
    }

    public boolean shooting(){
        return state == states.SHOOT;
    }

    public void update() {
        flywheel.update();

        switch (state) {
            case RESET:
                shooterGate.closeGate();

                aiming.update();
                if (!aiming.unwinding()) state = states.TRACK;
                break;
            case TRACK:
            case SHOOT:
                aiming.update();
                if (aiming.unwinding()) {
                    state = states.RESET;
                } else if (manualShoot) {
                    if (state == states.SHOOT) {
                        if (shootTimer.seconds() >= SystemConstants.Shooter.MIN_GATE_OPEN_S
                                && !flywheelReady(SystemConstants.Shooter.HOLD_SPEED_FRACTION)) {
                            state = states.TRACK;
                        }
                    } else if (flywheelReady(SystemConstants.Flywheel.AT_SPEED_FRACTION)) {
                        state = states.SHOOT;
                        shootTimer.reset();
                    }
                } else {
                    state = states.TRACK;
                }
                if (state == states.SHOOT) {
                    shooterGate.openGate();
                } else {
                    shooterGate.closeGate();
                }
                break;
        }
    }

    private boolean flywheelReady(double speedFraction) {
        return flywheel.atSpeedPollen(speedFraction);
    }

    public boolean ready() {
        return state == states.SHOOT;
    }
    public states getState(){
        return state;
    }
    public String stateName() {
        return state.name();
    }

    public void setTurretParked(boolean parked) {
        aiming.setParked(parked);
    }

    public double pollenVelocity() { return flywheel.pollenVelocity(); }
    public double pollenCommand() { return flywheel.pollenCommand(); }
    public double flywheelFScale() { return flywheel.fScale(); }
    public boolean pollenAimed() { return aiming.pollenAimed(); }
}
