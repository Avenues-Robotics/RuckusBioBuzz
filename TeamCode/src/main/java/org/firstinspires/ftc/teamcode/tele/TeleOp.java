package org.firstinspires.ftc.teamcode.tele;

import org.firstinspires.ftc.teamcode.Config;
import org.firstinspires.ftc.teamcode.SystemConstants;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.systems.Intake;

import java.util.List;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.helpers.AimOffsets;

import org.firstinspires.ftc.teamcode.fieldview.FieldView;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.PinpointGuard;
import org.firstinspires.ftc.teamcode.helpers.PoseStorage;
import org.firstinspires.ftc.teamcode.modules.Cache;
import org.firstinspires.ftc.teamcode.modules.PredictiveAiming;
import org.firstinspires.ftc.teamcode.systems.Scoopula;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.auto.BlueSoloAuto;
import org.firstinspires.ftc.teamcode.auto.RedSoloAuto;
import org.firstinspires.ftc.teamcode.pipelines.PollenCamera;
import org.firstinspires.ftc.teamcode.pipelines.PollenDetectionPipeline;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends OpMode {

    private Follower follower;
    private PredictiveAiming predictor;
    private PollenCamera camera;
    private Shooter shooterSystem;
    private List<LynxModule> hubs;
    private Alliance alliance = Alliance.RED;
    private Intake intake;
    private Scoopula scoopula;
    private final double[] dtMs = new double[256];
    private int dtCount;
    private long lastLoopNs;
    private final Cache telemetryCache = new Cache();
    private MultipleTelemetry out;
    private PinpointGuard pinpointGuard;
    private Pose autoEndPose;
    private boolean frozenWarned;
    private final AimOffsets offsets = new AimOffsets();
    private boolean lockForward;
    private double aimErrorRad = Double.NaN;
    private double holdTargetRad = Double.NaN;
    private final ElapsedTime sinceTurnStick = new ElapsedTime();
    private final ElapsedTime relocalizeHeld = new ElapsedTime();
    private final ElapsedTime sinceRelocalizeRelease = new ElapsedTime();
    private boolean turretParked;
    private boolean relocalizeHeldPrev;
    private boolean relocalizeDone;
    private String relocalizeNote = "";
    private boolean prevLeft, prevRight, prevUp, prevDown, prevOptions, prevShare;
    private boolean prevWallFar, prevWallOwn, prevWallLeft, prevWallRight;
    private String wallNote = "";
    private int wallClamps;
    private double fieldCentricOffset;
    private boolean prevD1Options;
    private double lastForward, lastLeft, lastTurn;

    @Override
    public void init() {
        out = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.createFollower(hardwareMap);
        autoEndPose = PoseStorage.take();
        if (autoEndPose != null) {
            follower.setPose(autoEndPose);
        }
        pinpointGuard = new PinpointGuard(hardwareMap);
        pinpointGuard.begin();
        predictor = new PredictiveAiming(follower);
        scoopula = new Scoopula(hardwareMap);
        if (SystemConstants.Camera.ENABLED) {
            camera = PollenCamera.open(hardwareMap, Config.telemetryEnabled());
        }
    }

    @Override
    public void init_loop() {
        // Either driver picks the alliance (operator 2026-12-03; D2 only since 2026-12-02).
        if (gamepad1.x || gamepad2.x) alliance = Alliance.BLUE;   // either driver picks at init (2026-12-03)
        if (gamepad1.b || gamepad2.b) alliance = Alliance.RED;
        if (pinpointGuard.update()) {
            restorePose();
        }
        out.addData("pinpoint", pinpointGuard.status());
        out.addData("alliance (D1 or D2: X blue, B red)", alliance);
        out.addData("start pose", startPoseText());
        // Controls 2026-12-02 (operator). The SCUF's right back paddle must be programmed to Y / TRIANGLE: a paddle
        // reports as whatever button it is mapped to, the SDK never sees a "paddle". SHARE / BACK still works too.
        out.addData("D1", "LT intake, LB reverse intake, RT shoot (gate opens at wheel speed), RB scoopula, hold right paddle (Y) = "
                + "relocalize, OPTIONS = field-centric re-zero ("
                + (SystemConstants.TeleOp.FIELD_CENTRIC ? "field" : "robot") + "-centric now)");
        out.addData("D2", "d-pad aim L/R + speed U/D, OPTIONS shooter lock, SHARE clear, robot flush on a wall: "
                + (SystemConstants.TeleOp.WALL_SNAP_COACH_VIEW ? "Y far / A own / X left / B right wall (coach's view)"
                        : "Y own / A far / X right / B left wall (coach's view)"));
        out.update();
    }

    @Override
    public void start() {
        // No auto pose: set the default start now, for the alliance picked at init (it can change until START).
        if (pinpointGuard.finish() || autoEndPose == null) {
            restorePose();
        }
        if (mechanismsEnabled()) {
            shooterSystem = new Shooter(hardwareMap, predictor, alliance);
            intake = new Intake(hardwareMap, alliance);
        }
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        if (lastLoopNs != 0) {
            dtMs[dtCount++ % dtMs.length] = (now - lastLoopNs) / 1e6;
        }
        lastLoopNs = now;
        Pose pose = follower.pose();
        if (mechanismsEnabled()) {   // not in TeleDriveProbe: its pose frame is not the field
            pose = clampToField(pose);
        }
        if (Config.telemetryEnabled()) {
            FieldView.publish(pose, predictor.predictPose(), alliance);
        }
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        if (mechanismsEnabled()) {
            driver2();
        }
        relocalize(pose);

        Swerve.setTranslationPriority(SystemConstants.TeleOp.TRANSLATION_PRIORITY);
        Gamepad sticks = driveSticks();
        double turn = -sticks.right_stick_x;
        double forward = -sticks.left_stick_y;
        double left = -sticks.left_stick_x;
        aimErrorRad = Double.NaN;
        if (lockForward && Math.abs(sticks.right_stick_x) < SystemConstants.TeleOp.AIM_STICK_OVERRIDE) {
            turn = aimTurn(pose);
            holdTargetRad = Double.NaN;
        } else {
            turn = headingHoldTurn(pose, forward, left, turn);
        }
        boolean d1Options = gamepad1.options || gamepad1.start;
        if (d1Options && !prevD1Options) {
            fieldCentricOffset = AngleUnit.normalizeRadians(pose.heading() - driversHeading(0));
            gamepad1.rumbleBlips(1);
        }
        prevD1Options = d1Options;
        if (SystemConstants.TeleOp.FIELD_CENTRIC) {
            double a = driversHeading(fieldCentricOffset) - pose.heading();
            double c = Math.cos(a), s = Math.sin(a);
            double rf = forward * c - left * s;
            double rl = forward * s + left * c;
            forward = rf;
            left = rl;
        }
        lastForward = forward;
        lastLeft = left;
        lastTurn = turn;
        follower.manual(forward, left, turn);
        follower.update();
        boolean frozen = pinpointGuard.frozenWhileTurning(pose.heading(), turn);
        if (frozen && !frozenWarned) {
            gamepad1.rumble(600);
        }
        frozenWarned = frozen;
        if (mechanismsEnabled()) {
            updateMechanisms();
        }

        if (!Config.telemetryEnabled() || !telemetryCache.due(SystemConstants.Cache.TELEMETRY_INTERVAL_MS)) {
            return;
        }
        addTelemetry(pose, frozen);
    }

    private void updateMechanisms() {
        shooterSystem.setLockForward(lockForward);
        shooterSystem.setAimOffsets(offsets.goalDx(), offsets.goalDy(), offsets.speedOffset());
        shooterSystem.setManualShoot(gamepad1.right_trigger > 0.5);
        shooterSystem.update();
        if(shooterSystem.shooting()){
            intake.shootFeed(true);
        }else {
            // LB = reverse (wins if both are held), LT = intake.
            intake.update(gamepad1.left_bumper, gamepad1.left_trigger > 0.5);
        }
        scoopula.update(gamepad1.right_bumper);
    }

    private void addTelemetry(Pose pose, boolean frozen) {
        if (frozen) {
            out.addData("WARNING", "Pinpoint heading FROZEN - aiming and odometry are wrong");
        }
        out.addData("alliance", alliance);
        out.addData("drive", SystemConstants.TeleOp.FIELD_CENTRIC
                ? String.format(java.util.Locale.US, "FIELD-centric (re-zero %+.0f deg, D1 OPTIONS)",
                        Math.toDegrees(fieldCentricOffset))
                : "robot-centric");
        out.addData("mode", lockForward
                ? "SHOOTER LOCK - turret forward, heading aims, no zone (D2 OPTIONS)"
                : "turret tracking, RT shoots (no in-zone auto-shoot)");
        out.addData("heading hold", !SystemConstants.TeleOp.HEADING_HOLD ? "OFF"
                : Double.isNaN(holdTargetRad) ? "idle" : String.format(java.util.Locale.US, "holding %.1f deg",
                        Math.toDegrees(holdTargetRad)));
        if (lockForward && !Double.isNaN(aimErrorRad)) {
            out.addData("aim error (deg)", Math.round(Math.toDegrees(aimErrorRad) * 10) / 10.0);
        }
        out.addData("aim offset", String.format(java.util.Locale.US, "%+d %s (%.1f, %.1f in)  speed %+d (%+.0f t/s)",
                Math.abs(offsets.lateralClicks()), offsets.lateralClicks() >= 0 ? "R" : "L",
                offsets.goalDx(), offsets.goalDy(), offsets.speedClicks(), offsets.speedOffset()));
        if (!relocalizeNote.isEmpty()) {
            out.addData("relocalize", relocalizeNote);
        }
        if (!wallNote.isEmpty()) {
            out.addData("wall", wallNote);
        }
        out.addData("x", pose.x());
        out.addData("y", pose.y());
        out.addData("heading (deg)", Math.toDegrees(pose.heading()));
        if (shooterSystem != null) {
            out.addData("in zone", shooterSystem.inZone());
            out.addData("ready", shooterSystem.ready());
            out.addData("pollen wheel (ticks/s)", Math.round(shooterSystem.pollenVelocity()) + " / " + Math.round(shooterSystem.pollenCommand()));
            out.addData("F volt scale", Math.round(shooterSystem.flywheelFScale() * 1000) / 1000.0);
            out.addData("SOTM lead (ms)", Math.round(shooterSystem.sotmLeadMs()));
        }
        if (camera != null) {
            PollenDetectionPipeline p = camera.pipeline();
            PollenDetectionPipeline.Clump best = p != null ? p.getBestClump() : null;
            out.addData("camera", camera.status());
            out.addData("pollen", best != null ? best.toString() : "none seen");
        }
        addLoopStats();
        out.update();
    }

    protected Gamepad driveSticks() {
        return gamepad1;
    }

    protected boolean mechanismsEnabled() {
        return true;
    }

    protected Follower drivetrainFollower() {
        return follower;
    }

    protected double headingHoldTargetRad() {
        return holdTargetRad;
    }

    protected double[] lastDriveCommand() {
        return new double[] {lastForward, lastLeft, lastTurn};
    }

    private void driver2() {
        boolean wallFar = gamepad2.y, wallOwn = gamepad2.a, wallLeft = gamepad2.x, wallRight = gamepad2.b;
        boolean left = gamepad2.dpad_left, right = gamepad2.dpad_right;
        boolean up = gamepad2.dpad_up, down = gamepad2.dpad_down;
        boolean options = gamepad2.options || gamepad2.start;
        boolean share = gamepad2.share || gamepad2.back;
        Pose now = follower.pose();
        if (left && !prevLeft) offsets.nudgeLateral(-1, shooterSystem.lastShotPose(), now, alliance);
        if (right && !prevRight) offsets.nudgeLateral(1, shooterSystem.lastShotPose(), now, alliance);
        if (up && !prevUp) offsets.nudgeSpeed(1);
        if (down && !prevDown) offsets.nudgeSpeed(-1);
        if (share && !prevShare) offsets.reset();
        if (options && !prevOptions) {
            lockForward = !lockForward;
            gamepad1.rumbleBlips(lockForward ? 2 : 1);
            gamepad2.rumbleBlips(lockForward ? 2 : 1);
        }
        // Wall snap (8287b8c6, fixed 2026-12-04): robot flush against a wall, one PRESS sets the coordinate
        // across that wall and squares the heading to the nearest 90 deg; the other coordinate is kept.
        // Coach's view (WALL_SNAP_COACH_VIEW): Y = far wall, A = own alliance wall, X = left wall, B = right.
        // Red coach stands behind x = 0 facing +x (left = +y); blue behind x = FIELD_SIZE facing -x.
        boolean flip = (alliance == Alliance.BLUE) != !SystemConstants.TeleOp.WALL_SNAP_COACH_VIEW;
        if (wallFar && !prevWallFar) wallSnap(true, !flip, now);
        if (wallOwn && !prevWallOwn) wallSnap(true, flip, now);
        if (wallLeft && !prevWallLeft) wallSnap(false, !flip, now);
        if (wallRight && !prevWallRight) wallSnap(false, flip, now);
        prevWallFar = wallFar;
        prevWallOwn = wallOwn;
        prevWallLeft = wallLeft;
        prevWallRight = wallRight;

        prevLeft = left;
        prevRight = right;
        prevUp = up;
        prevDown = down;
        prevOptions = options;
        prevShare = share;
    }

    /**
     * Driver 2 wall snap: {@code xWall} = a wall at x = 0 / FIELD_SIZE (else y), {@code highSide} = the
     * FIELD_SIZE one. The robot centre sits the footprint's half-extent off the wall at the squared heading:
     * half width (RELOCALIZE_X, 7.5 in) when a side touches, half length (RELOCALIZE_Y, 9 in) for front/back.
     */
    private void wallSnap(boolean xWall, boolean highSide, Pose was) {
        double h = AngleUnit.normalizeRadians(Math.round(was.heading() / (Math.PI / 2)) * (Math.PI / 2));
        double gap = xWall ? halfExtentX(h) : halfExtentY(h);
        double v = highSide ? SystemConstants.Zone.FIELD_SIZE - gap : gap;
        Pose snapped = xWall ? new Pose(v, was.y(), h) : new Pose(was.x(), v, h);
        follower.setPose(snapped);
        fieldCentricOffset = 0;
        holdTargetRad = Double.NaN;
        gamepad2.rumbleBlips(1);
        wallNote = String.format(java.util.Locale.US, "snap %s = %.1f, heading %.0f deg (was %.1f, %.1f, %.0f deg)",
                xWall ? "x" : "y", v, Math.toDegrees(h), was.x(), was.y(), Math.toDegrees(was.heading()));
    }

    /**
     * Odometry can not put the robot through a wall: if the footprint (at the current heading) pokes more than
     * WALL_CLAMP_TOL_IN outside the field, pull the pose back to touching it, per axis. Only fixes an error
     * that points OUT of the field; it costs one loop of motion when it fires (the pose is the last update's).
     */
    private Pose clampToField(Pose p) {
        if (!SystemConstants.TeleOp.WALL_CLAMP || !Double.isFinite(p.x()) || !Double.isFinite(p.y())
                || !Double.isFinite(p.heading())) {
            return p;
        }
        double field = SystemConstants.Zone.FIELD_SIZE;
        double ex = halfExtentX(p.heading()), ey = halfExtentY(p.heading());
        double x = Math.max(ex, Math.min(field - ex, p.x()));
        double y = Math.max(ey, Math.min(field - ey, p.y()));
        double tol = SystemConstants.TeleOp.WALL_CLAMP_TOL_IN;
        if (Math.abs(x - p.x()) <= tol && Math.abs(y - p.y()) <= tol) {
            return p;
        }
        Pose clamped = new Pose(x, y, p.heading());
        follower.setPose(clamped);
        wallClamps++;
        wallNote = String.format(java.util.Locale.US, "clamp #%d: (%.1f, %.1f) -> (%.1f, %.1f)",
                wallClamps, p.x(), p.y(), x, y);
        return clamped;
    }

    /** Field-x half-extent (in) of the robot footprint at heading h: half length along h, half width across. */
    private static double halfExtentX(double h) {
        return Math.abs(Math.cos(h)) * SystemConstants.TeleOp.RELOCALIZE_Y
                + Math.abs(Math.sin(h)) * SystemConstants.TeleOp.RELOCALIZE_X;
    }

    private static double halfExtentY(double h) {
        return Math.abs(Math.sin(h)) * SystemConstants.TeleOp.RELOCALIZE_Y
                + Math.abs(Math.cos(h)) * SystemConstants.TeleOp.RELOCALIZE_X;
    }

    private double aimTurn(Pose pose) {
        Pose lead = SystemConstants.PredictiveAiming.SOTM_ENABLED ? predictor.leadPose()
                : predictor.leadPose(SystemConstants.PredictiveAiming.CENTER, 0);
        Pose goal = shooterSystem.goal(lead);
        double target = Math.atan2(goal.y() - lead.y(), goal.x() - lead.x());
        double w = follower.velocity().omega;
        double projected = pose.heading() + w * SystemConstants.TeleOp.AIM_BRAKE_LINEAR
                + w * Math.abs(w) * SystemConstants.TeleOp.AIM_BRAKE_QUADRATIC;
        aimErrorRad = AngleUnit.normalizeRadians(target - pose.heading());
        double err = AngleUnit.normalizeRadians(target - projected);
        double max = SystemConstants.TeleOp.AIM_MAX_TURN;
        return Math.max(-max, Math.min(max, SystemConstants.TeleOp.AIM_KP * err));
    }

    private double headingHoldTurn(Pose pose, double forward, double left, double stickTurn) {
        if (Math.abs(stickTurn) >= SystemConstants.TeleOp.HOLD_STICK_DEADBAND) {
            sinceTurnStick.reset();
        }
        boolean translating = Math.hypot(forward, left) > SystemConstants.TeleOp.HOLD_DRIVE_DEADBAND;
        if (!SystemConstants.TeleOp.HEADING_HOLD || !translating
                || Math.abs(stickTurn) >= SystemConstants.TeleOp.HOLD_STICK_DEADBAND) {
            holdTargetRad = Double.NaN;
            return stickTurn;
        }
        double w = follower.velocity().omega;
        if (Double.isNaN(holdTargetRad)) {
            if (sinceTurnStick.seconds() < SystemConstants.TeleOp.HOLD_CAPTURE_S
                    && Math.abs(w) > Math.toRadians(SystemConstants.TeleOp.HOLD_CAPTURE_RATE_DEG_S)) {
                return stickTurn;
            }
            holdTargetRad = pose.heading();
        }
        double projected = pose.heading() + w * SystemConstants.TeleOp.AIM_BRAKE_LINEAR
                + w * Math.abs(w) * SystemConstants.TeleOp.AIM_BRAKE_QUADRATIC;
        double err = AngleUnit.normalizeRadians(holdTargetRad - projected);
        double max = SystemConstants.TeleOp.HOLD_MAX_TURN;
        return Math.max(-max, Math.min(max, SystemConstants.TeleOp.HOLD_KP * err));
    }

    private void relocalize(Pose pose) {
        // Right back paddle, programmed to Y / TRIANGLE on the SCUF; SHARE / BACK as before, as a backup.
        boolean held = gamepad1.y || gamepad1.back;
        boolean released = !held && relocalizeHeldPrev;
        if (held && !relocalizeHeldPrev) {
            relocalizeHeld.reset();
            relocalizeDone = false;
            turretParked = true;
            shooterSystem.setTurretParked(true);
        }
        if (released) {
            sinceRelocalizeRelease.reset();
        }

        if (released && !relocalizeDone && relocalizeHeld.seconds() >= SystemConstants.TeleOp.RELOCALIZE_HOLD_S) {
            Pose spot = relocalizePose();
            follower.setPose(spot);
            fieldCentricOffset = 0;
            holdTargetRad = Double.NaN;
            relocalizeDone = true;
            // Operator 2026-12-04: relocalize resets EVERY offset - driver 2's aim shift (it cancels odometry
            // drift, which relocalize just removed) and speed offset too. Wall snap (D2) does not.
            boolean hadAimOffsets = offsets.lateralClicks() != 0 || offsets.speedClicks() != 0
                    || offsets.goalDx() != 0 || offsets.goalDy() != 0;
            offsets.reset();
            gamepad1.rumble(400);
            if (hadAimOffsets) {
                gamepad2.rumble(400);
            }
            relocalizeNote = String.format(java.util.Locale.US, "set to (%.1f, %.1f, %.0f deg), was (%.1f, %.1f, %.0f deg)%s",
                    spot.x(), spot.y(), Math.toDegrees(spot.heading()), pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                    hadAimOffsets ? "; aim offsets cleared" : "");
        }
        if (turretParked && !held && sinceRelocalizeRelease.seconds() >= SystemConstants.TeleOp.RESET_TIMER_SEC) {
            turretParked = false;
            shooterSystem.setTurretParked(false);
        }
        relocalizeHeldPrev = held;
    }

    private double driversHeading(double offset) {
        return (alliance == Alliance.BLUE ? Math.PI : 0) + offset;
    }

    private Pose relocalizePose() {
        double x = SystemConstants.TeleOp.RELOCALIZE_X;
        double y = SystemConstants.TeleOp.RELOCALIZE_Y;
        double h = Math.toRadians(SystemConstants.TeleOp.RELOCALIZE_HEADING_DEG);
        if (alliance == Alliance.BLUE) {
            double field = SystemConstants.Zone.FIELD_SIZE;
            return new Pose(field - x, field - y, AngleUnit.normalizeRadians(h + Math.PI));
        }
        return new Pose(x, y, AngleUnit.normalizeRadians(h));
    }

    private void restorePose() {
        follower.setPose(autoEndPose != null ? autoEndPose : noAutoStartPose());
    }

    /**
     * Start pose when no auto ran before this TeleOp (PoseStorage empty: auto skipped to save battery, app
     * restarted, second TeleOp run). The PinpointGuard reset at init zeroes the pose, so without this TeleOp
     * would start at (0, 0, 0) - the red/audience corner, facing +x - and aim at the hive from there.
     * Default: the alliance's auto start (RedSoloAuto / BlueSoloAuto START_STEP), where the drive team already
     * places the robot. SystemConstants.TeleOp.NO_AUTO_START_CORNER = true uses the relocalize corner instead.
     */
    private Pose noAutoStartPose() {
        if (SystemConstants.TeleOp.NO_AUTO_START_CORNER) {
            return relocalizePose();
        }
        return (alliance == Alliance.BLUE ? BlueSoloAuto.START_STEP : RedSoloAuto.START_STEP).toPose();
    }

    private String startPoseText() {
        Pose p = autoEndPose != null ? autoEndPose : noAutoStartPose();
        String where = autoEndPose != null ? "from the auto"
                : "NO AUTO POSE - place the robot at the " + alliance + " "
                + (SystemConstants.TeleOp.NO_AUTO_START_CORNER ? "relocalize corner" : "auto start");
        return String.format(java.util.Locale.US, "%s (%.1f, %.1f, %.0f deg)",
                where, p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private void addLoopStats() {
        int n = Math.min(dtCount, dtMs.length);
        if (n == 0) {
            return;
        }
        double[] sorted = java.util.Arrays.copyOf(dtMs, n);
        double sum = 0;
        for (double d : sorted) {
            sum += d;
        }
        java.util.Arrays.sort(sorted);
        double mean = sum / n;
        double p90 = sorted[Math.min(n - 1, (int) Math.ceil(0.9 * n) - 1)];
        out.addData("loop Hz (1/mean dt)", String.valueOf(Math.round(1000.0 / mean)));
        out.addData("loop dt mean / p90 ms", Math.round(mean * 10) / 10.0 + " / " + Math.round(p90 * 10) / 10.0);
        out.addData("loop samples", n);
    }

    @Override
    public void stop() {
        if (camera != null) {
            camera.close();
        }
        follower.stop();
        follower.update();
        Swerve.setTranslationPriority(0);
    }
}
