import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedroPathing.SwerveFollower;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

public class ForesightSim {

    static class Setup {
        String name = "baseline";
        double headingKP = 7.7173;
        double headingBrakeLinear = 0.050501;
        double headingBrakeQuadratic = 0.019853;
        double forwardBrakeLinear = 0.003102;
        double forwardBrakeQuadratic = 0.002368;
        double strafeBrakeLinear = 0.0;
        double strafeBrakeQuadratic = 1.0 / (2 * 95.10);
        double translationalKP = 0.26;
        double maxVelocity = 70.0;
        double podDelayS = 0.045;
        double podMaxDegS = 530;
        double podTauS = 0.03;
        double demandSlewDegS = 300;
        double velNoise = 1.0;
        double omegaNoise = 0.05;
        double loopS = 0.015;
        double maxPathSpeed = 0;
        boolean swerveFollower = false;

        Setup copy(String n) {
            Setup s = new Setup();
            s.name = n;
            s.headingKP = headingKP;
            s.headingBrakeLinear = headingBrakeLinear;
            s.headingBrakeQuadratic = headingBrakeQuadratic;
            s.forwardBrakeLinear = forwardBrakeLinear;
            s.forwardBrakeQuadratic = forwardBrakeQuadratic;
            s.strafeBrakeLinear = strafeBrakeLinear;
            s.strafeBrakeQuadratic = strafeBrakeQuadratic;
            s.translationalKP = translationalKP;
            s.maxVelocity = maxVelocity;
            s.podDelayS = podDelayS;
            s.podMaxDegS = podMaxDegS;
            s.podTauS = podTauS;
            s.demandSlewDegS = demandSlewDegS;
            s.velNoise = velNoise;
            s.omegaNoise = omegaNoise;
            s.loopS = loopS;
            s.maxPathSpeed = maxPathSpeed;
            s.swerveFollower = swerveFollower;
            return s;
        }
    }

    static final double HALF_LENGTH = 146.420 / 25.4;
    static final double HALF_WIDTH = 154.240 / 25.4;
    static final double[][] POD_OFFSETS = {
            {HALF_LENGTH, HALF_WIDTH}, {HALF_LENGTH, -HALF_WIDTH}, {-HALF_LENGTH, HALF_WIDTH}, {-HALF_LENGTH, -HALF_WIDTH}};
    static final double POD_RADIUS = Math.hypot(HALF_LENGTH, HALF_WIDTH);
    static final double VEL_TAU = 0.18;

    static class Robot {
        double x, y, h, vf, vl, w;
        double t;
    }

    static class SimLocalizer implements Localizer {
        final Robot robot;
        final Setup setup;
        final Random random;
        MotionState state = MotionState.zero();

        SimLocalizer(Robot robot, Setup setup, long seed) {
            this.robot = robot;
            this.setup = setup;
            this.random = new Random(seed);
        }

        public void setPose(Pose pose) {
            robot.x = pose.x();
            robot.y = pose.y();
            robot.h = pose.heading();
            update();
        }

        public MotionState state() {
            return state;
        }

        public void reset() {
        }

        public void update() {
            double c = Math.cos(robot.h);
            double s = Math.sin(robot.h);
            double vx = robot.vf * c - robot.vl * s + random.nextGaussian() * setup.velNoise;
            double vy = robot.vf * s + robot.vl * c + random.nextGaussian() * setup.velNoise;
            double w = robot.w + random.nextGaussian() * setup.omegaNoise;
            state = MotionState.ofVelocity(new Pose(robot.x, robot.y, robot.h), new Velocity(vx, vy, w));
        }

        public Map<String, Object> debug() {
            return new HashMap<>();
        }
    }

    static class SimSwerve implements Drivetrain {
        final Robot robot;
        final Setup setup;
        final double[] podAngle = new double[4];
        final double[] demand = new double[4];
        final double[] lastDemand = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        final List<double[]> demandHistory = new ArrayList<>();
        final double[] podMagnitude = new double[4];
        double lastTurn, lastFwd, lastLeft;
        double demandTravelDeg;
        double podTravelDeg;
        int flips;

        SimSwerve(Robot robot, Setup setup) {
            this.robot = robot;
            this.setup = setup;
        }

        Vector2D[] podVectors(DrivePowers p) {
            Vector2D[] v = new Vector2D[4];
            for (int i = 0; i < 4; i++) {
                double ox = POD_OFFSETS[i][0];
                double oy = POD_OFFSETS[i][1];
                double fx = p.forward() - p.turn() * oy / POD_RADIUS;
                double fy = p.strafe() + p.turn() * ox / POD_RADIUS;
                v[i] = Vector2D.cartesian(fx, fy);
            }
            return v;
        }

        public void drive(DrivePowers powers, boolean manual) {
            lastFwd = powers.forward();
            lastLeft = powers.strafe();
            lastTurn = powers.turn();
            Vector2D[] v = podVectors(powers);
            double max = 1;
            for (Vector2D p : v) max = Math.max(max, p.magnitude());
            double[] d = new double[4];
            for (int i = 0; i < 4; i++) {
                podMagnitude[i] = v[i].magnitude() / max;
                if (podMagnitude[i] < 0.02) {
                    d[i] = Double.isNaN(lastDemand[i]) ? podAngle[i] : lastDemand[i];
                    continue;
                }
                double theta = Math.atan2(v[i].y(), v[i].x());
                if (!Double.isNaN(lastDemand[i])) {
                    double delta = wrap(theta - lastDemand[i]);
                    double step = Math.toRadians(setup.demandSlewDegS) * setup.loopS;
                    if (Math.abs(delta) <= Math.PI / 2 && setup.demandSlewDegS > 0 && Math.abs(delta) > step) {
                        theta = lastDemand[i] + Math.signum(delta) * step;
                    }
                    double travel = Math.abs(wrap(theta - lastDemand[i]));
                    demandTravelDeg += Math.toDegrees(Math.min(travel, Math.PI - travel));
                }
                lastDemand[i] = theta;
                d[i] = theta;
            }
            demandHistory.add(new double[]{robot.t, d[0], d[1], d[2], d[3]});
        }

        double[] delayedDemand() {
            double target = robot.t - setup.podDelayS;
            double[] best = null;
            for (int k = demandHistory.size() - 1; k >= 0; k--) {
                if (demandHistory.get(k)[0] <= target) {
                    best = demandHistory.get(k);
                    break;
                }
            }
            return best;
        }

        void step(double dt) {
            double[] dd = delayedDemand();
            double sumX = 0, sumY = 0, sumW = 0;
            for (int i = 0; i < 4; i++) {
                if (dd != null) {
                    double target = dd[i + 1];
                    double err = wrap(target - podAngle[i]);
                    if (Math.abs(err) > Math.PI / 2) {
                        err = wrap(err + Math.PI);
                    }
                    double rate = err / setup.podTauS;
                    double maxRate = Math.toRadians(setup.podMaxDegS);
                    rate = Math.max(-maxRate, Math.min(maxRate, rate));
                    podAngle[i] = wrap(podAngle[i] + rate * dt);
                    podTravelDeg += Math.toDegrees(Math.abs(rate * dt));
                }
                double demandNow = lastDemand[i];
                double sign = 1;
                double cosErr = 1;
                if (!Double.isNaN(demandNow)) {
                    double e = wrap(demandNow - podAngle[i]);
                    sign = Math.abs(e) > Math.PI / 2 ? -1 : 1;
                    cosErr = Math.abs(Math.cos(e));
                }
                double speed = sign * podMagnitude[i] * cosErr * setup.maxVelocity;
                double wx = speed * Math.cos(podAngle[i]);
                double wy = speed * Math.sin(podAngle[i]);
                sumX += wx;
                sumY += wy;
                sumW += (POD_OFFSETS[i][0] * wy - POD_OFFSETS[i][1] * wx) / (POD_RADIUS * POD_RADIUS);
            }
            double tf = sumX / 4, tl = sumY / 4, tw = sumW / 4;
            double a = dt / VEL_TAU;
            robot.vf += (tf - robot.vf) * a;
            robot.vl += (tl - robot.vl) * a;
            robot.w += (tw - robot.w) * a;
            double c = Math.cos(robot.h), s = Math.sin(robot.h);
            robot.x += (robot.vf * c - robot.vl * s) * dt;
            robot.y += (robot.vf * s + robot.vl * c) * dt;
            robot.h = wrap(robot.h + robot.w * dt);
            robot.t += dt;
        }

        public double maxScaling(DrivePowers current, DrivePowers delta) {
            double lambda = 1.0;
            Vector2D[] a = podVectors(current);
            Vector2D[] b = podVectors(delta);
            for (int i = 0; i < 4; i++) {
                double qa = b[i].magnitudeSquared();
                double qb = 2 * a[i].dot(b[i]);
                double qc = a[i].magnitudeSquared() - 1;
                if (qa < 1e-12) continue;
                double disc = qb * qb - 4 * qa * qc;
                if (disc < 0) continue;
                double r1 = (-qb + Math.sqrt(disc)) / (2 * qa);
                double r2 = (-qb - Math.sqrt(disc)) / (2 * qa);
                if (r1 >= 0 && r1 < lambda) lambda = r1;
                if (r2 >= 0 && r2 < lambda) lambda = r2;
            }
            return Math.max(0, Math.min(1, lambda));
        }

        public void stop() {
            drive(DrivePowers.zero(), false);
        }

        public void stop(boolean brake) {
            stop();
        }

        public Map<String, Object> debug() {
            return new HashMap<>();
        }

        public double interpolateVelocity(double xRadius, double yRadius, double theta) {
            return xRadius;
        }
    }

    static double wrap(double a) {
        a = (a + Math.PI) % (2 * Math.PI);
        if (a < 0) a += 2 * Math.PI;
        return a - Math.PI;
    }

    static Interpolator headingLinear(double startDeg, double endDeg) {
        double start = Math.toRadians(startDeg);
        double delta = wrap(Math.toRadians(endDeg) - start);
        return (curve, t) -> wrap(start + delta * Math.max(0, Math.min(1, t)));
    }

    static Path path(String name) {
        switch (name) {
            case "line":
                return Paths.line(new Pose(0, 0), new Pose(70, 0)).heading(headingLinear(0, 0));
            case "line+turn":
                return Paths.line(new Pose(0, 0), new Pose(70, 0)).heading(headingLinear(0, 90));
            case "curve":
                return Paths.curve(new Pose(0, 0), new Pose(45, 0), new Pose(45, 45)).heading(headingLinear(0, 0));
            case "curve+turn":
                return Paths.curve(new Pose(0, 0), new Pose(45, 0), new Pose(45, 45)).heading(headingLinear(0, 90));
            case "auto2":
                return Paths.curve(new Pose(131.278, 128.201), new Pose(119.200, 99.619), new Pose(122.511, 44.825),
                        new Pose(92.776, 30.071), new Pose(95.020, 15.643)).heading(headingLinear(90, 262));
            default:
                throw new IllegalArgumentException(name);
        }
    }

    static Foresight foresight(Setup s) {
        ForesightConfig config = new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.proportional(s.headingKP));
            c.forwardTranslational.set(Controller.pid(s.translationalKP, 0, 0));
            c.strafeTranslational.set(Controller.pid(s.translationalKP, 0, 0));
            c.coast.set(Controller.proportionalFeedforward(1.0 / s.maxVelocity));
            c.brake.set(Controller.proportionalFeedforward(1.0 / s.maxVelocity));
            c.maxAchievableForwardVelocity.set(s.maxVelocity);
            c.maxAchievableStrafeVelocity.set(s.maxVelocity);
            c.naturalForwardDeceleration.set(73.86);
            c.naturalStrafeDeceleration.set(95.10);
            c.linearBrakeCoefficients.set(Matrix.diag(s.forwardBrakeLinear, s.strafeBrakeLinear));
            c.quadraticBrakeCoefficients.set(Matrix.diag(s.forwardBrakeQuadratic, s.strafeBrakeQuadratic));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(s.headingBrakeLinear, s.headingBrakeQuadratic));
            if (s.maxPathSpeed > 0) c.maxPathSpeed.set(s.maxPathSpeed);
        });
        return new Foresight(config);
    }

    static SwerveFollower swerveFollower(Setup s) {
        SwerveFollower f = new SwerveFollower();
        f.maxVelocity = s.maxVelocity;
        f.podRadius = POD_RADIUS;
        f.leadSeconds = Double.parseDouble(System.getProperty("sf.lead", String.valueOf(f.leadSeconds)));
        f.crossTrackGain = Double.parseDouble(System.getProperty("sf.kn", String.valueOf(f.crossTrackGain)));
        f.maxDeceleration = Double.parseDouble(System.getProperty("sf.decel", String.valueOf(f.maxDeceleration)));
        f.maxAcceleration = Double.parseDouble(System.getProperty("sf.accel", String.valueOf(f.maxAcceleration)));
        f.cruiseVelocity = Double.parseDouble(System.getProperty("sf.cruise", String.valueOf(f.cruiseVelocity)));
        f.maxLateralAcceleration = Double.parseDouble(System.getProperty("sf.alat", String.valueOf(f.maxLateralAcceleration)));
        f.skewSeconds = Double.parseDouble(System.getProperty("sf.skew", String.valueOf(f.skewSeconds)));
        f.headingGain = Double.parseDouble(System.getProperty("sf.kh", String.valueOf(f.headingGain)));
        return f;
    }

    static class Result {
        double cmdDirJitter, bigJumps, turnRms, turnSat, demandDegPerS, podDegPerS, jerkRms, crossMax, timeS, endErr;
        boolean finished;
    }

    static Result run(Setup s, String pathName, long seed) {
        Robot robot = new Robot();
        SimLocalizer localizer = new SimLocalizer(robot, s, seed);
        SimSwerve swerve = new SimSwerve(robot, s);
        Path p = path(pathName);
        Pose start = new Pose(p.curve.get(0).x(), p.curve.get(0).y(), p.heading(0));
        robot.x = start.x();
        robot.y = start.y();
        robot.h = start.heading();
        Vector2D t0 = p.curve.tangent(0);
        for (int i = 0; i < 4; i++) swerve.podAngle[i] = wrap(t0.theta() - robot.h);
        Follower follower = new Follower(localizer, swerve, s.swerveFollower ? swerveFollower(s) : foresight(s));
        follower.setPose(start);
        follower.follow(p);
        double physDt = 0.001;
        int stepsPerLoop = (int) Math.round(s.loopS / physDt);
        double prevDir = Double.NaN;
        double dirSq = 0;
        int dirN = 0;
        int bigJumps = 0;
        double turnSq = 0;
        int turnSat = 0;
        int loops = 0;
        double prevAx = 0, prevAy = 0, prevVx = 0, prevVy = 0;
        double jerkSq = 0;
        int jerkN = 0;
        double crossMax = 0;
        double lastT = 0;
        double timeout = 8;
        Result r = new Result();
        while (robot.t < timeout) {
            follower.update(s.loopS);
            loops++;
            double mag = Math.hypot(swerve.lastFwd, swerve.lastLeft);
            if (mag > 0.15) {
                double dir = Math.atan2(swerve.lastLeft, swerve.lastFwd) + robot.h;
                if (!Double.isNaN(prevDir)) {
                    double dd = Math.abs(Math.toDegrees(wrap(dir - prevDir)));
                    dd = Math.min(dd, 180 - dd);
                    dirSq += dd * dd;
                    if (dd > 20) bigJumps++;
                    dirN++;
                }
                prevDir = dir;
            } else {
                prevDir = Double.NaN;
            }
            turnSq += swerve.lastTurn * swerve.lastTurn;
            if (Math.abs(swerve.lastTurn) > 0.5) turnSat++;
            for (int k = 0; k < stepsPerLoop; k++) swerve.step(physDt);
            double c = Math.cos(robot.h), sn = Math.sin(robot.h);
            double vx = robot.vf * c - robot.vl * sn, vy = robot.vf * sn + robot.vl * c;
            double ax = (vx - prevVx) / s.loopS, ay = (vy - prevVy) / s.loopS;
            double speed = Math.hypot(vx, vy);
            if (loops > 2 && speed > 5) {
                double jx = (ax - prevAx) / s.loopS, jy = (ay - prevAy) / s.loopS;
                double side = (-jx * vy + jy * vx) / speed;
                jerkSq += side * side;
                jerkN++;
            }
            prevAx = ax;
            prevAy = ay;
            prevVx = vx;
            prevVy = vy;
            double tc = p.curve.closestParameter(Vector2D.cartesian(robot.x, robot.y), lastT);
            lastT = tc;
            crossMax = Math.max(crossMax, p.curve.get(tc).minus(Vector2D.cartesian(robot.x, robot.y)).magnitude());
            if (!follower.following()) {
                r.finished = true;
                break;
            }
        }
        r.timeS = robot.t;
        double holdEnd = robot.t + 1.0;
        while (r.finished && robot.t < holdEnd) {
            follower.update(s.loopS);
            for (int k = 0; k < stepsPerLoop; k++) swerve.step(physDt);
        }
        r.cmdDirJitter = dirN > 0 ? Math.sqrt(dirSq / dirN) : 0;
        r.turnRms = Math.sqrt(turnSq / loops);
        r.turnSat = (double) turnSat / loops;
        r.bigJumps = bigJumps / robot.t;
        r.demandDegPerS = swerve.demandTravelDeg / 4 / robot.t;
        r.podDegPerS = swerve.podTravelDeg / 4 / robot.t;
        r.jerkRms = jerkN > 0 ? Math.sqrt(jerkSq / jerkN) : 0;
        r.crossMax = crossMax;
        Vector2D end = p.curve.get(1);
        r.endErr = Math.hypot(robot.x - end.x(), robot.y - end.y());
        return r;
    }

    static final int SEEDS = 10;

    static void report(Setup s, String pathName) {
        double[][] m = new double[10][SEEDS];
        int finished = 0;
        for (int k = 0; k < SEEDS; k++) {
            Result r = run(s, pathName, 1000 + k);
            m[0][k] = r.cmdDirJitter;
            m[1][k] = r.turnRms;
            m[2][k] = r.turnSat * 100;
            m[3][k] = r.demandDegPerS;
            m[4][k] = r.podDegPerS;
            m[5][k] = r.jerkRms;
            m[6][k] = r.crossMax;
            m[7][k] = r.timeS;
            m[8][k] = r.bigJumps;
            m[9][k] = r.endErr;
            if (r.finished) finished++;
        }
        StringBuilder sb = new StringBuilder();
        sb.append(String.format(Locale.US, "%-22s %-11s", s.name, pathName));
        for (double[] col : m) {
            double mean = 0;
            for (double v : col) mean += v;
            mean /= SEEDS;
            double sd = 0;
            for (double v : col) sd += (v - mean) * (v - mean);
            sd = Math.sqrt(sd / (SEEDS - 1));
            sb.append(String.format(Locale.US, " %8.1f±%-5.1f", mean, sd));
        }
        sb.append(String.format(Locale.US, " %2d/%d", finished, SEEDS));
        System.out.println(sb);
    }

    public static void main(String[] args) {
        Setup base = new Setup();
        List<Setup> setups = new ArrayList<>();
        if (args.length > 0 && args[0].equals("compare")) {
            args = java.util.Arrays.copyOfRange(args, 1, args.length);
            Setup swerveBase = base.copy("swerve");
            swerveBase.swerveFollower = true;
            Setup swerveNoisy = swerveBase.copy("swerve noise x3");
            swerveNoisy.velNoise = 3;
            swerveNoisy.omegaNoise = 0.15;
            Setup foresightNoisy = base.copy("noise x3");
            foresightNoisy.velNoise = 3;
            foresightNoisy.omegaNoise = 0.15;
            Setup swerveIdeal = swerveBase.copy("swerve ideal pods");
            swerveIdeal.podDelayS = 0;
            swerveIdeal.podTauS = 0.001;
            swerveIdeal.podMaxDegS = 1e6;
            swerveIdeal.demandSlewDegS = 0;
            Setup foresightSlow = base.copy("maxPathSpeed 0.5");
            foresightSlow.maxPathSpeed = 0.5;
            List<Setup> compare = java.util.Arrays.asList(base, foresightNoisy, foresightSlow, swerveBase, swerveNoisy, swerveIdeal);
            table(compare, args);
            return;
        }
        setups.add(base);
        Setup quiet = base.copy("no odometry noise");
        quiet.velNoise = 0;
        quiet.omegaNoise = 0;
        setups.add(quiet);
        Setup noisy = base.copy("noise x3");
        noisy.velNoise = 3;
        noisy.omegaNoise = 0.15;
        setups.add(noisy);
        Setup noProjection = base.copy("no brake projection");
        noProjection.forwardBrakeLinear = 0;
        noProjection.forwardBrakeQuadratic = 0;
        noProjection.strafeBrakeLinear = 0;
        noProjection.strafeBrakeQuadratic = 0;
        noProjection.headingBrakeLinear = 0;
        noProjection.headingBrakeQuadratic = 0;
        setups.add(noProjection);
        Setup lowHeading = base.copy("headingKP 2.5");
        lowHeading.headingKP = 2.5;
        setups.add(lowHeading);
        Setup idealPods = base.copy("ideal pods");
        idealPods.podDelayS = 0;
        idealPods.podTauS = 0.001;
        idealPods.podMaxDegS = 1e6;
        idealPods.demandSlewDegS = 0;
        setups.add(idealPods);
        Setup slow = base.copy("maxPathSpeed 0.5");
        slow.maxPathSpeed = 0.5;
        setups.add(slow);
        table(setups, args);
    }

    static void table(List<Setup> setups, String[] args) {
        String[] paths = args.length > 0 ? args : new String[]{"line", "line+turn", "curve", "curve+turn", "auto2"};
        System.out.println(String.format(Locale.US, "%-22s %-11s %14s %14s %14s %14s %14s %14s %14s %14s %14s %14s %s",
                "setup", "path", "dirJit deg/lp", "turn rms", "turn>0.5 %", "demand deg/s", "pod deg/s",
                "side jerk", "cross max in", "time s", "jumps>20/s", "end err in", "done"));
        for (String pathName : paths) {
            for (Setup s : setups) report(s, pathName);
            System.out.println();
        }
    }
}
