package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.PathTracker;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class SwerveFollower implements Algorithm {
    public double maxVelocity = 70;
    public double cruiseVelocity = 60;
    public double maxAcceleration = 150;
    public double maxDeceleration = 80;
    public double maxLateralAcceleration = 150;
    public double podRadius = 8.37;
    public double leadSeconds = 0.25;
    public double skewSeconds = 0.2;
    public double crossTrackGain = 5;
    public double maxCorrection = 15;
    public double headingGain = 4;
    public double maxTurnRate = 5;
    public double handoffDistance = 2;
    public double handoffSpeed = 5;
    public double holdGain = 4;
    public double holdMaxVelocity = 20;
    public double holdDeadband = 0.3;
    public double holdHeadingDeadband = Math.toRadians(1);

    static final int SAMPLES = 100;

    PathTracker tracker;
    List<PathSegment> segments;
    double[] s, tangent, curvatures, headingRate, speedLimit;
    double total;
    double closestT;
    double distance;
    double commandedSpeed;
    double crossTrack;
    double headingError;
    boolean busy = true;
    Pose closestPose = new Pose(0, 0, 0);
    Vector2D closestTangent = Vector2D.zero();
    Vector2D closestNormal = Vector2D.zero();
    double curvature;

    public DrivePowers calculatePath(Drivetrain drivetrain, PathTracker pathTracker, MotionState state, double dt) {
        if (pathTracker != tracker) {
            start(pathTracker, state);
        }
        Pose pose = state.pose();
        Vector2D position = pose.toVector2D();
        PathSegment segment = pathTracker.current();
        closestT = segment.curve.closestParameter(position, closestT);
        while (closestT >= 0.999 && pathTracker.remainingPaths() > 1) {
            pathTracker.advance();
            segment = pathTracker.current();
            closestT = segment.curve.closestParameter(position, 0.0);
        }
        int index = pathTracker.currentIndex();
        distance = at(s, index, closestT);
        closestTangent = segment.curve.tangent(closestT);
        closestNormal = segment.curve.leftNormal(closestT);
        closestPose = segment.get(closestT);
        curvature = at(curvatures, index, closestT);

        double speed = state.velocity().toVector2D().magnitude();
        boolean lastSegment = pathTracker.remainingPaths() == 1;
        Vector2D toEnd = segment.curve.get(1.0).minus(position);
        if (lastSegment && speed < handoffSpeed && (closestT >= 0.999 || toEnd.magnitude() < handoffDistance)) {
            pathTracker.advance();
            busy = false;
            return DrivePowers.zero();
        }

        double lead = Math.min(total, distance + commandedSpeed * leadSeconds);
        commandedSpeed = Math.max(0, Math.min(lookup(speedLimit, lead), commandedSpeed + maxAcceleration * dt));
        lead = Math.min(total, distance + commandedSpeed * leadSeconds);

        double direction = lookupAngle(tangent, lead);
        Vector2D velocity = Vector2D.polar(commandedSpeed, direction);

        crossTrack = closestPose.toVector2D().minus(position).dot(closestNormal);
        double correction = Math.max(-maxCorrection, Math.min(maxCorrection, crossTrackGain * crossTrack));
        velocity = velocity.plus(closestNormal.times(correction));

        headingError = wrap(closestPose.heading() - pose.heading());
        double turnRate = lookup(headingRate, lead) * commandedSpeed + headingGain * headingError;
        turnRate = Math.max(-maxTurnRate, Math.min(maxTurnRate, turnRate));

        return powers(velocity, turnRate, pose.heading() + turnRate * skewSeconds);
    }

    public DrivePowers calculateHold(Drivetrain drivetrain, Pose target, MotionState state, boolean useScaling, double dt) {
        Pose pose = state.pose();
        closestPose = target;
        Vector2D error = target.toVector2D().minus(pose.toVector2D());
        double errorDistance = error.magnitude();
        Vector2D velocity = Vector2D.zero();
        if (errorDistance > holdDeadband) {
            velocity = error.times(Math.min(holdMaxVelocity, holdGain * errorDistance) / errorDistance);
        }
        headingError = wrap(target.heading() - pose.heading());
        double turnRate = 0;
        if (Math.abs(headingError) > holdHeadingDeadband) {
            turnRate = Math.max(-maxTurnRate, Math.min(maxTurnRate, headingGain * headingError));
        }
        if (velocity.magnitude() == 0 && turnRate == 0) {
            return DrivePowers.zero();
        }
        return powers(velocity, turnRate, pose.heading());
    }

    DrivePowers powers(Vector2D fieldVelocity, double turnRate, double heading) {
        double c = Math.cos(heading);
        double sn = Math.sin(heading);
        double forward = fieldVelocity.x() * c + fieldVelocity.y() * sn;
        double left = -fieldVelocity.x() * sn + fieldVelocity.y() * c;
        return new DrivePowers(forward / maxVelocity, left / maxVelocity, turnRate * podRadius / maxVelocity);
    }

    void start(PathTracker pathTracker, MotionState state) {
        tracker = pathTracker;
        segments = pathTracker.path().getSegments();
        int n = segments.size() * (SAMPLES + 1);
        s = new double[n];
        tangent = new double[n];
        curvatures = new double[n];
        headingRate = new double[n];
        speedLimit = new double[n];
        double[] heading = new double[n];
        double[] x = new double[n];
        double[] y = new double[n];
        for (int j = 0; j < segments.size(); j++) {
            PathSegment segment = segments.get(j);
            for (int k = 0; k <= SAMPLES; k++) {
                int i = j * (SAMPLES + 1) + k;
                double t = (double) k / SAMPLES;
                Vector2D p = segment.curve.get(t);
                x[i] = p.x();
                y[i] = p.y();
                tangent[i] = segment.curve.tangent(t).theta();
                heading[i] = segment.heading(t);
                s[i] = i == 0 ? 0 : s[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
            }
        }
        total = s[n - 1];
        for (int i = 0; i < n; i++) {
            int a = Math.max(0, i - 1);
            int b = Math.min(n - 1, i + 1);
            double ds = s[b] - s[a];
            curvatures[i] = ds > 1e-6 ? wrap(tangent[b] - tangent[a]) / ds : 0;
            headingRate[i] = ds > 1e-6 ? wrap(heading[b] - heading[a]) / ds : 0;
        }
        for (int i = 0; i < n; i++) {
            double limit = cruiseVelocity;
            if (Math.abs(curvatures[i]) > 1e-6) {
                limit = Math.min(limit, Math.sqrt(maxLateralAcceleration / Math.abs(curvatures[i])));
            }
            limit = Math.min(limit, cruiseVelocity / (1 + podRadius * Math.abs(headingRate[i])));
            speedLimit[i] = limit;
        }
        speedLimit[n - 1] = 0;
        for (int i = n - 2; i >= 0; i--) {
            double ds = s[i + 1] - s[i];
            speedLimit[i] = Math.min(speedLimit[i], Math.sqrt(speedLimit[i + 1] * speedLimit[i + 1] + 2 * maxDeceleration * ds));
        }
        closestT = 0;
        busy = true;
        Vector2D startTangent = segments.get(0).curve.tangent(0);
        commandedSpeed = Math.max(0, state.velocity().toVector2D().dot(startTangent));
    }

    double at(double[] values, int segment, double t) {
        double k = t * SAMPLES;
        int k0 = Math.min(SAMPLES - 1, (int) Math.floor(k));
        double f = k - k0;
        int i = segment * (SAMPLES + 1) + k0;
        return values[i] + (values[i + 1] - values[i]) * f;
    }

    double lookup(double[] values, double distance) {
        return interpolate(values, distance, false);
    }

    double lookupAngle(double[] values, double distance) {
        return interpolate(values, distance, true);
    }

    double interpolate(double[] values, double distance, boolean angle) {
        int lo = 0;
        int hi = s.length - 1;
        if (distance <= s[0]) return values[0];
        if (distance >= s[hi]) return values[hi];
        while (hi - lo > 1) {
            int mid = (lo + hi) / 2;
            if (s[mid] <= distance) lo = mid;
            else hi = mid;
        }
        double span = s[hi] - s[lo];
        double f = span > 1e-9 ? (distance - s[lo]) / span : 0;
        if (angle) {
            return values[lo] + wrap(values[hi] - values[lo]) * f;
        }
        return values[lo] + (values[hi] - values[lo]) * f;
    }

    static double wrap(double a) {
        a = (a + Math.PI) % (2 * Math.PI);
        if (a < 0) a += 2 * Math.PI;
        return a - Math.PI;
    }

    public double completion() {
        return total > 0 ? distance / total : 1.0;
    }

    public Pose closestPose() {
        return closestPose;
    }

    public Vector2D closestTangent() {
        return closestTangent;
    }

    public Vector2D closestNormal() {
        return closestNormal;
    }

    public double curvature() {
        return curvature;
    }

    public double remainingDistance() {
        return total - distance;
    }

    public boolean atParametricEnd() {
        return !busy;
    }

    public void reset() {
        tracker = null;
        closestT = 0;
        busy = true;
    }

    public boolean isBusy() {
        return busy;
    }

    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();
        map.put("distance", distance);
        map.put("total", total);
        map.put("commandedSpeed", commandedSpeed);
        map.put("crossTrack", crossTrack);
        map.put("headingError", headingError);
        return map;
    }
}
