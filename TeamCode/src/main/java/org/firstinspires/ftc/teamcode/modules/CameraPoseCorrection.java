package org.firstinspires.ftc.teamcode.modules;

import java.util.ArrayDeque;
import java.util.Iterator;

public class CameraPoseCorrection {
    public static class Shift {
        public final double dx;
        public final double dy;

        public Shift(double dx, double dy) {
            this.dx = dx;
            this.dy = dy;
        }

        public double length() {
            return Math.hypot(dx, dy);
        }
    }

    private static class Sample {
        final long nanos;
        final double x;
        final double y;
        final double headingRad;
        final double turretDeg;

        Sample(long nanos, double x, double y, double headingRad, double turretDeg) {
            this.nanos = nanos;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
            this.turretDeg = turretDeg;
        }
    }

    public double historySeconds = 1.0;
    public double maxJumpIn = 12;
    public double turretForwardIn = 0;
    public double turretLeftIn = 0;

    private final ArrayDeque<Sample> history = new ArrayDeque<>();

    public void record(long nanos, double x, double y, double headingRad, double turretDeg) {
        history.addLast(new Sample(nanos, x, y, headingRad, turretDeg));
        dropOldSamples(nanos);
    }

    public Shift correction(long frameNanos, double hiveX, double hiveY, double hiveForwardIn, double hiveRightIn) {
        Sample then = sampleAt(frameNanos);
        if (then == null) {
            return null;
        }

        double turretHeading = then.headingRad + Math.toRadians(then.turretDeg);
        double hiveLeftIn = -hiveRightIn;
        double turretX = hiveX - rotateX(hiveForwardIn, hiveLeftIn, turretHeading);
        double turretY = hiveY - rotateY(hiveForwardIn, hiveLeftIn, turretHeading);

        double robotX = turretX - rotateX(turretForwardIn, turretLeftIn, then.headingRad);
        double robotY = turretY - rotateY(turretForwardIn, turretLeftIn, then.headingRad);

        Shift shift = new Shift(robotX - then.x, robotY - then.y);
        if (shift.length() > maxJumpIn) {
            return null;
        }
        return shift;
    }

    public void shiftHistory(double dx, double dy) {
        ArrayDeque<Sample> shifted = new ArrayDeque<>();
        for (Sample s : history) {
            shifted.addLast(new Sample(s.nanos, s.x + dx, s.y + dy, s.headingRad, s.turretDeg));
        }
        history.clear();
        history.addAll(shifted);
    }

    public void clear() {
        history.clear();
    }

    private void dropOldSamples(long nowNanos) {
        long oldestKept = nowNanos - (long) (historySeconds * 1e9);
        Iterator<Sample> it = history.iterator();
        while (it.hasNext() && history.size() > 2) {
            if (it.next().nanos >= oldestKept) {
                break;
            }
            it.remove();
        }
    }

    private Sample sampleAt(long nanos) {
        if (history.isEmpty()) {
            return null;
        }

        Sample newest = history.peekLast();
        if (nanos >= newest.nanos) {
            return newest;
        }

        Sample before = null;
        for (Sample after : history) {
            if (after.nanos == nanos) {
                return after;
            }
            if (after.nanos > nanos) {
                if (before == null) {
                    return null;
                }
                return between(before, after, nanos);
            }
            before = after;
        }
        return null;
    }

    private static Sample between(Sample a, Sample b, long nanos) {
        double t = (double) (nanos - a.nanos) / (b.nanos - a.nanos);
        double headingChange = Math.atan2(Math.sin(b.headingRad - a.headingRad), Math.cos(b.headingRad - a.headingRad));

        return new Sample(
                nanos,
                a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.headingRad + headingChange * t,
                a.turretDeg + (b.turretDeg - a.turretDeg) * t
        );
    }

    private static double rotateX(double forward, double left, double heading) {
        return forward * Math.cos(heading) - left * Math.sin(heading);
    }

    private static double rotateY(double forward, double left, double heading) {
        return forward * Math.sin(heading) + left * Math.cos(heading);
    }
}
