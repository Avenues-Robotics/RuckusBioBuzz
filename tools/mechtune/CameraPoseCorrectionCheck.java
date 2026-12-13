import org.firstinspires.ftc.teamcode.modules.CameraPoseCorrection;
import org.firstinspires.ftc.teamcode.modules.CameraPoseCorrection.Shift;

public class CameraPoseCorrectionCheck {
    private static final long MS = 1_000_000L;
    private static final double HIVE_X = 61;
    private static final double HIVE_Y = 85;
    private static final double TURRET_FORWARD_IN = -0.718;
    private static final double TURRET_LEFT_IN = 1.5;

    private static int failures = 0;

    public static void main(String[] args) {
        standingStillFindsTheOdometryError();
        turnedTurretAndRobotStillWork();
        drivingUsesThePoseFromWhenTheFrameWasTaken();
        bigJumpsAreRejected();
        framesOlderThanTheHistoryAreRejected();
        shiftingTheHistoryLeavesNothingToCorrect();
        headingIsBlendedAcrossTheWrap();

        if (failures == 0) {
            System.out.println("ALL PASS");
        } else {
            System.out.println(failures + " FAILED");
            System.exit(1);
        }
    }

    private static void standingStillFindsTheOdometryError() {
        CameraPoseCorrection correction = newCorrection();
        double trueX = 40;
        double trueY = 60;
        double heading = Math.toRadians(90);

        correction.record(0, trueX - 3, trueY + 2, heading, 0);
        correction.record(20 * MS, trueX - 3, trueY + 2, heading, 0);

        double[] seen = cameraSees(trueX, trueY, heading, 0);
        Shift shift = correction.correction(10 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectNumber("still: x error", shift.dx, 3);
        expectNumber("still: y error", shift.dy, -2);
    }

    private static void turnedTurretAndRobotStillWork() {
        CameraPoseCorrection correction = newCorrection();
        double trueX = 90;
        double trueY = 30;
        double heading = Math.toRadians(135);
        double turretDeg = -40;

        correction.record(0, trueX + 1.5, trueY + 4, heading, turretDeg);

        double[] seen = cameraSees(trueX, trueY, heading, turretDeg);
        Shift shift = correction.correction(0, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectNumber("turned: x error", shift.dx, -1.5);
        expectNumber("turned: y error", shift.dy, -4);
    }

    private static void drivingUsesThePoseFromWhenTheFrameWasTaken() {
        CameraPoseCorrection correction = newCorrection();
        double speed = 60;
        double heading = Math.toRadians(0);
        double odometryErrorX = 2;

        for (int i = 0; i <= 20; i++) {
            long nanos = i * 10 * MS;
            double trueX = 20 + speed * nanos / 1e9;
            correction.record(nanos, trueX + odometryErrorX, 50, heading, 10);
        }

        long frameNanos = 120 * MS;
        double trueXAtFrame = 20 + speed * frameNanos / 1e9;
        double[] seen = cameraSees(trueXAtFrame, 50, heading, 10);

        Shift matched = correction.correction(frameNanos, HIVE_X, HIVE_Y, seen[0], seen[1]);
        expectNumber("driving 60 in/s, frame 80 ms old: x error", matched.dx, -odometryErrorX);
        expectNumber("driving 60 in/s, frame 80 ms old: y error", matched.dy, 0);

        Shift naive = correction.correction(200 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);
        expectTrue("matching against the newest pose would be off by ~4.8 in", Math.abs(naive.dx + odometryErrorX) > 4);
    }

    private static void bigJumpsAreRejected() {
        CameraPoseCorrection correction = newCorrection();
        double heading = Math.toRadians(90);

        correction.record(0, 40 + 20, 60, heading, 0);

        double[] seen = cameraSees(40, 60, heading, 0);
        Shift shift = correction.correction(0, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectTrue("20 in jump is rejected", shift == null);
    }

    private static void framesOlderThanTheHistoryAreRejected() {
        CameraPoseCorrection correction = newCorrection();
        double heading = Math.toRadians(90);

        correction.record(500 * MS, 40, 60, heading, 0);
        correction.record(510 * MS, 40, 60, heading, 0);

        double[] seen = cameraSees(40, 60, heading, 0);
        Shift shift = correction.correction(400 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectTrue("frame from before the history is rejected", shift == null);
    }

    private static void shiftingTheHistoryLeavesNothingToCorrect() {
        CameraPoseCorrection correction = newCorrection();
        double heading = Math.toRadians(60);

        correction.record(0, 33, 72, heading, 5);
        correction.record(10 * MS, 33, 72, heading, 5);

        double[] seen = cameraSees(30, 70, heading, 5);
        Shift first = correction.correction(5 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);
        correction.shiftHistory(first.dx, first.dy);
        Shift second = correction.correction(5 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectNumber("after the shift: nothing left in x", second.dx, 0);
        expectNumber("after the shift: nothing left in y", second.dy, 0);
    }

    private static void headingIsBlendedAcrossTheWrap() {
        CameraPoseCorrection correction = newCorrection();
        double headingBefore = Math.toRadians(179);
        double headingAfter = Math.toRadians(-179);

        correction.record(0, 100, 70, headingBefore, 0);
        correction.record(20 * MS, 100, 70, headingAfter, 0);

        double[] seen = cameraSees(100, 70, Math.toRadians(180), 0);
        Shift shift = correction.correction(10 * MS, HIVE_X, HIVE_Y, seen[0], seen[1]);

        expectNumber("heading 179 -> -179, halfway is 180: x", shift.dx, 0);
        expectNumber("heading 179 -> -179, halfway is 180: y", shift.dy, 0);
    }

    private static CameraPoseCorrection newCorrection() {
        CameraPoseCorrection correction = new CameraPoseCorrection();
        correction.turretForwardIn = TURRET_FORWARD_IN;
        correction.turretLeftIn = TURRET_LEFT_IN;
        correction.maxJumpIn = 12;
        correction.historySeconds = 1.0;
        return correction;
    }

    private static double[] cameraSees(double robotX, double robotY, double heading, double turretDeg) {
        double turretX = robotX + TURRET_FORWARD_IN * Math.cos(heading) - TURRET_LEFT_IN * Math.sin(heading);
        double turretY = robotY + TURRET_FORWARD_IN * Math.sin(heading) + TURRET_LEFT_IN * Math.cos(heading);

        double toHiveX = HIVE_X - turretX;
        double toHiveY = HIVE_Y - turretY;
        double turretHeading = heading + Math.toRadians(turretDeg);

        double forward = toHiveX * Math.cos(turretHeading) + toHiveY * Math.sin(turretHeading);
        double left = -toHiveX * Math.sin(turretHeading) + toHiveY * Math.cos(turretHeading);
        double right = -left;
        return new double[]{forward, right};
    }

    private static void expectNumber(String what, double got, double want) {
        report(what, Math.abs(got - want) < 1e-6, String.format("%.4f", got));
    }

    private static void expectTrue(String what, boolean ok) {
        report(what, ok, String.valueOf(ok));
    }

    private static void report(String what, boolean ok, String got) {
        if (!ok) {
            failures++;
        }
        String result = ok ? "ok  " : "FAIL";
        System.out.println(result + " " + what + " (got " + got + ")");
    }
}
