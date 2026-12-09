package org.firstinspires.ftc.teamcode.modules;

import java.util.Arrays;
import java.util.function.ToDoubleFunction;

public class HoodRegression {

    public static double[][] TABLE = {};
    public static double HOOD_MIN_DEG = 60;
    public static double HOOD_MAX_DEG = 90;
    public static double SPEED_MARGIN = 20;
    public static double DISTANCE_MARGIN_IN = 3;

    public static double targetSpeed(double distance) {
        return blend(distance, row -> pairsBySpeed(row)[2][0]);
    }

    public static double lowestSpeed(double distance) {
        return blend(distance, row -> pairsBySpeed(row)[0][0]);
    }

    public static double hood(double distance, double speed) {
        if (TABLE.length == 0) return HOOD_MIN_DEG;
        double hood = blend(distance, row -> hoodInRow(row, speed));
        return Math.max(HOOD_MIN_DEG, Math.min(HOOD_MAX_DEG, hood));
    }

    public static boolean canShoot(double distance, double speed) {
        if (TABLE.length == 0) return false;
        double[][] rows = rowsByDistance();
        double closest = rows[0][0];
        double farthest = rows[rows.length - 1][0];
        boolean distanceOk = distance >= closest - DISTANCE_MARGIN_IN && distance <= farthest + DISTANCE_MARGIN_IN;
        boolean speedOk = speed >= lowestSpeed(distance) - SPEED_MARGIN && speed <= targetSpeed(distance) + SPEED_MARGIN;
        return distanceOk && speedOk;
    }

    private static double blend(double distance, ToDoubleFunction<double[]> valueInRow) {
        double[][] rows = rowsByDistance();
        if (rows.length == 0) return 0;
        if (distance <= rows[0][0]) return valueInRow.applyAsDouble(rows[0]);
        for (int i = 1; i < rows.length; i++) {
            if (distance <= rows[i][0]) {
                double[] near = rows[i - 1];
                double[] far = rows[i];
                double t = (distance - near[0]) / (far[0] - near[0]);
                return lerp(valueInRow.applyAsDouble(near), valueInRow.applyAsDouble(far), t);
            }
        }
        return valueInRow.applyAsDouble(rows[rows.length - 1]);
    }

    private static double hoodInRow(double[] row, double speed) {
        double[][] pairs = pairsBySpeed(row);
        boolean belowMiddle = speed < pairs[1][0];
        double[] low = belowMiddle ? pairs[0] : pairs[1];
        double[] high = belowMiddle ? pairs[1] : pairs[2];
        if (high[0] == low[0]) return low[1];
        double t = (speed - low[0]) / (high[0] - low[0]);
        return lerp(low[1], high[1], t);
    }

    private static double[][] pairsBySpeed(double[] row) {
        double[][] pairs = {{row[1], row[2]}, {row[3], row[4]}, {row[5], row[6]}};
        Arrays.sort(pairs, (a, b) -> Double.compare(a[0], b[0]));
        return pairs;
    }

    private static double[][] rowsByDistance() {
        double[][] rows = TABLE.clone();
        Arrays.sort(rows, (a, b) -> Double.compare(a[0], b[0]));
        return rows;
    }

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }
}
