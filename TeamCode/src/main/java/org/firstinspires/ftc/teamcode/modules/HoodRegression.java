package org.firstinspires.ftc.teamcode.modules;

import java.util.Arrays;

public class HoodRegression {

    public static double[][] TABLE = {};
    public static double HOOD_MIN_DEG = 60;
    public static double HOOD_MAX_DEG = 90;
    public static double SPEED_MARGIN = 20;
    public static double DISTANCE_MARGIN_IN = 3;

    public static double targetSpeed(double distance) {
        return between(distance, 2);
    }

    public static double lowestSpeed(double distance) {
        return between(distance, 0);
    }

    public static double hood(double distance, double speed) {
        double[][] rows = sorted();
        if (rows.length == 0) return HOOD_MIN_DEG;
        int i = lowerRow(rows, distance);
        double[] a = rows[i];
        double[] b = rows[Math.min(i + 1, rows.length - 1)];
        double t = b[0] == a[0] ? 0 : clamp((distance - a[0]) / (b[0] - a[0]), 0, 1);
        double h = rowHood(a, speed) + t * (rowHood(b, speed) - rowHood(a, speed));
        return clamp(h, HOOD_MIN_DEG, HOOD_MAX_DEG);
    }

    public static boolean canShoot(double distance, double speed) {
        double[][] rows = sorted();
        if (rows.length == 0) return false;
        if (distance < rows[0][0] - DISTANCE_MARGIN_IN) return false;
        if (distance > rows[rows.length - 1][0] + DISTANCE_MARGIN_IN) return false;
        return speed >= lowestSpeed(distance) - SPEED_MARGIN && speed <= targetSpeed(distance) + SPEED_MARGIN;
    }

    private static double between(double distance, int pair) {
        double[][] rows = sorted();
        if (rows.length == 0) return 0;
        int i = lowerRow(rows, distance);
        double[] a = rows[i];
        double[] b = rows[Math.min(i + 1, rows.length - 1)];
        double t = b[0] == a[0] ? 0 : clamp((distance - a[0]) / (b[0] - a[0]), 0, 1);
        double sa = pairs(a)[pair][0];
        double sb = pairs(b)[pair][0];
        return sa + t * (sb - sa);
    }

    private static double rowHood(double[] row, double speed) {
        double[][] p = pairs(row);
        int seg = speed < p[1][0] ? 0 : 1;
        double s0 = p[seg][0], h0 = p[seg][1], s1 = p[seg + 1][0], h1 = p[seg + 1][1];
        if (s1 == s0) return h0;
        return h0 + (speed - s0) * (h1 - h0) / (s1 - s0);
    }

    private static double[][] pairs(double[] row) {
        double[][] p = {{row[1], row[2]}, {row[3], row[4]}, {row[5], row[6]}};
        Arrays.sort(p, (x, y) -> Double.compare(x[0], y[0]));
        return p;
    }

    private static double[][] sorted() {
        double[][] rows = TABLE.clone();
        Arrays.sort(rows, (x, y) -> Double.compare(x[0], y[0]));
        return rows;
    }

    private static int lowerRow(double[][] rows, double distance) {
        int i = 0;
        while (i < rows.length - 2 && distance > rows[i + 1][0]) i++;
        return i;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
