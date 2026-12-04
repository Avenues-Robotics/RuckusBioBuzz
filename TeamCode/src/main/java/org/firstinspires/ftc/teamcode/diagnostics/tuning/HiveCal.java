package org.firstinspires.ftc.teamcode.diagnostics.tuning;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * DIAGNOSTIC ONLY. Hive-position calibration from sighted turret rays (Qual page, /tune/qual).
 *
 * <p>The operator jogs the turret (an aim trim on top of the aim at the current hive estimate)
 * until it points at a hive end, then records a ray: the turret pivot's field position and the
 * field bearing it fires along. The hive model is the shipped one (SystemConstants.HivePosition):
 * four numbers, p = {xred, xblue, UP_POS, DOWN_POS}; the target of RED UP is (xred, UP_POS) and so
 * on. Each ray says the target lies on its line, i.e. the signed perpendicular miss
 * {@code -sin(b)(Tx - Px) + cos(b)(Ty - Py)} is zero, which is linear in p.
 *
 * <p>The solve is least squares over every ray plus a weak pull (LAMBDA) toward the values the
 * rays were solved from, so a single ray moves the hive only sideways to the line of fire (the
 * smallest change that fixes it) and two or more rays from different spots triangulate it. Pure
 * Java, no hardware: rays persist in {@link #FILE} so a restarted OpMode keeps them.
 */
final class HiveCal {
    static final File FILE = new File(org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER,
            "mechtune_hive.csv");
    /** Weight of the pull toward the current values, per in^2, against in^2 of perpendicular miss. */
    static final double LAMBDA = 0.005;
    static final String[] NAMES = {"xred", "xblue", "UP_POS", "DOWN_POS"};

    static final class Ray {
        final int id;
        final boolean blue, up;
        final double px, py, bearingRad, trimDeg, dist;
        final long timeMs;

        Ray(int id, boolean blue, boolean up, double px, double py, double bearingRad, double trimDeg,
            double dist, long timeMs) {
            this.id = id;
            this.blue = blue;
            this.up = up;
            this.px = px;
            this.py = py;
            this.bearingRad = bearingRad;
            this.trimDeg = trimDeg;
            this.dist = dist;
            this.timeMs = timeMs;
        }

        String key() {
            return (blue ? "BLUE" : "RED") + "_" + (up ? "UP" : "DOWN");
        }

        /** Signed perpendicular miss (in) of this ray against the hive model p; + = target left of the ray. */
        double miss(double[] p) {
            double tx = p[blue ? 1 : 0], ty = p[up ? 2 : 3];
            return -Math.sin(bearingRad) * (tx - px) + Math.cos(bearingRad) * (ty - py);
        }
    }

    private final List<Ray> rays = new ArrayList<>();
    private int nextId = 1;
    private String fileError = "";

    HiveCal() {
        load();
    }

    synchronized Ray add(boolean blue, boolean up, double px, double py, double bearingRad, double trimDeg,
                         double dist) {
        Ray r = new Ray(nextId++, blue, up, px, py, bearingRad, trimDeg, dist, System.currentTimeMillis());
        rays.add(r);
        persist();
        return r;
    }

    synchronized boolean delete(int id) {
        for (Iterator<Ray> it = rays.iterator(); it.hasNext(); ) {
            if (it.next().id == id) {
                it.remove();
                persist();
                return true;
            }
        }
        return false;
    }

    synchronized int clear() {
        int n = rays.size();
        rays.clear();
        persist();
        return n;
    }

    synchronized int size() {
        return rays.size();
    }

    /** Least-squares hive model from every ray, pulled weakly toward p0. Returns p0 with no rays. */
    synchronized double[] solve(double[] p0) {
        return solve(rays, p0);
    }

    static double[] solve(List<Ray> rays, double[] p0) {
        double[][] m = new double[4][5];
        for (int i = 0; i < 4; i++) {
            m[i][i] += LAMBDA;
            m[i][4] += LAMBDA * p0[i];
        }
        for (Ray r : rays) {
            double s = Math.sin(r.bearingRad), c = Math.cos(r.bearingRad);
            double[] a = new double[4];
            a[r.blue ? 1 : 0] = -s;
            a[r.up ? 2 : 3] = c;
            double b = c * r.py - s * r.px;
            for (int i = 0; i < 4; i++) {
                for (int j = 0; j < 4; j++) {
                    m[i][j] += a[i] * a[j];
                }
                m[i][4] += a[i] * b;
            }
        }
        // Gaussian elimination with partial pivoting; LAMBDA > 0 keeps the matrix positive definite.
        for (int col = 0; col < 4; col++) {
            int piv = col;
            for (int r = col + 1; r < 4; r++) {
                if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) piv = r;
            }
            double[] t = m[col];
            m[col] = m[piv];
            m[piv] = t;
            for (int r = 0; r < 4; r++) {
                if (r == col) continue;
                double f = m[r][col] / m[col][col];
                for (int k = col; k < 5; k++) {
                    m[r][k] -= f * m[col][k];
                }
            }
        }
        double[] p = new double[4];
        for (int i = 0; i < 4; i++) {
            p[i] = m[i][4] / m[i][i];
        }
        return p;
    }

    /** {"rays":[...], "current":[4], "solved":[4], "fileError":..} with each ray's miss before and after. */
    synchronized String json(double[] current) {
        double[] solved = solve(rays, current);
        StringBuilder sb = new StringBuilder(256 + 200 * rays.size());
        sb.append("{\"file\":\"").append(TuningHub.esc(FILE.getPath()))
                .append("\",\"fileError\":\"").append(TuningHub.esc(fileError))
                .append("\",\"names\":[\"xred\",\"xblue\",\"UP_POS\",\"DOWN_POS\"]")
                .append(",\"current\":").append(arr(current))
                .append(",\"solved\":").append(arr(solved))
                .append(",\"rays\":[");
        for (int i = 0; i < rays.size(); i++) {
            Ray r = rays.get(i);
            if (i > 0) sb.append(',');
            sb.append("{\"id\":").append(r.id)
                    .append(",\"key\":\"").append(r.key())
                    .append("\",\"px\":").append(FlyRecorder.r(r.px, 2))
                    .append(",\"py\":").append(FlyRecorder.r(r.py, 2))
                    .append(",\"bearingDeg\":").append(FlyRecorder.r(Math.toDegrees(r.bearingRad), 2))
                    .append(",\"trimDeg\":").append(FlyRecorder.r(r.trimDeg, 2))
                    .append(",\"dist\":").append(FlyRecorder.r(r.dist, 1))
                    .append(",\"missNow\":").append(FlyRecorder.r(r.miss(current), 2))
                    .append(",\"missSolved\":").append(FlyRecorder.r(r.miss(solved), 2))
                    .append('}');
        }
        return sb.append("]}").toString();
    }

    private static String arr(double[] v) {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < v.length; i++) {
            if (i > 0) sb.append(',');
            sb.append(Double.isNaN(v[i]) ? "null" : FlyRecorder.r(v[i], 2));
        }
        return sb.append(']').toString();
    }

    // ------------------------------------------------------------------------- file

    private void persist() {
        try (Writer w = new FileWriter(FILE)) {
            w.write("id,alliance,hive,px,py,bearingDeg,trimDeg,dist,timeMs\n");
            for (Ray r : rays) {
                w.write(r.id + "," + (r.blue ? "BLUE" : "RED") + "," + (r.up ? "UP" : "DOWN") + ","
                        + r.px + "," + r.py + "," + Math.toDegrees(r.bearingRad) + "," + r.trimDeg + ","
                        + r.dist + "," + r.timeMs + "\n");
            }
            fileError = "";
        } catch (IOException | RuntimeException e) {
            fileError = "could not write " + FILE.getName() + ": " + e;
        }
    }

    private void load() {
        if (!FILE.exists()) return;
        try (BufferedReader in = new BufferedReader(new FileReader(FILE))) {
            String line = in.readLine();   // header
            while ((line = in.readLine()) != null) {
                String[] f = line.trim().split(",");
                if (f.length < 9) continue;
                try {
                    int id = Integer.parseInt(f[0]);
                    rays.add(new Ray(id, "BLUE".equals(f[1]), "UP".equals(f[2]), Double.parseDouble(f[3]),
                            Double.parseDouble(f[4]), Math.toRadians(Double.parseDouble(f[5])),
                            Double.parseDouble(f[6]), Double.parseDouble(f[7]), Long.parseLong(f[8])));
                    nextId = Math.max(nextId, id + 1);
                } catch (NumberFormatException e) {
                    // skip a damaged line, keep the rest
                }
            }
        } catch (IOException | RuntimeException e) {
            fileError = "could not read " + FILE.getName() + ": " + e;
        }
    }
}
