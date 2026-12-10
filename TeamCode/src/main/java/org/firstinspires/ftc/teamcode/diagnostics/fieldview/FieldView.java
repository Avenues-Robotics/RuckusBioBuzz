package org.firstinspires.ftc.teamcode.diagnostics.fieldview;

import com.pedropathing.math.Pose;


public final class FieldView {
    private static volatile String snapshot;
    private static volatile long publishedAtNs;
    private static long lastPublishNs;

    // Were SystemConstants.FieldView / Field, removed in 68faed17 (values as they stood at 39f0d947).
    public static double PUBLISH_INTERVAL_MS = 50;
    static final double FIELD_SIZE = 141.5;
    static final double ROBOT_LENGTH = 18;
    static final double ROBOT_WIDTH = 15;

    private FieldView() {}

    public static void publish(Pose robot) {
        long now = System.nanoTime();
        if (now - lastPublishNs < PUBLISH_INTERVAL_MS * 1e6) {
            return;
        }
        lastPublishNs = now;

        StringBuilder sb = new StringBuilder(256);
        sb.append("{\"x\":").append(robot.x())
            .append(",\"y\":").append(robot.y())
            .append(",\"h\":").append(robot.heading())
            .append(",\"field\":").append(FIELD_SIZE)
            .append(",\"robotL\":").append(ROBOT_LENGTH)
            .append(",\"robotW\":").append(ROBOT_WIDTH);
        snapshot = sb.toString();
        publishedAtNs = now;
    }

    static String state() {
        String s = snapshot;
        if (s == null) {
            return "{\"live\":false}";
        }
        long ageMs = (System.nanoTime() - publishedAtNs) / 1_000_000L;
        return s + ",\"live\":" + (ageMs < 1000) + ",\"ageMs\":" + ageMs + "}";
    }
}
