package org.firstinspires.ftc.teamcode.modules;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;

public class ZoneCheck {
    private final Alliance alliance;
    private final int offset;
    private final int[][] map;
    private int xQuadrant;
    private int yQuadrant;


    public ZoneCheck(Alliance alliance, int offset, int[][] map) {
        this.offset = offset;
        this.map = map;
        this.alliance = alliance;
    }

    public boolean inZone(Pose pose) {
        double x;
        double y;
        if (alliance == Alliance.BLUE) {
            x = SystemConstants.Zone.FIELD_SIZE - (pose.x() - offset * Math.sin(pose.heading()));
            y = SystemConstants.Zone.FIELD_SIZE - (pose.y() + offset * Math.cos(pose.heading()));
        } else {
            x = pose.x() - offset * Math.sin(pose.heading());
            y = pose.y() + offset * Math.cos(pose.heading());
        }
        double cw = SystemConstants.Zone.FIELD_SIZE / SystemConstants.Zone.xQuality;
        double ch = SystemConstants.Zone.FIELD_SIZE / SystemConstants.Zone.yQuality;
        xQuadrant = (int)Math.floor(x / cw);
        yQuadrant = (int)Math.floor(y / ch);
        if (cell(xQuadrant, yQuadrant)) {
            return true;
        }
        // The hive has two ends (HivePosition UP_POS / DOWN_POS) and the turret aims at the near one, so the zone
        // painted at the audience end also holds, flipped top-to-bottom, at the far end (operator 2026-12-03: "far
        // half has no zone"). getZone() keeps reporting the unflipped cell.
        return SystemConstants.Zone.MIRROR_FAR_HALF
                && cell(xQuadrant, (int)Math.floor((SystemConstants.Zone.FIELD_SIZE - y) / ch));
    }

    private boolean cell(int cx, int cy) {
        if (map == null || cy < 0 || cy >= map.length || map[cy] == null || cx < 0 || cx >= map[cy].length) {
            return false;
        }
        return map[cy][cx] == 1;
    }
    public int[] getZone(){
        return new int[]{xQuadrant, yQuadrant};
    }
}
