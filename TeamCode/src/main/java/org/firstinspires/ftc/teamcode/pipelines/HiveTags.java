package org.firstinspires.ftc.teamcode.pipelines;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.ClassFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class HiveTags {

    public static class Hive {
        public String name;
        public int percentOfTags;
        public double correctionDeg;
        public double distanceIn;
        public double forwardIn;
        public double rightIn;
        public double heightAboveCameraIn;
        public boolean active;
        public double tiltDeg;
        public long frameNanos;

        public double ageMs() {
            return (System.nanoTime() - frameNanos) / 1e6;
        }
    }

    private static final double SDK_ROW_Y = 7.1874;
    private static final double SDK_ROW_Z = -5.622;

    public final AprilTagProcessor tags;
    public final VisionPortal portal;
    public String status;
    private boolean cameraSet;

    public HiveTags(HardwareMap hardwareMap, boolean liveView) {
        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .setDrawAxes(false)
                .setDrawCubeProjection(false);
        if (SystemConstants.HiveTags.FX > 0) {
            builder.setLensIntrinsics(SystemConstants.HiveTags.FX, SystemConstants.HiveTags.FY, SystemConstants.HiveTags.CX, SystemConstants.HiveTags.CY);
        }
        tags = builder.build();
        tags.setDecimation((float) SystemConstants.HiveTags.DECIMATION);

        WebcamName cam = findCamera(hardwareMap);
        if (cam == null) {
            portal = null;
            return;
        }
        portal = new VisionPortal.Builder()
                .setCamera(cam)
                .setCameraResolution(new Size(SystemConstants.HiveTags.WIDTH, SystemConstants.HiveTags.HEIGHT))
                .setStreamFormat(SystemConstants.HiveTags.MJPEG ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2)
                .addProcessor(tags)
                .enableLiveView(liveView)
                .build();
    }

    /**
     * The webcam named HiveTags.WEBCAM_NAME in the robot config. If the config has no such name: the one attached
     * webcam that is not the POLLEN camera (Camera.WEBCAM_NAME). Never guesses between two.
     */
    private WebcamName findCamera(HardwareMap hardwareMap) {
        String name = SystemConstants.HiveTags.WEBCAM_NAME;
        WebcamName named = hardwareMap.tryGet(WebcamName.class, name);
        if (named != null) {
            status = "\"" + name + "\" from the config";
            return named;
        }

        WebcamName pollen = hardwareMap.tryGet(WebcamName.class, SystemConstants.Camera.WEBCAM_NAME);
        List<WebcamName> others = new ArrayList<>();
        for (WebcamName cam : ClassFactory.getInstance().getCameraManager().getAllWebcams()) {
            // The serial is what a <Webcam name=".." serialNumber=".."/> config entry needs: logged for that.
            RobotLog.ii("HiveTags", "attached webcam serialNumber=\"" + cam.getSerialNumber() + "\"");
            boolean isPollen = pollen != null && cam.getSerialNumber().matches(pollen.getSerialNumber());
            if (!isPollen) others.add(cam);
        }
        if (others.size() != 1) {
            status = (others.isEmpty() ? "no HIVE camera attached" : others.size() + " webcams could be the HIVE camera")
                    + " - name it \"" + name + "\" in the robot config";
            return null;
        }
        status = "webcam " + others.get(0).getSerialNumber() + ", NOT in the config as \"" + name + "\"";
        return others.get(0);
    }

    public boolean setCamera() {
        if (cameraSet || portal == null || portal.getCameraState() != VisionPortal.CameraState.STREAMING) return cameraSet;
        if (SystemConstants.HiveTags.EXPOSURE_MS > 0) {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure((long) SystemConstants.HiveTags.EXPOSURE_MS, TimeUnit.MILLISECONDS);
            if (SystemConstants.HiveTags.GAIN > 0) portal.getCameraControl(GainControl.class).setGain(SystemConstants.HiveTags.GAIN);
        }
        cameraSet = true;
        return true;
    }

    public Hive find(Alliance alliance) {
        Hive best = null;
        for (Hive hive : all()) {
            if (!hive.name.startsWith(alliance.name())) continue;
            if (!hive.active) continue;
            if (hive.percentOfTags < SystemConstants.HiveTags.MIN_PERCENT_OF_TAGS) continue;
            if (Math.abs(hive.correctionDeg) > SystemConstants.HiveTags.MAX_CORRECTION_DEG) continue;
            if (best == null || Math.abs(hive.correctionDeg) < Math.abs(best.correctionDeg)) best = hive;
        }
        return best;
    }

    public List<Hive> all() {
        List<Hive> hives = new ArrayList<>();
        if (portal == null) return hives;
        for (AprilTagDetection d : tags.getDetections()) {
            if (d instanceof AprilTagClusterDetection && d.rawPose != null) {
                hives.add(solve((AprilTagClusterDetection) d));
            }
        }
        return hives;
    }

    private Hive solve(AprilTagClusterDetection d) {
        // SDK cluster frame (AprilTagGameDatabase.getBioBuzzCluster): x right, y down, z into the CELL; the tag
        // row's center is at (0, 7.1874, -5.622). On the practice hive the IDs run the other way from how the strip
        // reads, so the SDK frame sits 180 deg about z from the printed strip: the CELL opening is on the SDK +y
        // side (host replay of 6 photos, 2026-12-10, FINDINGS). The whole CELL turns with the HIVE, so +y points
        // up on the up-facing (ACTIVE) CELL and down on the tipped one.
        double above = SystemConstants.HiveTags.AIM_ABOVE_TAG_ROW_IN;
        double behind = SystemConstants.HiveTags.AIM_BEHIND_TAGS_IN;
        double[] row = camera(point(d, 0, SDK_ROW_Y, SDK_ROW_Z));
        double[] center = camera(point(d, 0, SDK_ROW_Y + above, SDK_ROW_Z + behind));
        double[] upSide = camera(point(d, 0, SDK_ROW_Y + 1, SDK_ROW_Z));
        // Opening axis above the camera's horizontal: about +/-35..65 deg for a resting CELL, near 0 mid-TIP.
        double tiltDeg = Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, row[1] - upSide[1]))));
        boolean active = tiltDeg > SystemConstants.HiveTags.ACTIVE_MIN_TILT_DEG;

        double yaw = Math.toRadians(SystemConstants.HiveTags.CAM_YAW_RIGHT_DEG);
        double right = center[0] * Math.cos(yaw) + center[2] * Math.sin(yaw) + SystemConstants.HiveTags.CAM_RIGHT_OF_TURRET_IN;
        double forward = -center[0] * Math.sin(yaw) + center[2] * Math.cos(yaw) + SystemConstants.HiveTags.CAM_FORWARD_OF_TURRET_IN;

        Hive hive = new Hive();
        hive.name = d.metadata.name;
        hive.percentOfTags = d.percentClusterFound;
        hive.correctionDeg = Math.toDegrees(Math.atan2(right, forward)) + SystemConstants.HiveTags.AIM_TRIM_DEG;
        hive.distanceIn = Math.hypot(right, forward);
        hive.forwardIn = forward;
        hive.rightIn = right;
        hive.heightAboveCameraIn = -center[1];
        hive.active = active;
        hive.tiltDeg = tiltDeg;
        hive.frameNanos = d.frameAcquisitionNanoTime;
        return hive;
    }

    private static double[] point(AprilTagDetection d, double x, double y, double z) {
        MatrixF r = d.rawPose.R;
        return new double[]{
                r.get(0, 0) * x + r.get(0, 1) * y + r.get(0, 2) * z + d.rawPose.x,
                r.get(1, 0) * x + r.get(1, 1) * y + r.get(1, 2) * z + d.rawPose.y,
                r.get(2, 0) * x + r.get(2, 1) * y + r.get(2, 2) * z + d.rawPose.z};
    }

    private static double[] camera(double[] p) {
        double flip = SystemConstants.HiveTags.CAMERA_UPSIDE_DOWN ? -1 : 1;
        double x = flip * p[0], y = flip * p[1], z = p[2];
        double pitch = Math.toRadians(SystemConstants.HiveTags.CAM_PITCH_UP_DEG);
        return new double[]{x, y * Math.cos(pitch) - z * Math.sin(pitch), y * Math.sin(pitch) + z * Math.cos(pitch)};
    }

    public void close() {
        if (portal != null) portal.close();
    }
}
