package org.firstinspires.ftc.teamcode.pipelines;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.SystemConstants.Camera;
import org.firstinspires.ftc.teamcode.SystemConstants.HiveVision;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

public class HivePipeline implements VisionProcessor {

    public static class Result {
        public boolean found;
        public double offsetPx;
        public double angleDeg;
        public double boxX, boxY, boxW, boxH;
        public int candidates;
        public double processMs;
        public long timeNanos;
    }

    public volatile Alliance alliance = Alliance.RED;
    public volatile Result result = new Result();
    public volatile String saveTo;
    public volatile double frameWidth;

    private final Mat rotated = new Mat();
    private final Mat bgr = new Mat();
    private final Mat small = new Mat();
    private final Mat hsv = new Mat();
    private final Mat mask = new Mat();
    private final Mat mask2 = new Mat();
    private final Mat solid = new Mat();
    private final Mat hierarchy = new Mat();

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat input, long captureTimeNanos) {
        long now = System.nanoTime();
        Mat frame = input;
        if (Camera.ROTATE_DEG == 180) {
            Core.rotate(input, rotated, Core.ROTATE_180);
            frame = rotated;
        }

        String path = saveTo;
        if (path != null) {
            Imgproc.cvtColor(frame, bgr, Imgproc.COLOR_RGB2BGR);
            Imgcodecs.imwrite(path, bgr);
            saveTo = null;
        }

        double scale = (double) HiveVision.WORK_WIDTH / frame.cols();
        Imgproc.resize(frame, small, new Size(HiveVision.WORK_WIDTH, Math.round(frame.rows() * scale)), 0, 0, Imgproc.INTER_AREA);
        Imgproc.cvtColor(small, hsv, Imgproc.COLOR_RGB2HSV);

        if (alliance == Alliance.BLUE) {
            Core.inRange(hsv, scalar(HiveVision.BLUE_LOW), scalar(HiveVision.BLUE_HIGH), mask);
        } else {
            Core.inRange(hsv, scalar(HiveVision.RED_LOW_A), scalar(HiveVision.RED_HIGH_A), mask);
            Core.inRange(hsv, scalar(HiveVision.RED_LOW_B), scalar(HiveVision.RED_HIGH_B), mask2);
            Core.bitwise_or(mask, mask2, mask);
        }

        Mat openKernel = disk(HiveVision.SOLID_PX);
        Mat growKernel = disk(HiveVision.SOLID_GROW_PX);
        Mat closeKernel = disk(HiveVision.CLOSE_PX);
        Imgproc.morphologyEx(mask, solid, Imgproc.MORPH_OPEN, openKernel);
        Imgproc.dilate(solid, solid, growKernel);
        Core.bitwise_not(solid, solid);
        Core.bitwise_and(mask, solid, mask);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, closeKernel);
        openKernel.release();
        growKernel.release();
        closeKernel.release();

        List<MatOfPoint> contours = new ArrayList<>();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        int w = small.cols();
        List<Rect> rims = new ArrayList<>();
        double biggest = 0;
        for (MatOfPoint c : contours) {
            Rect r = Imgproc.boundingRect(c);
            c.release();
            if (r.width < HiveVision.MIN_WIDTH_FRAC * w) continue;
            Mat box = mask.submat(r);
            double fill = Core.countNonZero(box) / (double) r.area();
            box.release();
            double aspect = r.width / (double) r.height;
            if (fill > HiveVision.MAX_FILL || aspect < HiveVision.MIN_ASPECT || aspect > HiveVision.MAX_ASPECT) continue;
            rims.add(r);
            biggest = Math.max(biggest, r.width);
        }

        double mid = HiveVision.MIDLINE_FRAC * w;
        Rect best = null;
        double bestOff = 0;
        for (Rect r : rims) {
            double off = r.x + r.width / 2.0 - mid;
            if (r.width < HiveVision.MIN_SIZE_OF_BIGGEST * biggest) continue;
            if (Math.abs(off) > HiveVision.MAX_OFFSET_FRAC * w) continue;
            if (best == null || Math.abs(off) < Math.abs(bestOff)) {
                best = r;
                bestOff = off;
            }
        }

        Result out = new Result();
        out.timeNanos = now;
        out.candidates = rims.size();
        out.processMs = (System.nanoTime() - now) / 1e6;
        if (best != null) {
            double focal = (w / 2.0) / Math.tan(Math.toRadians(Camera.HFOV_DEG / 2));
            out.found = true;
            out.offsetPx = bestOff / scale;
            out.angleDeg = Math.toDegrees(Math.atan(bestOff / focal));
            out.boxX = best.x / scale;
            out.boxY = best.y / scale;
            out.boxW = best.width / scale;
            out.boxH = best.height / scale;
        }
        frameWidth = frame.cols();
        result = out;
        return out;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        Result r = (Result) userContext;
        if (r == null) return;
        float s = scaleBmpPxToCanvasPx;
        double fw = frameWidth;
        boolean flip = Camera.ROTATE_DEG == 180;
        Paint line = new Paint();
        line.setStrokeWidth(2);
        line.setStyle(Paint.Style.STROKE);
        line.setColor(Color.WHITE);
        float midX = (float) (HiveVision.MIDLINE_FRAC * fw);
        if (flip) midX = (float) (fw - midX);
        canvas.drawLine(midX * s, 0, midX * s, onscreenHeight, line);
        if (!r.found) return;
        line.setColor(Color.YELLOW);
        line.setStrokeWidth(4);
        double x = r.boxX, y = r.boxY;
        if (flip) {
            x = fw - r.boxX - r.boxW;
            y = onscreenHeight / s - r.boxY - r.boxH;
        }
        canvas.drawRect((float) x * s, (float) y * s, (float) (x + r.boxW) * s, (float) (y + r.boxH) * s, line);
    }

    public void release() {
        rotated.release();
        bgr.release();
        small.release();
        hsv.release();
        mask.release();
        mask2.release();
        solid.release();
        hierarchy.release();
    }

    private static Scalar scalar(double[] v) {
        return new Scalar(v[0], v[1], v[2]);
    }

    private static Mat disk(int radius) {
        return Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(2 * radius + 1, 2 * radius + 1));
    }
}
