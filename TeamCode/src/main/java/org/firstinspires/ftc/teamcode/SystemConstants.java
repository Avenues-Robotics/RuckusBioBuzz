package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;

public final class SystemConstants {
    private SystemConstants() {}

    @Config
    @Configurable
    public static class TeleOp {

    }

    @Config
    @Configurable
    public static class Cache {

    }

    @Config
    @Configurable
    public static class Shooter {
        public static double MIN_GATE_OPEN_S = 0.3;
        public static double HOLD_SPEED_FRACTION = 0.20;
    }

    @Config
    @Configurable
    public static class Flywheel {
        public static boolean POLLEN_FLYWHEEL_REVERSED = false;
        public static double AT_SPEED_FRACTION = 0.05;
        public static double IDLE_FRACTION = 0.5;
        public static boolean F_VOLTAGE_COMP = true;
        public static double F_NOMINAL_VOLTS = 12.6;
        public static double F_COMP_TAU_S = 1.0;
        public static double F_COMP_UPDATE_MS = 250;
        public static PIDFCoefficients POLLEN_PIDF = new PIDFCoefficients(450, 0.1, 0, 14.0);
    }

    @Config
    @Configurable
    public static class Turret {

    }

    @Config
    @Configurable
    public static class Gate {
        public static double openPos = 0.39;
        public static double closePos = 0.5;
    }

    @Config
    @Configurable
    public static class Intake {
        public static double INTAKE_FEED_POWER = 1.0;
        public static double SHOOT_FEED_POWER = 1;
        public static boolean INTAKE_REVERSED = false;
        public static boolean INTAKE_LEFT_REVERSED = false;
        public static boolean INTAKE_RIGHT_REVERSED = true;
        public static double REVERSE_BRAKE_MS = 60;
    }

    @Config
    @Configurable
    public static class ColorCheck {

    }

    @Config
    @Configurable
    public static class Scoopula {

    }

    @Config
    @Configurable
    public static class Camera {
        public static boolean ENABLED = false;
        public static String WEBCAM_NAME = "Webcam 1";
        public static int WIDTH = 640;
        public static int HEIGHT = 480;
        public static int ROTATE_DEG = 180;

        public static double HFOV_DEG = 55;
        public static double CAMERA_FORWARD_IN = 4.75;
        public static double CAMERA_RIGHT_IN = 4.5;
        public static double STREAM_FPS = 10;
        public static double STREAM_WIDTH = 320;
        public static double JPEG_QUALITY = 60;
    }

    @Config
    @Configurable
    public static class HivePosition {
        public static double RED_UP_X = 61;
        public static double RED_UP_Y = 85;
        public static double RED_DOWN_X = 56;
        public static double RED_DOWN_Y = 40;
        public static double BLUE_UP_X = 85;
        public static double BLUE_UP_Y = 101.5;
        public static double BLUE_DOWN_X = 90;
        public static double BLUE_DOWN_Y = 53;
        public static double HALF_Y = 71;
        public static double HALF_Y_HYSTERESIS_IN = 4;
    }

    @Config
    @Configurable
    public static class Field {

    }
}
