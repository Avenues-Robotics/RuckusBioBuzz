package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;

public final class SystemConstants {
    private SystemConstants() {}

    @Config
    @Configurable
    public static class TeleOp {
        public static double RED_START_X = 7.5;
        public static double RED_START_Y = 132.5;
        public static double RED_START_HEADING_DEG = 270;
        public static double BLUE_START_X = 134;
        public static double BLUE_START_Y = 9;
        public static double BLUE_START_HEADING_DEG = 90;
        public static double SHOOT_TRIGGER = 0.5;
        public static boolean HIVE_CAMERA = true;
    }

    @Config
    @Configurable
    public static class Cache {

    }

    @Config
    @Configurable
    public static class Shooter {
        public enum robotState {
            INTAKE, STOP, REJECT, SHOOT
        }

        public static double MIN_GATE_OPEN_S = 0.3;
        public static double HOLD_SPEED_FRACTION = 0.20;
        public static boolean CAMERA_NUDGE = true;
        // 0.45 since the 800x600 HIVE camera: at an estimated 6 pictures/s one arrives up to ~0.37 s after aiming.
        public static double CAMERA_WAIT_S = 0.45;
        public static double LEAD_MS = 0;
    }

    @Config
    @Configurable
    public static class CameraPose {
        public static boolean ENABLED = true;
        public static double BLEND = 0.3;
        public static double MIN_INTERVAL_MS = 200;
        public static double MAX_JUMP_IN = 12;
        public static double HISTORY_S = 1.0;
        public static double STILL_SPEED_IN_S = 1.0;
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
        public static boolean REVERSED = false;
        public static double TICKS_PER_DEG = 0;
        public static double MIN_DEG = -90;
        public static double MAX_DEG = 90;
        public static double PARK_DEG = 0;
        public static double FORWARD_IN = -0.718;
        public static double LEFT_IN = 0;
        public static double KP = 0.02;
        public static double KI = 0;
        public static double KPV = 0.001;
        public static double KV = 0;
        public static double KS = 0.04;
        public static double I_LIMIT = 10;
        public static double MAX_POWER = 0.6;
        public static double AIM_TOL_DEG = 0.5;
        public static double SETTLED_RATE_DEG_S = 5;
    }

    @Config
    @Configurable
    public static class Hood {
        public static double SERVO_AT_60 = 0.5;
        public static double SERVO_AT_90 = 0.5;
    }

    @Config
    @Configurable
    public static class Depollinator {
        public static double UP = 0.5;
        public static double DOWN = 0.5;
    }

    @Config
    @Configurable
    public static class Names {
        public static String FLYWHEEL = "flywheel";
        public static String TURRET = "turret";
        public static String HOOD = "hood";
        public static String GATE = "gate";
        public static String DEPOLLINATOR = "depollinator";
        public static String INTAKE_LEFT = "intakeLeft";
        public static String INTAKE_RIGHT = "intakeRight";
    }

    @Config
    @Configurable
    public static class Tuner {
        public static double MAX_FLYWHEEL_SPEED = 2800;
        public static double JOG_MAX_POWER = 0.3;
        public static double SHOT_OPEN_S = 0.35;
        public static double SHOT_FEED_POWER = 1.0;
        public static double CLIENT_TIMEOUT_S = 30;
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
    public static class HiveVision {
        public static double[] RED_LOW_A = {0, 110, 70};
        public static double[] RED_HIGH_A = {8, 255, 255};
        public static double[] RED_LOW_B = {165, 110, 70};
        public static double[] RED_HIGH_B = {180, 255, 255};
        public static double[] BLUE_LOW = {100, 110, 50};
        public static double[] BLUE_HIGH = {128, 255, 255};
        public static int WORK_WIDTH = 320;
        public static int SOLID_PX = 4;
        public static int SOLID_GROW_PX = 2;
        public static int CLOSE_PX = 2;
        public static double MIN_WIDTH_FRAC = 0.06;
        public static double MAX_FILL = 0.40;
        public static double MIN_ASPECT = 0.6;
        public static double MAX_ASPECT = 4.0;
        public static double MIN_SIZE_OF_BIGGEST = 0.5;
        public static double MAX_OFFSET_FRAC = 0.45;
        public static double MIDLINE_FRAC = 0.5;

        public static double AIM_TOL_DEG = 1.0;
        public static double GAIN = 1.0;
        public static int MAX_TRIES = 1;
        public static double SETTLE_MS = 120;
        public static double FRAME_LATENCY_MS = 60;
        public static double TIMEOUT_MS = 400;
        public static boolean KEEP_CORRECTION = true;
    }

    @Config
    @Configurable
    public static class HiveTags {
        // The HIVE camera is its own webcam: SWYFT USB Camera (OV9281, black and white, MJPEG only). Class Camera
        // above stays the POLLEN camera. Lens numbers: res/xml/teamwebcamcalibrations.xml, for 1280x800 and 800x600
        // only; another size needs its own entry there (or FX/FY/CX/CY below).
        public static String WEBCAM_NAME = "Hive Camera";
        public static int WIDTH = 800;
        public static int HEIGHT = 600;
        public static boolean MJPEG = true;
        public static boolean CAMERA_UPSIDE_DOWN = true;
        public static double CAM_RIGHT_OF_TURRET_IN = 0;
        // Negative = lens BEHIND the turret axis (mount sits above and behind the flywheel). From CAD, NOT measured.
        public static double CAM_FORWARD_OF_TURRET_IN = -1.75;
        public static double CAM_YAW_RIGHT_DEG = 0;
        // 50 = the mount's CAD angle (camera upside down, lens 12.93 in off the floor). Best of 43-55 by geometry over the
        // launch-zone spots (FINDINGS 2026-12-27). NOT measured on the robot.
        public static double CAM_PITCH_UP_DEG = 50;
        // 0 = use the calibration file. Only set these to override it.
        public static double FX = 0;
        public static double FY = 0;
        public static double CX = 0;
        public static double CY = 0;
        public static double DECIMATION = 1.0;
        // 5 = a first guess against motion blur, not tried on the robot. Too dark: raise GAIN. 0 = automatic.
        public static double EXPOSURE_MS = 5;
        public static int GAIN = 0;
        public static int MIN_PERCENT_OF_TAGS = 50;
        public static double MAX_CORRECTION_DEG = 8;
        public static double AIM_TRIM_DEG = 0;
        // Aim point = the center of the CELL opening (equal room left and right from any angle), measured from
        // the center of the 4-tag row along the CELL's own axes. ABOVE 4.45 = rim height at the black cap on the
        // center post (4 phone photos 2026-12-10, 4.32-4.56 in). BEHIND 7 = half the opening's front-to-back
        // length, PROVISIONAL: manual summary ~14 in, photos 14-18 in. Tape it: cap to back of rim, / 2.
        public static double AIM_ABOVE_TAG_ROW_IN = 4.45;
        public static double AIM_BEHIND_TAGS_IN = 7;
        // A CELL counts as ACTIVE only when its opening points at least this far above the camera's horizontal
        // (a CELL caught mid-TIP is neither). Photos 2026-12-10: up CELLs +23.6..+65.9, tipped -21.4..-64.3 deg
        // (n=35, phone camera pitched and rolled; the +23.6 / -21.4 pair was a HIVE being pushed by hand).
        public static double ACTIVE_MIN_TILT_DEG = 10;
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
    public static class Zone {
        public static double FIELD_SIZE = 141.5;
        public static double ROBOT_LENGTH = 18;
        public static double ROBOT_WIDTH = 15;   // was 18 until 2026-12-04; robot is 18 long x 15 wide (operator)
        public static double fieldx = 141.5;
        public static double fieldy = 141.5;
        public static int yOffsetNectar = 0;
        public static int yOffsetPollen = 0;
        public static int xQuality = 10;
        public static int yQuality = 10;
        public static int[][] mapNectar = {{0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
        // Red frame: row y (audience -> far wall), column x (red wall -> blue wall); blue is turned 180 deg.
        // 2026-11-23: repainted by the operator on Mechanism Tuner's Zone map tab (over the field drawing), 10 x 10
        // cells of 14.15 in: the audience-wall row (y 0-14) full width, and y 14-28 for x 14-113.
        // Also count the map flipped top-to-bottom (y -> FIELD_SIZE - y), so the far hive end has the same zone as
        // the audience end (ZoneCheck; operator 2026-12-03). Blue's 180 deg turn is applied first, then this.
        public static boolean MIRROR_FAR_HALF = true;
        public static int[][] mapPollen = {{1, 1, 1, 1, 1, 1, 1, 1, 1, 1}, {0, 1, 1, 1, 1, 1, 1, 1, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
    }

    @Config
    @Configurable
    public static class Field {

    }
}
