package org.firstinspires.ftc.teamcode.diagnostics.tuner;

import com.pedropathing.control.PIDFCoefficients;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import android.text.TextUtils;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.SystemConstants;
import org.firstinspires.ftc.teamcode.SystemConstants.Names;
import org.firstinspires.ftc.teamcode.SystemConstants.Tuner;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.modules.HoodRegression;
import org.firstinspires.ftc.teamcode.pipelines.HiveTags;
import org.firstinspires.ftc.teamcode.systems.Hood;
import org.firstinspires.ftc.teamcode.systems.Turret;

import java.io.File;
import java.io.FileWriter;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.io.BufferedReader;
import java.io.FileReader;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

@TeleOp(name = "Mechanism Tuner v2", group = "Diagnostics")
public class MechanismTunerV2 extends OpMode {
    static final Class<?>[] TUNABLES = {
            SystemConstants.Flywheel.class, SystemConstants.Turret.class, SystemConstants.Hood.class,
            SystemConstants.Gate.class, SystemConstants.Depollinator.class, SystemConstants.Intake.class,
            SystemConstants.HiveTags.class, SystemConstants.Tuner.class};
    static final File SHOTS_FILE = new File(AppUtil.FIRST_FOLDER, "tuner_shots.csv");

    static class Shot {
        int id;
        double distance, target, speedAtShot, minSpeed, hoodDeg;
        String result = "";
    }

    DcMotorEx flywheel, intakeLeft, intakeRight;
    Turret turret;
    Hood hood;
    Servo gate, depollinator;
    VoltageSensor battery;
    HiveTags camera;

    final List<String> missing = new ArrayList<>();
    final Map<String, String> initial = new LinkedHashMap<>();
    final List<Shot> shots = new ArrayList<>();
    String message = "ready";
    boolean started;
    Alliance alliance = Alliance.RED;

    double flyTarget;
    double lastFlyCommand = -1;
    boolean turretHold;
    boolean ramping;
    double rampDeg, rampEndDeg, rampRateDegS;
    long lastRampNs;
    double jogPower;
    long jogUntilMs;
    double intakeLeftPower, intakeRightPower;
    double distanceIn = Double.NaN;
    double volts;
    long lastVoltsMs, lastPublishMs, lastRecPublishMs;

    Shot activeShot;
    long shotEndMs;

    boolean recording;
    StringBuilder rec = new StringBuilder();
    int recRows;
    long recStartNs;

    long camStatsUntilMs, camStatsStartMs, lastCamFrame;
    final List<Double> camCorrections = new ArrayList<>();
    double camFpsSum;
    int camFpsCount;
    String camStats = "";

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        flywheel = motor(Names.FLYWHEEL);
        intakeLeft = motor(Names.INTAKE_LEFT);
        intakeRight = motor(Names.INTAKE_RIGHT);
        DcMotorEx turretMotor = motor(Names.TURRET);
        if (turretMotor != null) turret = new Turret(turretMotor);
        Servo hoodServo = servo(Names.HOOD);
        if (hoodServo != null) hood = new Hood(hoodServo);
        gate = servo(Names.GATE);
        depollinator = servo(Names.DEPOLLINATOR);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        if (flywheel != null) {
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            writeFlywheelPidf();
        }
        initial.putAll(tunables());
        loadShots();
        TunerWeb.commands.clear();
        TunerWeb.lastClientMs = System.currentTimeMillis();
        message = missing.isEmpty() ? "INIT - press START, nothing moves before it" : "INIT - not in the config: " + missing;
    }

    @Override
    public void init_loop() {
        handleCommands();
        publish();
    }

    @Override
    public void start() {
        started = true;
        TunerWeb.lastClientMs = System.currentTimeMillis();
        message = "running - idle until a command";
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();
        handleCommands();
        if (now - TunerWeb.lastClientMs > Tuner.CLIENT_TIMEOUT_S * 1000 && anythingMoving()) {
            stopAll("stopped: no browser or script for " + (int) Tuner.CLIENT_TIMEOUT_S + " s");
        }
        if (battery != null && now - lastVoltsMs > 250) {
            volts = battery.getVoltage();
            lastVoltsMs = now;
        }
        runFlywheel();
        runTurret(now);
        runShot(now);
        runIntake();
        runCameraStats(now);
        record();
        publish();
    }

    @Override
    public void stop() {
        stopAll("stopped");
        if (camera != null) camera.close();
        TunerWeb.state = "{\"live\":false}";
    }

    void runFlywheel() {
        if (flywheel == null || flyTarget == lastFlyCommand) return;
        flywheel.setDirection(SystemConstants.Flywheel.POLLEN_FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (flyTarget > 0) flywheel.setVelocity(flyTarget);
        else flywheel.setPower(0);
        lastFlyCommand = flyTarget;
    }

    void runTurret(long now) {
        if (turret == null) return;
        turret.readSensors();
        if (now < jogUntilMs) turret.setPower(jogPower);
        else if (turretHold) {
            if (ramping) advanceRamp();
            turret.update();
        }
        else if (turret.power() != 0) turret.setPower(0);
    }

    void runShot(long now) {
        if (activeShot == null) return;
        activeShot.minSpeed = Math.min(activeShot.minSpeed, flywheelSpeed());
        if (now < shotEndMs) return;
        if (gate != null) gate.setPosition(SystemConstants.Gate.closePos);
        shots.add(activeShot);
        message = String.format(Locale.US, "shot %d: %.0f ticks/s at the gate, dipped to %.0f - mark it scored or missed", activeShot.id, activeShot.speedAtShot, activeShot.minSpeed);
        activeShot = null;
        saveShots();
    }

    void runIntake() {
        double left = activeShot != null ? Tuner.SHOT_FEED_POWER : intakeLeftPower;
        double right = activeShot != null ? Tuner.SHOT_FEED_POWER : intakeRightPower;
        if (intakeLeft != null) {
            intakeLeft.setDirection(SystemConstants.Intake.INTAKE_LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            intakeLeft.setPower(left);
        }
        if (intakeRight != null) {
            intakeRight.setDirection(SystemConstants.Intake.INTAKE_RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            intakeRight.setPower(right);
        }
    }

    void runCameraStats(long now) {
        if (camera == null || camStatsUntilMs == 0) return;
        HiveTags.Hive hive = camera.find(alliance);
        if (hive != null && hive.frameNanos != lastCamFrame) {
            lastCamFrame = hive.frameNanos;
            camCorrections.add(hive.correctionDeg);
        }
        camFpsSum += camera.portal == null ? 0 : camera.portal.getFps();
        camFpsCount++;
        if (now < camStatsUntilMs) return;
        double seconds = (now - camStatsStartMs) / 1000.0;
        double fps = camFpsCount == 0 ? 0 : camFpsSum / camFpsCount;
        double mean = 0, sd = 0;
        for (double c : camCorrections) mean += c / camCorrections.size();
        for (double c : camCorrections) sd += (c - mean) * (c - mean) / Math.max(1, camCorrections.size() - 1);
        camStats = String.format(Locale.US, "%.0f s: hive in %d of ~%.0f frames (%.0f%%), correction mean %.2f sd %.2f deg, %.1f fps",
                seconds, camCorrections.size(), fps * seconds, 100 * camCorrections.size() / Math.max(1, fps * seconds), mean, Math.sqrt(sd), fps);
        camStatsUntilMs = 0;
        message = "camera: " + camStats;
    }

    void record() {
        if (!recording) return;
        double t = (System.nanoTime() - recStartNs) / 1e9;
        rec.append(String.format(Locale.US, "%.4f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.3f,%.1f,%d,%.2f\n", t, flyTarget, flywheelSpeed(),
                turret == null ? 0 : turret.targetDeg(), turret == null ? 0 : turret.angleDeg(),
                turret == null ? 0 : turret.targetRateDegS(), turret == null ? 0 : turret.rateDegS(), turret == null ? 0 : turret.power(),
                hood == null ? 0 : hood.angleDeg(), activeShot != null ? 1 : 0, volts));
        recRows++;
        long now = System.currentTimeMillis();
        if (recRows >= 6000) {
            recording = false;
            message = "recording full (6000 rows)";
        }
        if (!recording || now - lastRecPublishMs > 500) {
            TunerWeb.recordingCsv = rec.toString();
            lastRecPublishMs = now;
        }
    }

    void handleCommands() {
        Map<String, String> c;
        while ((c = TunerWeb.commands.poll()) != null) {
            try {
                handle(c);
            } catch (RuntimeException e) {
                message = "command " + c.get("cmd") + " failed: " + e.getMessage();
            }
        }
    }

    void handle(Map<String, String> c) {
        String cmd = c.getOrDefault("cmd", "");
        switch (cmd) {
            case "stop": stopAll("stopped by command"); return;
            case "set": set(c.get("key"), c.get("value")); return;
            case "distance": distanceIn = "camera".equals(c.get("value")) ? cameraDistance() : num(c, "value"); return;
            case "alliance": alliance = "blue".equals(c.get("value")) ? Alliance.BLUE : Alliance.RED; return;
            case "result": markShot((int) num(c, "id"), c.getOrDefault("value", "")); return;
            case "table": setTable(c.getOrDefault("value", "")); return;
            case "camera": camera(c.get("value")); return;
            case "rec": record(c.get("value")); return;
        }
        if (!started) {
            message = "press START on the Driver Station first (" + cmd + " refused)";
            return;
        }
        switch (cmd) {
            case "fly": flyTarget = Math.max(0, Math.min(Tuner.MAX_FLYWHEEL_SPEED, num(c, "value"))); break;
            case "flyPidf": flyPidf(c); break;
            case "hood": need(hood, Names.HOOD).setAngle(num(c, "value")); break;
            case "servo": servoNamed(c.get("name")).setPosition(Math.max(0, Math.min(1, num(c, "value")))); break;
            case "mark": mark(c.get("value")); break;
            case "gate": need(gate, Names.GATE).setPosition("open".equals(c.get("value")) ? SystemConstants.Gate.openPos : SystemConstants.Gate.closePos); break;
            case "dep": need(depollinator, Names.DEPOLLINATOR).setPosition("down".equals(c.get("value")) ? SystemConstants.Depollinator.DOWN : SystemConstants.Depollinator.UP); break;
            case "intake": intakeLeftPower = clamp1(num(c, "left")); intakeRightPower = clamp1(num(c, "right")); break;
            case "turret": turretTo(num(c, "value")); break;
            case "turretRamp": turretRamp(num(c, "value"), num(c, "rate")); break;
            case "turretOff": turretHold = false; ramping = false; break;
            case "jog": jog(num(c, "value")); break;
            case "turretZero": need(turret, Names.TURRET).zeroHere(); turretHold = false; message = "turret encoder zeroed here"; break;
            case "turns": turns(num(c, "value")); break;
            case "shoot": shoot(); break;
            case "camStats": camStats(num(c, "value")); break;
            default: message = "unknown command " + cmd;
        }
    }

    void flyPidf(Map<String, String> c) {
        PIDFCoefficients pidf = SystemConstants.Flywheel.POLLEN_PIDF;
        pidf.P = num(c, "p");
        pidf.I = num(c, "i");
        pidf.D = num(c, "d");
        pidf.F = num(c, "f");
        writeFlywheelPidf();
        message = String.format(Locale.US, "flywheel PIDF %.3f %.3f %.3f %.3f written to the hub", pidf.P, pidf.I, pidf.D, pidf.F);
    }

    void writeFlywheelPidf() {
        if (flywheel == null) return;
        PIDFCoefficients p = SystemConstants.Flywheel.POLLEN_PIDF;
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new com.qualcomm.robotcore.hardware.PIDFCoefficients(p.P, p.I, p.D, p.F));
        lastFlyCommand = -1;
    }

    void mark(String what) {
        switch (what) {
            case "hood60": SystemConstants.Hood.SERVO_AT_60 = need(hood, Names.HOOD).servo.getPosition(); break;
            case "hood90": SystemConstants.Hood.SERVO_AT_90 = need(hood, Names.HOOD).servo.getPosition(); break;
            case "gateOpen": SystemConstants.Gate.openPos = need(gate, Names.GATE).getPosition(); break;
            case "gateClosed": SystemConstants.Gate.closePos = need(gate, Names.GATE).getPosition(); break;
            case "depUp": SystemConstants.Depollinator.UP = need(depollinator, Names.DEPOLLINATOR).getPosition(); break;
            case "depDown": SystemConstants.Depollinator.DOWN = need(depollinator, Names.DEPOLLINATOR).getPosition(); break;
            case "turretMin": SystemConstants.Turret.MIN_DEG = need(turret, Names.TURRET).angleDeg(); break;
            case "turretMax": SystemConstants.Turret.MAX_DEG = need(turret, Names.TURRET).angleDeg(); break;
            default: message = "unknown mark " + what; return;
        }
        message = "marked " + what;
    }

    void turretTo(double deg) {
        Turret t = need(turret, Names.TURRET);
        if (!t.calibrated()) {
            message = "set the turret scale first (Turret page: zero, turn by hand, enter turns)";
            return;
        }
        if (!turretHold) t.resetIntegral();
        ramping = false;
        t.setTargetDeg(deg);
        turretHold = true;
    }

    void turretRamp(double endDeg, double rateDegS) {
        Turret t = need(turret, Names.TURRET);
        if (!t.calibrated()) {
            message = "set the turret scale first (Turret page: zero, turn by hand, enter turns)";
            return;
        }
        if (!turretHold) t.resetIntegral();
        rampDeg = t.targetDeg();
        rampEndDeg = endDeg;
        rampRateDegS = Math.abs(rateDegS);
        lastRampNs = System.nanoTime();
        ramping = rampRateDegS > 0;
        turretHold = true;
    }

    void advanceRamp() {
        long ns = System.nanoTime();
        double step = rampRateDegS * (ns - lastRampNs) / 1e9;
        lastRampNs = ns;
        double left = rampEndDeg - rampDeg;
        if (Math.abs(left) <= step) {
            ramping = false;
            turret.setTarget(rampEndDeg, 0);
            return;
        }
        rampDeg += Math.signum(left) * step;
        turret.setTarget(rampDeg, Math.signum(left) * rampRateDegS);
    }

    void jog(double power) {
        need(turret, Names.TURRET);
        turretHold = false;
        ramping = false;
        jogPower = Math.max(-Tuner.JOG_MAX_POWER, Math.min(Tuner.JOG_MAX_POWER, power));
        jogUntilMs = System.currentTimeMillis() + 300;
    }

    void turns(double turns) {
        Turret t = need(turret, Names.TURRET);
        if (turns <= 0) {
            message = "turns must be > 0";
            return;
        }
        SystemConstants.Turret.TICKS_PER_DEG = Math.abs(t.ticks()) / (turns * 360);
        message = String.format(Locale.US, "TICKS_PER_DEG = %.3f (%.0f ticks over %.2f turns)", SystemConstants.Turret.TICKS_PER_DEG, t.ticks(), turns);
    }

    void shoot() {
        if (activeShot != null) return;
        need(flywheel, Names.FLYWHEEL);
        if (flyTarget <= 0) {
            message = "spin the flywheel first";
            return;
        }
        Shot s = new Shot();
        s.id = shots.isEmpty() ? 1 : shots.get(shots.size() - 1).id + 1;
        s.distance = distanceIn;
        s.target = flyTarget;
        s.speedAtShot = flywheelSpeed();
        s.minSpeed = s.speedAtShot;
        s.hoodDeg = hood == null ? Double.NaN : hood.angleDeg();
        activeShot = s;
        if (gate != null) gate.setPosition(SystemConstants.Gate.openPos);
        shotEndMs = System.currentTimeMillis() + (long) (Tuner.SHOT_OPEN_S * 1000);
    }

    void markShot(int id, String result) {
        for (Shot s : shots) {
            if (s.id == id) s.result = result;
        }
        if ("delete".equals(result)) shots.removeIf(s -> s.id == id);
        saveShots();
    }

    void setTable(String text) {
        List<double[]> rows = new ArrayList<>();
        for (String row : text.split(";")) {
            if (row.trim().isEmpty()) continue;
            String[] v = row.split(",");
            if (v.length != 7) throw new IllegalArgumentException("each row needs 7 numbers: " + row);
            double[] r = new double[7];
            for (int i = 0; i < 7; i++) r[i] = Double.parseDouble(v[i].trim());
            rows.add(r);
        }
        HoodRegression.TABLE = rows.toArray(new double[0][]);
        message = "HoodRegression.TABLE set live: " + rows.size() + " rows";
    }

    void camera(String value) {
        if ("on".equals(value) && camera == null) {
            camera = new HiveTags(hardwareMap, true);
            message = camera.status;
        } else if ("off".equals(value) && camera != null) {
            camera.close();
            camera = null;
        }
    }

    void camStats(double seconds) {
        if (camera == null) camera("on");
        camCorrections.clear();
        camFpsSum = 0;
        camFpsCount = 0;
        camStatsStartMs = System.currentTimeMillis();
        camStatsUntilMs = camStatsStartMs + (long) (seconds * 1000);
        message = "camera: measuring for " + seconds + " s - keep the robot still";
    }

    double cameraDistance() {
        HiveTags.Hive hive = camera == null ? null : camera.find(alliance);
        if (hive == null) throw new IllegalStateException("camera does not see the " + alliance + " hive");
        return hive.distanceIn;
    }

    void record(String value) {
        if ("on".equals(value)) {
            rec = new StringBuilder("t,flyTarget,flyVel,turretTarget,turretDeg,turretTargetRate,turretRate,turretPower,hoodDeg,shooting,volts\n");
            recRows = 0;
            recStartNs = System.nanoTime();
            recording = true;
        } else {
            recording = false;
            TunerWeb.recordingCsv = rec.toString();
        }
    }

    void stopAll(String why) {
        flyTarget = 0;
        turretHold = false;
        ramping = false;
        jogUntilMs = 0;
        intakeLeftPower = 0;
        intakeRightPower = 0;
        activeShot = null;
        if (gate != null && started) gate.setPosition(SystemConstants.Gate.closePos);
        if (flywheel != null) flywheel.setPower(0);
        lastFlyCommand = 0;
        if (turret != null) turret.setPower(0);
        if (intakeLeft != null) intakeLeft.setPower(0);
        if (intakeRight != null) intakeRight.setPower(0);
        message = why;
    }

    boolean anythingMoving() {
        return flyTarget > 0 || turretHold || intakeLeftPower != 0 || intakeRightPower != 0 || activeShot != null;
    }

    void set(String key, String value) {
        String[] parts = key.split("\\.");
        try {
            Class<?> owner = Class.forName(SystemConstants.class.getName() + "$" + parts[0]);
            if (parts.length == 3) {
                Object holder = owner.getField(parts[1]).get(null);
                Field f = holder.getClass().getField(parts[2]);
                f.setDouble(holder, Double.parseDouble(value));
                if (holder == SystemConstants.Flywheel.POLLEN_PIDF) writeFlywheelPidf();
            } else {
                Field f = owner.getField(parts[1]);
                Class<?> type = f.getType();
                if (type == double.class) f.setDouble(null, Double.parseDouble(value));
                else if (type == int.class) f.setInt(null, (int) Double.parseDouble(value));
                else if (type == boolean.class) f.setBoolean(null, Boolean.parseBoolean(value));
                else f.set(null, value);
                if (owner == SystemConstants.Flywheel.class) writeFlywheelPidf();
            }
            message = key + " = " + value;
        } catch (ReflectiveOperationException e) {
            message = "no tunable " + key;
        }
    }

    Map<String, String> tunables() {
        Map<String, String> out = new LinkedHashMap<>();
        for (Class<?> c : TUNABLES) {
            for (Field f : c.getFields()) {
                if (!Modifier.isStatic(f.getModifiers())) continue;
                String key = c.getSimpleName() + "." + f.getName();
                try {
                    Object v = f.get(null);
                    if (v instanceof PIDFCoefficients) {
                        PIDFCoefficients p = (PIDFCoefficients) v;
                        out.put(key + ".P", Double.toString(p.P));
                        out.put(key + ".I", Double.toString(p.I));
                        out.put(key + ".D", Double.toString(p.D));
                        out.put(key + ".F", Double.toString(p.F));
                    } else if (v instanceof Number || v instanceof Boolean || v instanceof String) {
                        out.put(key, v.toString());
                    }
                } catch (IllegalAccessException ignored) {
                }
            }
        }
        return out;
    }

    void publish() {
        long now = System.currentTimeMillis();
        if (now - lastPublishMs < 50) return;
        lastPublishMs = now;
        StringBuilder j = new StringBuilder(4096);
        j.append("{\"live\":true,\"started\":").append(started)
                .append(",\"message\":").append(q(message))
                .append(",\"missing\":").append(q(TextUtils.join(", ", missing)))
                .append(",\"volts\":").append(n(volts))
                .append(",\"alliance\":").append(q(alliance.name()))
                .append(",\"distance\":").append(n(distanceIn));
        j.append(",\"fly\":{\"present\":").append(flywheel != null)
                .append(",\"target\":").append(n(flyTarget))
                .append(",\"speed\":").append(n(flywheelSpeed()))
                .append(",\"amps\":").append(n(flywheel == null ? 0 : flywheel.getCurrent(CurrentUnit.AMPS))).append('}');
        j.append(",\"turret\":{\"present\":").append(turret != null);
        if (turret != null) {
            j.append(",\"calibrated\":").append(turret.calibrated())
                    .append(",\"hold\":").append(turretHold)
                    .append(",\"deg\":").append(n(turret.angleDeg()))
                    .append(",\"target\":").append(n(turret.targetDeg()))
                    .append(",\"rate\":").append(n(turret.rateDegS()))
                    .append(",\"targetRate\":").append(n(turret.targetRateDegS()))
                    .append(",\"ramping\":").append(ramping)
                    .append(",\"power\":").append(n(turret.power()))
                    .append(",\"ticks\":").append(n(turret.ticks()))
                    .append(",\"atTarget\":").append(turret.atTarget());
        }
        j.append('}');
        j.append(",\"hood\":{\"present\":").append(hood != null)
                .append(",\"deg\":").append(n(hood == null ? 0 : hood.angleDeg()))
                .append(",\"pos\":").append(n(hood == null ? 0 : hood.servo.getPosition())).append('}');
        j.append(",\"gate\":").append(n(gate == null ? Double.NaN : gate.getPosition()))
                .append(",\"dep\":").append(n(depollinator == null ? Double.NaN : depollinator.getPosition()))
                .append(",\"intake\":[").append(n(intakeLeftPower)).append(',').append(n(intakeRightPower)).append(']');
        j.append(",\"camera\":{\"on\":").append(camera != null).append(",\"stats\":").append(q(camStats));
        HiveTags.Hive hive = camera == null ? null : camera.find(alliance);
        if (camera != null) j.append(",\"fps\":").append(n(camera.portal == null ? 0 : camera.portal.getFps()));
        if (hive != null) {
            j.append(",\"hive\":").append(q(hive.name))
                    .append(",\"correction\":").append(n(hive.correctionDeg))
                    .append(",\"hiveDistance\":").append(n(hive.distanceIn))
                    .append(",\"tagsPercent\":").append(hive.percentOfTags);
        }
        j.append('}');
        j.append(",\"rec\":{\"on\":").append(recording).append(",\"rows\":").append(recRows).append('}');
        j.append(",\"shots\":[");
        for (int i = Math.max(0, shots.size() - 60); i < shots.size(); i++) {
            Shot s = shots.get(i);
            if (j.charAt(j.length() - 1) != '[') j.append(',');
            j.append("{\"id\":").append(s.id).append(",\"distance\":").append(n(s.distance))
                    .append(",\"target\":").append(n(s.target)).append(",\"speed\":").append(n(s.speedAtShot))
                    .append(",\"min\":").append(n(s.minSpeed)).append(",\"hood\":").append(n(s.hoodDeg))
                    .append(",\"result\":").append(q(s.result)).append('}');
        }
        j.append("],\"table\":[");
        for (double[] row : HoodRegression.TABLE) {
            if (j.charAt(j.length() - 1) != '[') j.append(',');
            j.append('[');
            for (int i = 0; i < row.length; i++) j.append(i == 0 ? "" : ",").append(n(row[i]));
            j.append(']');
        }
        j.append("],\"tunables\":").append(map(tunables()))
                .append(",\"initial\":").append(map(initial)).append('}');
        TunerWeb.state = j.toString();
        TunerWeb.lastPublishMs = now;
        telemetry.addData("Mechanism Tuner v2", "http://192.168.43.1:8080/tuner");
        telemetry.addData("Status", message);
    }

    void saveShots() {
        StringBuilder csv = new StringBuilder("id,distance,target,speedAtShot,minSpeed,hoodDeg,result\n");
        for (Shot s : shots) {
            csv.append(String.format(Locale.US, "%d,%.1f,%.0f,%.0f,%.0f,%.2f,%s\n", s.id, s.distance, s.target, s.speedAtShot, s.minSpeed, s.hoodDeg, s.result));
        }
        TunerWeb.shotsCsv = csv.toString();
        try (FileWriter w = new FileWriter(SHOTS_FILE)) {
            w.write(csv.toString());
        } catch (Exception e) {
            message = "could not save " + SHOTS_FILE + ": " + e.getMessage();
        }
    }

    void loadShots() {
        shots.clear();
        if (!SHOTS_FILE.exists()) return;
        try (BufferedReader in = new BufferedReader(new FileReader(SHOTS_FILE))) {
            in.readLine();
            String line;
            while ((line = in.readLine()) != null) {
                String[] v = line.split(",", -1);
                if (v.length < 7) continue;
                Shot s = new Shot();
                s.id = Integer.parseInt(v[0]);
                s.distance = Double.parseDouble(v[1]);
                s.target = Double.parseDouble(v[2]);
                s.speedAtShot = Double.parseDouble(v[3]);
                s.minSpeed = Double.parseDouble(v[4]);
                s.hoodDeg = Double.parseDouble(v[5]);
                s.result = v[6];
                shots.add(s);
            }
            saveShots();
        } catch (Exception e) {
            message = "could not read " + SHOTS_FILE + ": " + e.getMessage();
        }
    }

    double flywheelSpeed() {
        return flywheel == null ? 0 : flywheel.getVelocity();
    }

    Servo servoNamed(String name) {
        if (Names.HOOD.equals(name)) return need(hood, Names.HOOD).servo;
        if (Names.GATE.equals(name)) return need(gate, Names.GATE);
        if (Names.DEPOLLINATOR.equals(name)) return need(depollinator, Names.DEPOLLINATOR);
        throw new IllegalArgumentException("no servo " + name);
    }

    <T> T need(T device, String name) {
        if (device == null) throw new IllegalStateException("\"" + name + "\" is not in the robot config");
        return device;
    }

    DcMotorEx motor(String name) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) missing.add(name);
        return m;
    }

    Servo servo(String name) {
        Servo s = hardwareMap.tryGet(Servo.class, name);
        if (s == null) missing.add(name);
        return s;
    }

    static double num(Map<String, String> c, String key) {
        String v = c.get(key);
        if (v == null) throw new IllegalArgumentException(key + "= is missing");
        return Double.parseDouble(v);
    }

    static double clamp1(double v) {
        return Math.max(-1, Math.min(1, v));
    }

    static String n(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? "null" : String.format(Locale.US, "%.4f", v);
    }

    static String q(String s) {
        return "\"" + s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ") + "\"";
    }

    static String map(Map<String, String> m) {
        StringBuilder j = new StringBuilder("{");
        for (Map.Entry<String, String> e : m.entrySet()) {
            if (j.length() > 1) j.append(',');
            j.append(q(e.getKey())).append(':').append(q(e.getValue()));
        }
        return j.append('}').toString();
    }
}
