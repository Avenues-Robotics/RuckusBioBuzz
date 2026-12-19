package org.firstinspires.ftc.teamcode.diagnostics.podlab;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.PredictiveSteering;
import com.qualcomm.hardware.lynx.LynxAnalogInputController;
import com.qualcomm.hardware.lynx.LynxDcMotorController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

@TeleOp(name = "Pod Lab", group = "Diagnostics")
public class PodLab extends OpMode {
    static volatile String stateJson = "{\"running\":false}";
    static final ConcurrentLinkedQueue<Map<String, String>> commands = new ConcurrentLinkedQueue<>();
    static volatile Recorder lastRecorder;

    static final int IDLE = 0;
    static final int POWER = 1;
    static final int HOLD = 2;

    LynxModule hub;
    LynxServoController servoController;
    LynxAnalogInputController analogController;
    CRServoImplEx servo;
    AnalogInput[] analog = new AnalogInput[4];
    String hubInfo = "";

    final Map<String, Double> p = new HashMap<>();

    int mode = IDLE;
    double powerCmd;
    long powerUntilNs;
    double targetDeg;
    double lastWritten = Double.NaN;
    double out;

    double angleDeg;
    double rawV;
    double velDegS;
    double lastAngleForVel = Double.NaN;
    long lastAngleChangeNs;
    double lastDistinctV = Double.NaN;
    long analogChanges;
    final double[] histT = new double[64];
    final double[] histA = new double[64];
    int histN;
    int histHead;
    double unwrapped;
    double prevWrapped = Double.NaN;

    double[] seqTargets;
    double[] seqPowers;
    int seqIndex;
    long seqNextNs;
    long seqDwellNs;
    boolean seqIsPower;

    double minV = 99;
    double maxV = -99;
    final double[] chMin = {99, 99, 99, 99};
    final double[] chMax = {-99, -99, -99, -99};
    final double[] chLast = new double[4];

    Recorder rec = new Recorder(30000);
    long startNs;
    long lastNs;
    double dtEma = 0.01;
    long loops;
    long lastPublishNs;
    double appliedFrameUs = -1;
    double appliedLowUs = -1;
    double appliedHighUs = -1;
    boolean appliedBulk;
    String message = "";

    @Override
    public void init() {
        defaults();
        for (LynxModule m : hardwareMap.getAll(LynxModule.class)) {
            if (hub == null || m.isParent()) hub = m;
        }
        servoController = pick(hardwareMap.getAll(LynxServoController.class));
        analogController = pick(hardwareMap.getAll(LynxAnalogInputController.class));
        hubInfo = "modules=" + hardwareMap.getAll(LynxModule.class).size()
                + " servoCtl=" + hardwareMap.getNamesOf(servoController)
                + " analogCtl=" + hardwareMap.getNamesOf(analogController)
                + " hubAddr=" + hub.getModuleAddress() + " parent=" + hub.isParent();
        servo = new CRServoImplEx(servoController, (int) get("servoPort"), DcMotorSimple.Direction.FORWARD,
                ServoConfigurationType.getStandardServoType());
        for (int i = 0; i < 4; i++) analog[i] = new AnalogInput(analogController, i);
        applyBulk();
        applyPwm();
        servo.setPower(0);
        lastWritten = 0;
        startNs = System.nanoTime();
        lastNs = startNs;
        lastRecorder = rec;
        telemetry.addData("PodLab", "http://192.168.43.1:8080/podlab");
        telemetry.addData("hub", hubInfo);
    }

    private <T> T pick(List<T> list) {
        for (T t : list) {
            for (String n : hardwareMap.getNamesOf((com.qualcomm.robotcore.hardware.HardwareDevice) t)) {
                if (n.toLowerCase(Locale.US).contains("control")) return t;
            }
        }
        return list.get(0);
    }

    private void defaults() {
        p.put("servoPort", 0.0);
        p.put("channel", 1.0);
        p.put("frameUs", 5000.0);
        p.put("lowUs", 500.0);
        p.put("highUs", 2500.0);
        p.put("bulk", 1.0);
        p.put("vMin", 0.0);
        p.put("vMax", 3.26);
        p.put("reversed", 1.0);
        p.put("servoReversed", 0.0);
        p.put("ctl", 0.0);
        p.put("kp", 0.012);
        p.put("kd", 0.0);
        p.put("ks", 0.065);
        p.put("ksBand", 3.0);
        p.put("tol", 1.0);
        p.put("maxPower", 1.0);
        p.put("flip", 1.0);
        p.put("vMaxDegS", 600.0);
        p.put("aDec", 4000.0);
        p.put("db", 0.05);
        p.put("slope", 0.001);
        p.put("kvp", 0.001);
        p.put("velWinMs", 15.0);
        p.put("loopMs", 0.0);
        p.put("writeEps", 0.0005);
        p.put("holdZero", 1.0);
        p.put("powerMs", 3000.0);
        p.put("readAll", 1.0);
        p.put("velMode", 0.0);
        p.put("coax", 0.0);
        p.put("coaxPred", 1.0);
        p.put("sched", 0.0);
        p.put("schedRate", 30.0);
        p.put("predS", 0.0);
        p.put("kpS", 0.0065);
        p.put("kdS", 0.00015);
        p.put("ksS", 0.046);
        p.put("ksBandS", 1.7);
        p.put("tolS", 1.1);
        p.put("velWinS", 9.0);
        p.put("bbBand", 8.0);
        p.put("bbPower", 0.6);
        p.put("bbCoastMs", 10.0);
        p.put("glitchDeg", 25.0);
        p.put("glitchMs", 40.0);
        p.put("rateTau", 30.0);
        p.put("rateJump", 15.0);
        p.put("rateStaleMs", 60.0);
        p.put("tLead", 25.0);
        p.put("ffV", 1.0);
        p.put("staleMs", 30.0);
        p.put("td", 0.0);
        p.put("pred", 1.0);
        p.put("tdPred", 45.0);
        p.put("mGain", 2200.0);
        p.put("mDb", 0.04);
        p.put("mSat", 550.0);
    }

    double get(String k) {
        Double v = p.get(k);
        return v == null ? 0 : v;
    }

    private void applyBulk() {
        boolean bulk = get("bulk") != 0;
        hub.setBulkCachingMode(bulk ? LynxModule.BulkCachingMode.MANUAL : LynxModule.BulkCachingMode.OFF);
        appliedBulk = bulk;
    }

    private void applyPwm() {
        double f = get("frameUs");
        double lo = get("lowUs");
        double hi = get("highUs");
        if (f == appliedFrameUs && lo == appliedLowUs && hi == appliedHighUs) return;
        servo.setPwmRange(new PwmControl.PwmRange(lo, hi, f));
        servo.setPwmEnable();
        appliedFrameUs = f;
        appliedLowUs = lo;
        appliedHighUs = hi;
        lastWritten = Double.NaN;
    }

    @Override
    public void init_loop() {
        loopBody();
    }

    @Override
    public void start() {
        rec.clear();
    }

    @Override
    public void loop() {
        loopBody();
    }

    private void loopBody() {
        long now = System.nanoTime();
        double loopMs = get("loopMs");
        if (loopMs > 0) {
            while ((now - lastNs) / 1e6 < loopMs) {
                Thread.yield();
                now = System.nanoTime();
            }
        }
        double dt = (now - lastNs) / 1e9;
        lastNs = now;
        dtEma += 0.02 * (dt - dtEma);
        loops++;

        if (appliedBulk) hub.clearBulkCache();
        drainCommands(now);
        read(now);
        runSequence(now);
        if (!coaxStep()) {
            control(now);
            write();
        }
        logOut(now, out);
        rec.add((now - startNs) / 1e6, dt * 1e3, targetDeg, angleDeg, unwrapped, rawV, out, velDegS, mode, predDeg);
        if (now - lastPublishNs > 50_000_000L) {
            lastPublishNs = now;
            publish(now);
        }
    }

    private void read(long now) {
        int ch = (int) get("channel");
        boolean all = get("readAll") != 0;
        for (int i = 0; i < 4; i++) {
            if (!all && i != ch) continue;
            double v = analog[i].getVoltage();
            chLast[i] = v;
            if (v < chMin[i]) chMin[i] = v;
            if (v > chMax[i]) chMax[i] = v;
        }
        rawV = chLast[ch];
        if (rawV != lastDistinctV) {
            analogChanges++;
            lastDistinctV = rawV;
        }
        double span = get("vMax") - get("vMin");
        double frac = span == 0 ? 0 : (rawV - get("vMin")) / span;
        double a = frac * 360.0;
        if (get("reversed") != 0) a = 360.0 - a;
        a = wrap360(a);
        if (get("glitchDeg") > 0 && !Double.isNaN(lastGoodAngle)
                && Math.abs(wrap180(a - lastGoodAngle)) > get("glitchDeg")
                && (now - lastGoodNs) / 1e6 < get("glitchMs")) {
            if (rawV != lastGlitchV) {
                glitches++;
                lastGlitchV = rawV;
            }
            a = lastGoodAngle;
        } else {
            lastGoodAngle = a;
            lastGoodNs = now;
        }
        angleDeg = a;
        if (Double.isNaN(prevWrapped)) unwrapped = a;
        else unwrapped += wrap180(a - prevWrapped);
        prevWrapped = a;

        double t = now / 1e9;
        histHead = (histHead + 1) % histT.length;
        histT[histHead] = t;
        histA[histHead] = unwrapped;
        if (histN < histT.length) histN++;
        double win = (stepGains ? get("velWinS") : get("velWinMs")) / 1e3;
        int idx = histHead;
        for (int k = 1; k < histN; k++) {
            int j = (histHead - k + histT.length) % histT.length;
            idx = j;
            if (t - histT[j] >= win) break;
        }
        double span2 = t - histT[idx];
        double windowVel = span2 > 1e-4 ? (unwrapped - histA[idx]) / span2 : 0;
        if (get("velMode") == 0) {
            velDegS = windowVel;
            return;
        }
        if (rawV != lastVelV) {
            if (!Double.isNaN(lastVelV) && t - lastVelT > 1e-4) {
                velDegS = (unwrapped - lastVelUnw) / (t - lastVelT);
            }
            lastVelV = rawV;
            lastVelT = t;
            lastVelUnw = unwrapped;
        } else if ((t - lastVelT) * 1000 > get("staleMs")) {
            velDegS = 0;
        }
    }

    private void runSequence(long now) {
        if (seqTargets == null && seqPowers == null) return;
        if (now < seqNextNs) return;
        int n = seqIsPower ? seqPowers.length : seqTargets.length;
        if (seqIndex >= n) {
            seqTargets = null;
            seqPowers = null;
            if (seqIsPower) {
                mode = IDLE;
            }
            message = "sequence done";
            return;
        }
        if (seqIsPower) {
            mode = POWER;
            powerCmd = seqPowers[seqIndex];
            powerUntilNs = Long.MAX_VALUE;
        } else {
            mode = HOLD;
            targetDeg = seqTargets[seqIndex];
        }
        seqIndex++;
        seqNextNs = now + seqDwellNs;
    }

    private void control(long now) {
        if (mode != HOLD) {
            lastTgt = Double.NaN;
            tgtRate = 0;
        }
        if (mode == IDLE) {
            out = 0;
            return;
        }
        if (mode == POWER) {
            if (now > powerUntilNs) {
                mode = IDLE;
                out = 0;
                message = "power timed out";
                return;
            }
            out = powerCmd;
            return;
        }
        trackTargetRate(now);
        stepGains = get("sched") != 0 && Math.abs(tgtRate) < get("schedRate");
        String sfx = stepGains ? "S" : "";
        double used = angleDeg;
        if (get(stepGains ? "predS" : "pred") != 0) used = wrap360(angleDeg + predictedTravel(now));
        predDeg = used;
        double err = wrap180(targetDeg + tgtRate * get("tLead") / 1000.0 - used);
        if (get("flip") != 0 && Math.abs(err) > 90) err = wrap180(err + 180);
        double tol = get("tol" + sfx);
        double ctl = get("ctl");
        double o;
        if (ctl == 1) {
            double eEff = err - velDegS * get("td") / 1000.0;
            double remaining = Math.signum(eEff) == Math.signum(err) ? Math.max(0, Math.abs(eEff) - tol) : 0;
            double vDes = Math.signum(err) * Math.min(get("vMaxDegS"), Math.sqrt(2 * get("aDec") * remaining));
            double ff = vDes == 0 ? 0 : Math.signum(vDes) * (get("db") + Math.abs(vDes) * get("slope"));
            o = ff + get("kvp") * (vDes - velDegS) + get("kp") * err;
            if (Math.abs(err) <= tol && get("holdZero") != 0) o = 0;
        } else {
            o = get("kp" + sfx) * err - get("kd" + sfx) * velDegS;
            if (get("ksBand" + sfx) > 0) o += get("ks" + sfx) * Math.tanh(err / get("ksBand" + sfx));
            if (Math.abs(err) <= tol && get("holdZero") != 0) o = 0;
            if (ctl == 2) {
                double eEff = err - velDegS * get("bbCoastMs") / 1000.0;
                if (Math.abs(eEff) > get("bbBand") && Math.signum(eEff) == Math.signum(err)) {
                    o = Math.signum(err) * get("bbPower");
                }
            }
        }
        if (tgtRate != 0) o += get("ffV") * Math.signum(tgtRate) * (get("mDb") + Math.abs(tgtRate) / get("mGain"));
        double mp = get("maxPower");
        out = Math.max(-mp, Math.min(mp, o));
    }

    double tgtRate;
    boolean stepGains;
    double lastTgt = Double.NaN;
    long lastTgtNs;

    private void trackTargetRate(long now) {
        if (Double.isNaN(lastTgt)) {
            lastTgt = targetDeg;
            lastTgtNs = now;
            tgtRate = 0;
            return;
        }
        if (targetDeg != lastTgt) {
            double d = wrap180(targetDeg - lastTgt);
            double dt = (now - lastTgtNs) / 1e9;
            double inst = Math.abs(d) > get("rateJump") || dt > 0.1 ? 0 : d / dt;
            double a = dt / (get("rateTau") / 1000.0 + dt);
            tgtRate += a * (inst - tgtRate);
            lastTgt = targetDeg;
            lastTgtNs = now;
        } else if ((now - lastTgtNs) / 1e6 > get("rateStaleMs")) {
            tgtRate = 0;
        }
    }

    double predDeg;
    double lastGoodAngle = Double.NaN;
    long lastGoodNs;
    double lastGlitchV = Double.NaN;
    long glitches;
    double lastVelV = Double.NaN;
    double lastVelT;
    double lastVelUnw;
    final double[] outT = new double[256];
    final double[] outV = new double[256];
    int outHead;
    int outN;

    private double modelVel(double power) {
        double a = Math.abs(power) - get("mDb");
        if (a <= 0) return 0;
        return Math.signum(power) * Math.min(get("mSat"), a * get("mGain"));
    }

    private double predictedTravel(long now) {
        double t = now / 1e9;
        double horizon = get("tdPred") / 1000.0;
        double travel = 0;
        double later = t;
        for (int k = 0; k < outN; k++) {
            int j = (outHead - k + outT.length) % outT.length;
            double start = Math.max(outT[j], t - horizon);
            if (later > start) travel += modelVel(outV[j]) * (later - start);
            later = outT[j];
            if (outT[j] <= t - horizon) break;
        }
        return travel;
    }

    private void logOut(long now, double value) {
        outHead = (outHead + 1) % outT.length;
        outT[outHead] = now / 1e9;
        outV[outHead] = value;
        if (outN < outT.length) outN++;
    }

    CoaxialPod coaxPod;
    double coaxBuiltPred = -1;

    private CoaxialPod coaxialPod() {
        if (coaxPod != null && coaxBuiltPred == get("coaxPred")) return coaxPod;
        LynxDcMotorController motors = pick(hardwareMap.getAll(LynxDcMotorController.class));
        DcMotorImplEx motor = new DcMotorImplEx(motors, 0);
        CRServoImplEx podServo = new CRServoImplEx(servoController, (int) get("servoPort"), DcMotorSimple.Direction.FORWARD,
                ServoConfigurationType.getStandardServoType());
        CoaxialPod pod = new CoaxialPod(motor, podServo, analog[(int) get("channel")], new CoaxialPodConfig(c -> {
            c.name.set("podlab");
            c.turnController.set(new PIDFController(
                    new PIDFCoefficients(Constants.turnKPPerPod[0], 0, Constants.turnKDPerPod[0], 0)));
            c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
            c.servoDirection.set(DcMotorSimple.Direction.REVERSE);
            c.angleOffsetRad.set(0.0);
            c.podOffset.set(Vector2D.cartesian(0, 0));
            c.analogMinVoltage.set(get("vMin"));
            c.analogMaxVoltage.set(get("vMax"));
            c.encoderReversed.set(false);
            c.motorCachingThreshold.set(0.05);
            c.servoCachingThreshold.set(Constants.turnServoCaching);
        }));
        Constants.applySteeringStatics();
        pod.setStaticFriction(Constants.turnKSPerPod[0], Math.toRadians(Constants.turnKSBandDegPerPod[0]));
        pod.setPulsedApproach(true, Math.toRadians(Constants.pulseBandDeg),
                Math.toRadians(Constants.pulseToleranceDeg), Constants.pulsePower, Constants.pulseSeconds,
                Math.toRadians(Constants.pulseStationaryDegPerSec), Constants.pulseCoastSeconds);
        if (get("coaxPred") != 0) pod.setPredictiveSteering(new PredictiveSteering());
        coaxPod = pod;
        coaxBuiltPred = get("coaxPred");
        return pod;
    }

    private boolean coaxStep() {
        if (get("coax") == 0 || mode != HOLD) return false;
        CoaxialPod pod = coaxialPod();
        pod.move(Math.toRadians(targetDeg) + Math.PI / 2.0, 0, false);
        out = -pod.getLastTurnPower();
        predDeg = Double.NaN;
        lastWritten = Double.NaN;
        return true;
    }

    private void write() {
        double w = get("servoReversed") != 0 ? -out : out;
        if (Double.isNaN(lastWritten) || Math.abs(w - lastWritten) > get("writeEps") || (w == 0 && lastWritten != 0)) {
            servo.setPower(w);
            lastWritten = w;
        }
    }

    private void drainCommands(long now) {
        Map<String, String> c;
        while ((c = commands.poll()) != null) {
            try {
                handle(c, now);
            } catch (RuntimeException e) {
                message = "error: " + e;
            }
        }
    }

    private void handle(Map<String, String> c, long now) {
        String cmd = c.get("c");
        if (cmd == null) return;
        switch (cmd) {
            case "idle":
                mode = IDLE;
                seqTargets = null;
                seqPowers = null;
                message = "idle";
                break;
            case "power":
                seqTargets = null;
                seqPowers = null;
                mode = POWER;
                powerCmd = Double.parseDouble(c.get("v"));
                double ms = c.containsKey("ms") ? Double.parseDouble(c.get("ms")) : get("powerMs");
                powerUntilNs = now + (long) (ms * 1e6);
                message = "power " + powerCmd;
                break;
            case "target":
                seqTargets = null;
                seqPowers = null;
                mode = HOLD;
                targetDeg = wrap360(Double.parseDouble(c.get("v")));
                message = "target " + targetDeg;
                break;
            case "seq":
            case "pseq":
                seqIsPower = cmd.equals("pseq");
                String[] parts = c.get("v").split(",");
                double[] vals = new double[parts.length];
                for (int i = 0; i < parts.length; i++) vals[i] = Double.parseDouble(parts[i].trim());
                if (seqIsPower) {
                    seqPowers = vals;
                    seqTargets = null;
                } else {
                    seqTargets = vals;
                    seqPowers = null;
                }
                seqIndex = 0;
                seqNextNs = now;
                seqDwellNs = (long) (Double.parseDouble(c.get("dwell")) * 1e6);
                message = cmd + " " + vals.length;
                break;
            case "set":
                for (Map.Entry<String, String> e : c.entrySet()) {
                    if (e.getKey().equals("c")) continue;
                    if (!p.containsKey(e.getKey())) throw new IllegalArgumentException("unknown " + e.getKey());
                    p.put(e.getKey(), Double.parseDouble(e.getValue()));
                }
                applyPwm();
                if ((get("bulk") != 0) != appliedBulk) applyBulk();
                message = "set " + c;
                break;
            case "rec":
                rec.clear();
                message = "recording";
                break;
            case "resetMinMax":
                for (int i = 0; i < 4; i++) {
                    chMin[i] = 99;
                    chMax[i] = -99;
                }
                message = "minmax reset";
                break;
            default:
                message = "unknown command " + cmd;
        }
    }

    private void publish(long now) {
        StringBuilder sb = new StringBuilder(1024);
        sb.append("{\"running\":true,\"t\":").append(fmt((now - startNs) / 1e9))
                .append(",\"mode\":").append(mode)
                .append(",\"seqActive\":").append(seqTargets != null || seqPowers != null)
                .append(",\"target\":").append(fmt(targetDeg))
                .append(",\"angle\":").append(fmt(angleDeg))
                .append(",\"unwrapped\":").append(fmt(unwrapped))
                .append(",\"vel\":").append(fmt(velDegS))
                .append(",\"out\":").append(fmt(out))
                .append(",\"loopHz\":").append(fmt(1.0 / dtEma))
                .append(",\"loops\":").append(loops)
                .append(",\"analogChanges\":").append(analogChanges)
                .append(",\"glitches\":").append(glitches)
                .append(",\"recN\":").append(rec.size())
                .append(",\"volts\":").append(fmt(hubVolts()))
                .append(",\"hub\":\"").append(hubInfo).append('"')
                .append(",\"message\":\"").append(message.replace("\"", "'")).append('"')
                .append(",\"ch\":[");
        for (int i = 0; i < 4; i++) {
            if (i > 0) sb.append(',');
            sb.append("{\"v\":").append(fmt(chLast[i])).append(",\"min\":").append(fmt(chMin[i]))
                    .append(",\"max\":").append(fmt(chMax[i])).append('}');
        }
        sb.append("],\"p\":{");
        boolean first = true;
        for (Map.Entry<String, Double> e : p.entrySet()) {
            if (!first) sb.append(',');
            first = false;
            sb.append('"').append(e.getKey()).append("\":").append(fmt(e.getValue()));
        }
        sb.append("}}");
        stateJson = sb.toString();
        telemetry.addData("angle", fmt(angleDeg));
        telemetry.addData("ch V", fmt(chLast[0]) + " " + fmt(chLast[1]) + " " + fmt(chLast[2]) + " " + fmt(chLast[3]));
        telemetry.addData("loop Hz", fmt(1.0 / dtEma));
        telemetry.addData("msg", message);
        telemetry.update();
    }

    double volts = Double.NaN;
    long voltsNs;

    private double hubVolts() {
        long now = System.nanoTime();
        if (now - voltsNs > 1_000_000_000L) {
            voltsNs = now;
            try {
                volts = hardwareMap.voltageSensor.iterator().next().getVoltage();
            } catch (RuntimeException e) {
                volts = Double.NaN;
            }
        }
        return volts;
    }

    @Override
    public void stop() {
        servo.setPower(0);
        stateJson = "{\"running\":false}";
        commands.clear();
    }

    static double wrap360(double a) {
        a %= 360.0;
        return a < 0 ? a + 360.0 : a;
    }

    static double wrap180(double a) {
        a = wrap360(a + 180.0) - 180.0;
        return a;
    }

    static String fmt(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "null";
        return String.valueOf(Math.round(v * 10000.0) / 10000.0);
    }

    static final class Recorder {
        final int cap;
        final float[][] cols;
        int n;

        Recorder(int cap) {
            this.cap = cap;
            cols = new float[10][cap];
        }

        synchronized void clear() {
            n = 0;
        }

        synchronized int size() {
            return n;
        }

        synchronized void add(double t, double dt, double tgt, double ang, double unw, double v, double out, double vel, int mode, double pred) {
            if (n >= cap) return;
            cols[0][n] = (float) t;
            cols[1][n] = (float) dt;
            cols[2][n] = (float) tgt;
            cols[3][n] = (float) ang;
            cols[4][n] = (float) unw;
            cols[5][n] = (float) v;
            cols[6][n] = (float) out;
            cols[7][n] = (float) vel;
            cols[8][n] = mode;
            cols[9][n] = (float) pred;
            n++;
        }

        synchronized String csv() {
            StringBuilder sb = new StringBuilder(n * 64 + 64);
            sb.append("t_ms,dt_ms,tgt,ang,unw,v,out,vel,mode,pred\n");
            for (int i = 0; i < n; i++) {
                for (int c = 0; c < 10; c++) {
                    if (c > 0) sb.append(',');
                    sb.append(cols[c][i]);
                }
                sb.append('\n');
            }
            return sb.toString();
        }
    }
}
