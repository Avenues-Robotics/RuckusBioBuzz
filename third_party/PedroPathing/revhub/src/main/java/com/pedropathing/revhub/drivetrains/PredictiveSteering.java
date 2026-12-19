package com.pedropathing.revhub.drivetrains;

public class PredictiveSteering {
    public double kpPerDeg = 0.012;
    public double ksPower = 0.065;
    public double ksBandDeg = 3.0;
    public double toleranceDeg = 1.0;
    public double horizonS = 0.045;
    public double modelDeadband = 0.04;
    public double modelDegPerSecPerPower = 2200.0;
    public double modelMaxDegPerSec = 550.0;
    public double leadS = 0.025;
    public double feedForward = 1.0;
    public double glitchDeg = 25.0;
    public double glitchS = 0.040;

    private final double[] outputTimes = new double[256];
    private final double[] outputs = new double[256];
    private int newest;
    private int count;
    private double lastGoodRad = Double.NaN;
    private double lastGoodS;

    public PredictiveSteering copy() {
        PredictiveSteering p = new PredictiveSteering();
        p.kpPerDeg = kpPerDeg;
        p.ksPower = ksPower;
        p.ksBandDeg = ksBandDeg;
        p.toleranceDeg = toleranceDeg;
        p.horizonS = horizonS;
        p.modelDeadband = modelDeadband;
        p.modelDegPerSecPerPower = modelDegPerSecPerPower;
        p.modelMaxDegPerSec = modelMaxDegPerSec;
        p.leadS = leadS;
        p.feedForward = feedForward;
        p.glitchDeg = glitchDeg;
        p.glitchS = glitchS;
        return p;
    }

    public double rejectGlitch(double nowS, double angleRad) {
        boolean jumped = !Double.isNaN(lastGoodRad)
                && Math.abs(wrapPi(angleRad - lastGoodRad)) > Math.toRadians(glitchDeg)
                && nowS - lastGoodS < glitchS;
        if (glitchDeg > 0 && jumped) {
            return lastGoodRad;
        }
        lastGoodRad = angleRad;
        lastGoodS = nowS;
        return angleRad;
    }

    public double predictedTravelRad(double nowS) {
        double travelDeg = 0;
        double segmentEnd = nowS;
        for (int k = 0; k < count; k++) {
            int i = (newest - k + outputs.length) % outputs.length;
            double segmentStart = Math.max(outputTimes[i], nowS - horizonS);
            if (segmentEnd > segmentStart) {
                travelDeg += modelSpeedDegPerSec(outputs[i]) * (segmentEnd - segmentStart);
            }
            segmentEnd = outputTimes[i];
            if (outputTimes[i] <= nowS - horizonS) {
                break;
            }
        }
        return Math.toRadians(travelDeg);
    }

    public double output(double errorRad) {
        double errorDeg = Math.toDegrees(errorRad);
        if (Math.abs(errorDeg) <= toleranceDeg) {
            return 0;
        }
        return kpPerDeg * errorDeg + ksPower * Math.tanh(errorDeg / ksBandDeg);
    }

    public double feedForward(double demandRateRadS) {
        if (demandRateRadS == 0) {
            return 0;
        }
        double speedDeg = Math.abs(Math.toDegrees(demandRateRadS));
        return feedForward * Math.signum(demandRateRadS) * (modelDeadband + speedDeg / modelDegPerSecPerPower);
    }

    public void record(double nowS, double power) {
        newest = (newest + 1) % outputs.length;
        outputTimes[newest] = nowS;
        outputs[newest] = power;
        if (count < outputs.length) {
            count++;
        }
    }

    private double modelSpeedDegPerSec(double power) {
        double above = Math.abs(power) - modelDeadband;
        if (above <= 0) {
            return 0;
        }
        return Math.signum(power) * Math.min(modelMaxDegPerSec, above * modelDegPerSecPerPower);
    }

    private static double wrapPi(double a) {
        a = (a + Math.PI) % (2 * Math.PI);
        if (a < 0) {
            a += 2 * Math.PI;
        }
        return a - Math.PI;
    }
}
