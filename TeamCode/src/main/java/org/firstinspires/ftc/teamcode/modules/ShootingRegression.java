package org.firstinspires.ftc.teamcode.modules;

import org.firstinspires.ftc.teamcode.systems.Turret;
public class ShootingRegression {
    public static double[] POLLEN_COEFFS = {983.967, 7.52312, -0.0584912};
    public static double[] POLLEN_RANGE = {30.8, 60.4};

    private final Turret aiming;

    public ShootingRegression(Turret aiming) {
        this.aiming = aiming;
    }

    public double shooterspeedpollen() {
        return evaluate(POLLEN_COEFFS, POLLEN_RANGE, pollenDistance());
    }

    public double pollenDistance() {
        return aiming.aimPollen().distance;
    }

    public static double evaluate(double[] coeffs, double[] range, double distance) {
        double d = distance;
        if (range != null && range.length == 2) {
            d = Math.max(Math.min(range[0], range[1]), Math.min(Math.max(range[0], range[1]), d));
        }
        double v = 0;
        for (int i = coeffs.length - 1; i >= 0; i--) {
            v = v * d + coeffs[i];
        }
        return Math.max(0,v);
    }
}
