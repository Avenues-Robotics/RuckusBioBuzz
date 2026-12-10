package org.firstinspires.ftc.teamcode.diagnostics;

/**
 * DIAGNOSTIC ONLY. Keeps raw servo test OpModes off the turret servos' travel ends.
 *
 * <p>2026-11-14 (operator): the turret mechanism's limits are the Axon MAX+'s own travel ends, and
 * on the full 500-2500 us range the servo can overshoot an end, cross its encoder wrap and drive
 * through the mechanism (it has broken it). The shipped turret code clamps to
 * {@code SystemConstants.Turret.*_TURRET_MIN/MAX}; the bench OpModes that drive a servo by name
 * did not, and two of them defaulted to position 0.0. This applies the same limits to them.
 */
public final class TurretEndStop {
    /**
     * Closest any free / limit-finding command may get to a servo end. 0.003 (1 deg) still skipped
     * on 2026-11-14; 0.018 is the shipped pollen stop (see SystemConstants.Turret).
     */
    public static final double END = 0.018;

    private TurretEndStop() {
    }

    /**
     * 2026-12-10: the v2 turret is a motor (systems/Turret, since 2026-12-09); no servo turns a turret any
     * more, so nothing is clamped. Kept so the servo test OpModes still build; if a turret servo comes back,
     * restore the limits from git (39f0d947).
     */
    public static boolean isTurret(String servoName) {
        return false;
    }

    /** {@code p} unchanged: no turret servos on the v2 robot (see {@link #isTurret}). */
    public static double clamp(String servoName, double p) {
        return p;
    }

    /** For limit finding: anywhere on the servo's travel except the last {@link #END} at each end. */
    public static double free(double p) {
        return Math.max(END, Math.min(1 - END, p));
    }
}
