import pathlib
import sys

src = pathlib.Path("third_party/PedroPathing/core/src/main/java/com/pedropathing/algorithm/Foresight.java")
out = pathlib.Path(sys.argv[1]) / "com/pedropathing/algorithm/Foresight.java"
t = src.read_text(encoding="utf-8").replace("\r\n", "\n")


def rep(a, b):
    global t
    assert t.count(a) == 1, a
    t = t.replace(a, b)


i = t.index("{", t.index("public class Foresight"))
t = t[:i + 1] + """
    public static boolean LATCH = Boolean.getBoolean("fix.latch");
    public static double CENTRIPETAL = Double.parseDouble(System.getProperty("fix.centripetal", "0"));
    public static boolean CURRENT = Boolean.getBoolean("fix.current");
    private boolean brakeLatched;
""" + t[i + 1:]
rep("""        isBraking = velocityToBrakeInTime <= 0 || projectedRemainingDist <= 0;
""", """        isBraking = velocityToBrakeInTime <= 0 || projectedRemainingDist <= 0;
        if (LATCH && pathTracker.remainingPaths() <= 1) {
            if (isBraking) brakeLatched = true;
            isBraking = isBraking || brakeLatched;
        }
""")
rep("""                translationalCorrection(projectedPose, projectedTargetPos, projectedNormal);""",
    """                CURRENT ? translationalCorrection(state.pose(), closestPose.toVector2D(), closestNormal)
                        : translationalCorrection(projectedPose, projectedTargetPos, projectedNormal);""")
rep("""        DrivePowers drivePowers = allocator.allocatePowers(
                drivetrain,
                state,
                Vector2D.zero(),""", """        Vector2D centripetal = Vector2D.zero();
        if (CENTRIPETAL > 0) {
            double t2 = Math.min(1.0, closestT + 0.01);
            double t1 = Math.max(0.0, t2 - 0.02);
            double ds = curve.get(t2).minus(curve.get(t1)).magnitude();
            if (ds > 1e-6) {
                Vector2D dT = curve.tangent(t2).minus(curve.tangent(t1)).div(ds);
                double v = state.velocity().toVector2D().magnitude();
                centripetal = dT.times(v * v * CENTRIPETAL);
            }
        }
        DrivePowers drivePowers = allocator.allocatePowers(
                drivetrain,
                state,
                centripetal,""")
rep("""        tracker = null;
        isBraking = false;
        config""", """        tracker = null;
        isBraking = false;
        brakeLatched = false;
        config""")
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(t, encoding="utf-8")
print(out)
