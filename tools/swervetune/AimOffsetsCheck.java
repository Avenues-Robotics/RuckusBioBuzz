// HOST CHECK for helpers/AimOffsets.java (no robot): the coach-perspective geometry of driver 2's d-pad.
// From the repo root (zsh):
//   O=$(mktemp -d); P=$O/src/org/firstinspires/ftc/teamcode; mkdir -p $P/helpers
//   cp tools/swervetune/AimOffsetsCheck.java $P/ && cp TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/{AimOffsets,Alliance,HivePosition}.java $P/helpers/
//   printf 'package org.firstinspires.ftc.teamcode;\npublic final class SystemConstants {\n public static class TeleOp { public static double AIM_STEP_IN = 1.0; public static double SPEED_STEP = 18; }\n public static class HivePosition { public static double RED_UP_X = 61, RED_UP_Y = 85, RED_DOWN_X = 56, RED_DOWN_Y = 40, BLUE_UP_X = 85, BLUE_UP_Y = 101.5, BLUE_DOWN_X = 90, BLUE_DOWN_Y = 53, HALF_Y = 71, HALF_Y_HYSTERESIS_IN = 4; }\n}\n' > $P/SystemConstants.java
//   J="/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin"
//   "$J/javac" -nowarn -d $O/out -sourcepath "$O/src:$PWD/third_party/PedroPathing/core/src/main/java" $P/AimOffsetsCheck.java && "$J/java" -cp $O/out org.firstinspires.ftc.teamcode.AimOffsetsCheck
// (The stub SystemConstants carries only the fields AimOffsets / HivePosition read - the real one needs the
// dashboard jars. Keep its HivePosition values equal to SystemConstants.HivePosition.)
package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.helpers.AimOffsets;
import org.firstinspires.ftc.teamcode.helpers.Alliance;
import org.firstinspires.ftc.teamcode.helpers.HivePosition;

public final class AimOffsetsCheck {
    static int fails;

    static void check(boolean ok, String what) {
        if (!ok) {
            fails++;
            System.out.println("FAIL " + what);
        }
    }

    public static void main(String[] a) {
        // 1. Every robot position, both alliances: a RIGHT press is perpendicular to the shot line and never has a
        //    component toward the coach's LEFT (red's right is -y: drivers at x = 0 facing +x; blue's is +y).
        int n = 0, degenerate = 0;
        for (Alliance al : Alliance.values()) {
            double[] coach = al == Alliance.RED ? new double[] {0, -1} : new double[] {0, 1};
            for (double x = 2; x < 141; x += 3) {
                for (double y = 2; y < 141; y += 3) {
                    Pose robot = new Pose(x, y, 0);
                    Pose hive = HivePosition.target(robot, al);
                    double[] r = AimOffsets.coachRight(robot, hive, al);
                    double dx = hive.x() - x, dy = hive.y() - y, d = Math.hypot(dx, dy);
                    check(Math.abs(Math.hypot(r[0], r[1]) - 1) < 1e-9, "unit " + al + " " + x + "," + y);
                    check(d < 1e-9 || Math.abs((r[0] * dx + r[1] * dy) / d) < 1e-9, "perpendicular " + al + " " + x + "," + y);
                    double toward = r[0] * coach[0] + r[1] * coach[1];
                    check(toward > -1e-9, "toward coach's right " + al + " " + x + "," + y + " -> " + toward);
                    if (toward < 0.2) degenerate++;
                    n++;
                }
            }
        }
        System.out.println(n + " positions (both alliances): perpendicular + toward the coach's right; " + degenerate
                + " nearly level with the hive in x (the shot runs along y, so the coach sees a sideways miss as near/far)");

        // 2. Worked examples, by hand. Red hives x 58, y 52 / 90.
        double[] r = AimOffsets.coachRight(new Pose(30, 52, 0), new Pose(58, 52), Alliance.RED);   // red, own side, shooting +x
        check(Math.abs(r[0]) < 1e-9 && Math.abs(r[1] + 1) < 1e-9, "red near side: right = -y, got " + r[0] + "," + r[1]);
        r = AimOffsets.coachRight(new Pose(100, 52, 0), new Pose(58, 52), Alliance.RED);           // red, far side, shooting -x
        check(Math.abs(r[0]) < 1e-9 && Math.abs(r[1] + 1) < 1e-9, "red far side: still -y (shot's LEFT), got " + r[0] + "," + r[1]);
        r = AimOffsets.coachRight(new Pose(120, 90, 0), new Pose(84, 90), Alliance.BLUE);          // blue, own side, shooting -x
        check(Math.abs(r[0]) < 1e-9 && Math.abs(r[1] - 1) < 1e-9, "blue near side: right = +y, got " + r[0] + "," + r[1]);

        // 3. Accumulation is a fixed field vector judged from the LAST SHOT (not where the robot is now): two RIGHT
        //    presses from a red shot at (30, 52) = 2 x AIM_STEP_IN along coachRight from THAT pose to its hive
        //    (expected values follow the stub's hive points - since 2026-12-04 no longer hand-picked to be axis-aligned).
        Pose shot = new Pose(30, 52, 0);
        double[] rs = AimOffsets.coachRight(shot, HivePosition.target(shot, Alliance.RED), Alliance.RED);
        double st = SystemConstants.TeleOp.AIM_STEP_IN;
        AimOffsets o = new AimOffsets();
        o.nudgeLateral(1, shot, new Pose(100, 100, 0), Alliance.RED);
        o.nudgeLateral(1, shot, new Pose(100, 100, 0), Alliance.RED);
        check(Math.abs(o.goalDx() - 2 * st * rs[0]) < 1e-9 && Math.abs(o.goalDy() - 2 * st * rs[1]) < 1e-9
                && o.lateralClicks() == 2 && rs[1] < 0,
                "2 RIGHT from the last shot = 2 x " + rs[0] + "," + rs[1] + ", got " + o.goalDx() + "," + o.goalDy());
        o.nudgeLateral(-1, null, shot, Alliance.RED);   // no shot yet: judged from where the robot is
        check(Math.abs(o.goalDx() - st * rs[0]) < 1e-9 && Math.abs(o.goalDy() - st * rs[1]) < 1e-9
                && o.lateralClicks() == 1, "1 LEFT back to 1 x right, got " + o.goalDx() + "," + o.goalDy());
        o.nudgeSpeed(1);
        o.nudgeSpeed(1);
        o.nudgeSpeed(-1);
        check(Math.abs(o.speedOffset() - SystemConstants.TeleOp.SPEED_STEP) < 1e-9 && o.speedClicks() == 1,
                "speed +2 -1 steps = +1 x SPEED_STEP, got " + o.speedOffset());
        o.reset();
        check(o.goalDx() == 0 && o.goalDy() == 0 && o.speedOffset() == 0, "reset");

        System.out.println(fails == 0 ? "PASS" : fails + " FAILED");
        System.exit(fails == 0 ? 0 : 1);
    }
}
