// HOST CHECK for modules/HoodRegression.java (no robot). From the repo root:
//   O=$(mktemp -d); javac -d $O TeamCode/src/main/java/org/firstinspires/ftc/teamcode/modules/HoodRegression.java tools/mechtune/HoodRegressionCheck.java && java -cp $O HoodRegressionCheck
// Expect: ALL PASS (15 checks).
import org.firstinspires.ftc.teamcode.modules.HoodRegression;
public class HoodRegressionCheck {
  static int fails = 0;
  static void eq(String what, double got, double want) { boolean ok = Math.abs(got - want) < 1e-9; if (!ok) fails++; System.out.printf("%s %-42s got %.4f want %.4f%n", ok ? "ok  " : "FAIL", what, got, want); }
  static void is(String what, boolean got, boolean want) { if (got != want) fails++; System.out.printf("%s %-42s got %s%n", got == want ? "ok  " : "FAIL", what, got); }
  public static void main(String[] a) {
    is("empty table: cannot shoot", HoodRegression.canShoot(80, 1500), false);
    HoodRegression.TABLE = new double[][]{
      {120, 1700, 70, 1800, 66, 1600, 75},
      {60, 1400, 80, 1500, 76, 1300, 85},
    };
    eq("row 60, exact pair 1500", HoodRegression.hood(60, 1500), 76);
    eq("row 60, exact pair 1300", HoodRegression.hood(60, 1300), 85);
    eq("row 60, between 1400 and 1500", HoodRegression.hood(60, 1450), 78);
    eq("row 120, exact 1600 (unsorted input)", HoodRegression.hood(120, 1600), 75);
    eq("target speed 60 = top pair", HoodRegression.targetSpeed(60), 1500);
    eq("target speed 90 = halfway", HoodRegression.targetSpeed(90), 1650);
    eq("lowest speed 90", HoodRegression.lowestSpeed(90), 1450);
    eq("hood at 90 in, 1550 (avg of rows)", HoodRegression.hood(90, 1550), (rowAt(60,1550) + rowAt(120,1550)) / 2);
    eq("hood clamps at 90 deg", HoodRegression.hood(60, 900), 90);
    eq("beyond far row uses far row", HoodRegression.hood(140, 1700), 70);
    is("canShoot 90 in at 1600", HoodRegression.canShoot(90, 1600), true);
    is("canShoot 90 in at 1400 (too slow)", HoodRegression.canShoot(90, 1400), false);
    is("canShoot 130 in (past table)", HoodRegression.canShoot(130, 1750), false);
    is("canShoot 122 in (inside margin)", HoodRegression.canShoot(122, 1750), true);
    System.out.println(fails == 0 ? "ALL PASS" : fails + " FAILED");
  }
  static double rowAt(double d, double s) { return d == 60 ? 76 + (s - 1500) * (76 - 80) / 100.0 : 75 + (s - 1600) * (70 - 75) / 100.0; }
}
