// HOST CHECK for modules/ShotSequence.java (no robot). From the repo root:
//   O=$(mktemp -d); javac -d $O TeamCode/src/main/java/org/firstinspires/ftc/teamcode/modules/ShotSequence.java tools/mechtune/ShotSequenceCheck.java && java -cp $O ShotSequenceCheck
// Expect: ALL PASS.
import org.firstinspires.ftc.teamcode.modules.ShotSequence;
import org.firstinspires.ftc.teamcode.modules.ShotSequence.Phase;

public class ShotSequenceCheck {
  static int fails = 0;
  static long t;                       // fake clock, ns
  static final long MS = 1_000_000L;
  static void is(String what, Object got, Object want) { boolean ok = got.equals(want); if (!ok) fails++; System.out.printf("%s %-58s got %s%n", ok ? "ok  " : "FAIL", what, got); }
  static void near(String what, double got, double want) { boolean ok = Math.abs(got - want) < 1e-9; if (!ok) fails++; System.out.printf("%s %-58s got %.3f want %.3f%n", ok ? "ok  " : "FAIL", what, got, want); }
  // one 10 ms loop
  static void step(ShotSequence s, boolean pressed, boolean aimed, boolean ready, boolean seen, double corr, long frame) {
    t += 10 * MS; s.update(t, pressed, aimed, ready, seen, corr, frame);
  }

  public static void main(String[] a) {
    // 1. normal pull: aim -> look -> camera says +2 deg right -> trim -2 (turret + is left) -> settle -> fire
    ShotSequence s = new ShotSequence();
    t = 1_000 * MS;
    step(s, false, true, true, false, 0, 0);
    is("released: idle, gate shut", s.phase() + "/" + s.feeding(), "IDLE/false");
    step(s, true, false, true, false, 0, 0);
    is("pulled, turret not aimed: AIM, gate shut", s.phase() + "/" + s.feeding(), "AIM/false");
    step(s, true, true, true, true, 2.0, t - 50 * MS);
    is("aimed -> LOOK, gate still shut", s.phase() + "/" + s.feeding(), "LOOK/false");
    long look = t;
    step(s, true, true, true, true, 2.0, look - 5 * MS);
    is("frame older than the look is ignored", s.phase(), Phase.LOOK);
    step(s, true, true, true, true, 2.0, look + 3 * MS);
    is("fresh frame -> SETTLE, gate shut", s.phase() + "/" + s.feeding(), "SETTLE/false");
    near("trim = -correction", s.trimDeg(), -2.0);
    step(s, true, false, true, false, 0, 0);
    is("turret moving to the trim: still SETTLE, gate shut", s.phase() + "/" + s.feeding(), "SETTLE/false");
    step(s, true, true, true, false, 0, 0);
    is("settled -> FIRE, gate open + intakes", s.phase() + "/" + s.feeding(), "FIRE/true");
    is("camera used", s.cameraUsed(), true);
    step(s, true, true, true, true, 1.5, t);
    near("no second look while firing", s.trimDeg(), -2.0);

    // 2. not ready (flywheel dip) only closes after MIN_GATE_OPEN_S, reopens when ready
    step(s, true, true, false, false, 0, 0);
    is("not ready 20 ms after opening: stays open", s.feeding(), true);
    for (int i = 0; i < 30; i++) step(s, true, true, false, false, 0, 0);
    is("not ready past 0.3 s: gate shut", s.feeding(), false);
    step(s, true, true, true, false, 0, 0);
    is("ready again: reopens", s.feeding(), true);

    // 3. release resets everything
    step(s, false, true, true, false, 0, 0);
    is("released: idle, shut", s.phase() + "/" + s.feeding(), "IDLE/false");
    near("released: trim back to 0", s.trimDeg(), 0);

    // 4. no hive in view: waits CAMERA_WAIT_S, then fires on odometry
    s = new ShotSequence();
    step(s, true, true, true, false, 0, 0);
    is("aimed on the first loop -> LOOK", s.phase(), Phase.LOOK);
    for (int i = 0; i < 30; i++) step(s, true, true, true, false, 0, 0);
    is("0.30 s no hive: still LOOK, shut", s.phase() + "/" + s.feeding(), "LOOK/false");
    for (int i = 0; i < 6; i++) step(s, true, true, true, false, 0, 0);
    is("past 0.35 s: FIRE on odometry", s.phase() + "/" + s.feeding(), "FIRE/true");
    is("camera not used", s.cameraUsed(), false);
    near("no trim", s.trimDeg(), 0);

    // 5. camera off: straight to FIRE once aimed
    s = new ShotSequence(); s.useCamera = false;
    step(s, true, true, true, false, 0, 0);
    is("camera off: aimed -> FIRE at once", s.phase() + "/" + s.feeding(), "FIRE/true");

    // 6. trim is clamped
    s = new ShotSequence();
    step(s, true, true, true, false, 0, 0);
    step(s, true, true, true, true, -20, t);
    near("trim clamped to +8 (camera -20 = 20 left)", s.trimDeg(), 8);

    // 7. ready but not yet aimed never opens the gate
    s = new ShotSequence();
    for (int i = 0; i < 100; i++) step(s, true, false, true, true, 0, t);
    is("1 s held, turret never aimed: gate never opened", s.feeding(), false);

    System.out.println(fails == 0 ? "ALL PASS" : fails + " FAILED");
    if (fails > 0) System.exit(1);
  }
}
