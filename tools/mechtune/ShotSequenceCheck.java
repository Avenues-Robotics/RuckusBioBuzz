import org.firstinspires.ftc.teamcode.modules.ShotSequence;
import org.firstinspires.ftc.teamcode.modules.ShotSequence.Phase;

public class ShotSequenceCheck {
    private static final long MS = 1_000_000L;
    private static final long LOOP = 10 * MS;

    private static int failures = 0;
    private static long now = 1_000 * MS;

    public static void main(String[] args) {
        normalPullUsesTheCameraThenFires();
        gateStaysOpenAtLeastTheMinimumTime();
        releasingResetsEverything();
        noHiveInViewFiresOnOdometry();
        cameraOffFiresAsSoonAsAimed();
        trimIsClamped();
        gateNeverOpensUntilAimed();

        if (failures == 0) {
            System.out.println("ALL PASS");
        } else {
            System.out.println(failures + " FAILED");
            System.exit(1);
        }
    }

    private static void normalPullUsesTheCameraThenFires() {
        ShotSequence shot = new ShotSequence();

        released(shot);
        expectPhase("released", shot, Phase.IDLE);
        expectGate("released", shot, false);

        held(shot, false, true);
        expectPhase("held, turret not aimed", shot, Phase.AIM);
        expectGate("held, turret not aimed", shot, false);

        held(shot, true, true);
        expectPhase("turret aimed", shot, Phase.LOOK);
        expectGate("turret aimed", shot, false);
        long lookStarted = now;

        heldWithHive(shot, 2.0, lookStarted - 5 * MS);
        expectPhase("frame from before the look is ignored", shot, Phase.LOOK);

        heldWithHive(shot, 2.0, lookStarted + 3 * MS);
        expectPhase("fresh frame", shot, Phase.SETTLE);
        expectGate("fresh frame", shot, false);
        expectNumber("2 deg right becomes 2 deg left trim", shot.trimDeg(), -2.0);

        held(shot, false, true);
        expectPhase("turret moving to the trim", shot, Phase.SETTLE);
        expectGate("turret moving to the trim", shot, false);

        held(shot, true, true);
        expectPhase("turret settled", shot, Phase.FIRE);
        expectGate("turret settled", shot, true);
        expectTrue("camera was used", shot.cameraUsed());

        heldWithHive(shot, 1.5, now + LOOP);
        expectNumber("no second camera look while firing", shot.trimDeg(), -2.0);
    }

    private static void gateStaysOpenAtLeastTheMinimumTime() {
        ShotSequence shot = firingSequence();

        held(shot, true, false);
        expectGate("not ready right after opening", shot, true);

        for (int i = 0; i < 30; i++) {
            held(shot, true, false);
        }
        expectGate("not ready after 0.3 s", shot, false);

        held(shot, true, true);
        expectGate("ready again", shot, true);
    }

    private static void releasingResetsEverything() {
        ShotSequence shot = firingSequence();

        released(shot);
        expectPhase("released while firing", shot, Phase.IDLE);
        expectGate("released while firing", shot, false);
        expectNumber("trim back to zero", shot.trimDeg(), 0);
    }

    private static void noHiveInViewFiresOnOdometry() {
        ShotSequence shot = new ShotSequence();

        held(shot, true, true);
        expectPhase("aimed on the first loop", shot, Phase.LOOK);

        for (int i = 0; i < 30; i++) {
            held(shot, true, true);
        }
        expectPhase("0.30 s without a hive", shot, Phase.LOOK);
        expectGate("0.30 s without a hive", shot, false);

        for (int i = 0; i < 6; i++) {
            held(shot, true, true);
        }
        expectPhase("past 0.35 s without a hive", shot, Phase.FIRE);
        expectGate("past 0.35 s without a hive", shot, true);
        expectTrue("camera not used", !shot.cameraUsed());
        expectNumber("no trim", shot.trimDeg(), 0);
    }

    private static void cameraOffFiresAsSoonAsAimed() {
        ShotSequence shot = new ShotSequence();
        shot.useCamera = false;

        held(shot, true, true);
        expectPhase("camera off, aimed", shot, Phase.FIRE);
        expectGate("camera off, aimed", shot, true);
    }

    private static void trimIsClamped() {
        ShotSequence shot = new ShotSequence();

        held(shot, true, true);
        heldWithHive(shot, -20, now + LOOP);
        expectNumber("20 deg left is clamped to 8", shot.trimDeg(), 8);
    }

    private static void gateNeverOpensUntilAimed() {
        ShotSequence shot = new ShotSequence();

        for (int i = 0; i < 100; i++) {
            step(shot, true, false, true, true, 0, now);
        }
        expectGate("held 1 s, turret never aimed", shot, false);
    }

    private static ShotSequence firingSequence() {
        ShotSequence shot = new ShotSequence();
        shot.useCamera = false;
        held(shot, true, true);
        return shot;
    }

    private static void released(ShotSequence shot) {
        step(shot, false, true, true, false, 0, 0);
    }

    private static void held(ShotSequence shot, boolean aimed, boolean ready) {
        step(shot, true, aimed, ready, false, 0, 0);
    }

    private static void heldWithHive(ShotSequence shot, double correctionRightDeg, long frameNanos) {
        step(shot, true, true, true, true, correctionRightDeg, frameNanos);
    }

    private static void step(
            ShotSequence shot,
            boolean triggerHeld,
            boolean aimed,
            boolean ready,
            boolean hiveSeen,
            double correctionRightDeg,
            long frameNanos
    ) {
        now += LOOP;
        shot.update(now, triggerHeld, aimed, ready, hiveSeen, correctionRightDeg, frameNanos);
    }

    private static void expectPhase(String what, ShotSequence shot, Phase want) {
        report(what + ": phase", shot.phase() == want, shot.phase().toString());
    }

    private static void expectGate(String what, ShotSequence shot, boolean wantOpen) {
        String got = shot.feeding() ? "open" : "shut";
        report(what + ": gate", shot.feeding() == wantOpen, got);
    }

    private static void expectNumber(String what, double got, double want) {
        report(what, Math.abs(got - want) < 1e-9, String.valueOf(got));
    }

    private static void expectTrue(String what, boolean ok) {
        report(what, ok, String.valueOf(ok));
    }

    private static void report(String what, boolean ok, String got) {
        if (!ok) {
            failures++;
        }
        String result = ok ? "ok  " : "FAIL";
        System.out.println(result + " " + what + " (got " + got + ")");
    }
}
