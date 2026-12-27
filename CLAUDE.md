# RuckusBioBuzz — FTC swerve (BIOBUZZ 2026–27)

Repo-wide context for Claude Code. Facts here are drawn from the codebase, the
build files, and prior session logs. **If you find something here that
contradicts the code, the code wins — fix this file in the same commit.**

---

## 1. Platform

| Thing | Value |
|---|---|
| FTC SDK | `org.firstinspires.ftc:*` **12.0.0** (BIOBUZZ 2026–27), set in `build.dependencies.gradle` — the only pin that ships (Pedro's is `compileOnly`). (The old ≥ 11.2 floor was Sloth's; Sloth is gone.) `FtcRobotController/` samples match upstream v12.0. Bumped 2026-09-27 without upstream's Gradle 9.1 / AGP 8.13.2 move. Driver Station app should match (12.0) |
| AGP | `com.android.tools.build:gradle:8.7.0`, `org.gradle.jvmargs=-Xmx2048M` |
| Path lib | **Pedro Pathing 3.0.0** — `com.pedropathing:revhub:3.0.0` (vendored fork, see `third_party/PedroPathing/RUCKUS_PATCHES.md`) + `com.pedropathing:telemetry:1.0.0` (local module). AutoTune `com.pedropathing:tuning:1.0.0` and with it Sloth were **removed 2026-11-01** (no `autotune-sloth` branch exists - the code is in history at `cf5dcee9^`, `procedures/ForesightTuner.java`). Branches cut before `pedro-3.0.0-migration` are on **2.1.2**, and every measurement in §5–§7 was taken on 2.1.2 |
| Pedro source | vendored — `settings.gradle` does `includeBuild 'third_party/PedroPathing'`; `settings.gradle` seeds `third_party/PedroPathing/local.properties` from the root one (gitignored, else "SDK location not found") |
| Other deps | `com.acmerobotics.dashboard:dashboard:0.5.1` + `com.bylazar:fullpanels:1.0.12` (Panels, http://192.168.43.1:8001). **Live config is broken under Sloth (2026-10-31):** Panels `@Configurable` edits never reach the running OpMode's static field (Panels held 1, `servoTest` logged `position=0.0` for the whole run), same as FTC Dashboard 0.5.1. Slothboard crash-looped the hub on boot (BindException), and Panels 1.0.19 crashed the app on every OpMode start (stale OnBot Java `PoseReceiver` on the hub). Control check: a clean SDK v12.0 + Dashboard 0.5.1 with no Sloth DID deliver edits. So Dashboard was removed, `@Config` became `@Configurable`, and edits did not work until Sloth went. **Sloth removed 2026-11-01** and FTC Dashboard 0.5.1 brought back alongside Panels: every config class carries both `@Config` and `@Configurable`, Dashboard at http://192.168.43.1:8080/dash. Dashboard edits verified reaching `servoTest` 2026-11-01 (operator confirmed). Diagnostics take values from a hub file instead (`servoTest`). `robot.py estop` / `ftcdash.py` target Dashboard and work again |
| Modules | `:FtcRobotController`, `:TeamCode`, `:PedroVisualizer` (`tools/pedro-visualizer`), `:PollenCameraTester` (`tools/pollen-camera-tester`) |
| Resources | `TeamCode/build.gradle` adds `resources.srcDirs += ['src/main/java']` so `field/biobuzz_field.json` etc. load via `Class#getResourceAsStream` at OpMode init (`config.jsonc` and its drivetrain switch were removed 2026-10-01) |

**There is no simulator.** Every number comes off the physical robot. Claude
builds, installs and starts OpModes unattended (rule 5, §10). Motion still has
to pass the gates in rules 5, 6 and 8.

## 2. Hardware (verify before relying on any line here)

- **Steering: four CRServos** (continuous rotation), commanded as a normalized
  speed, *not* `setPosition`. A positional variant exists but is **shelved** —
  `tools/swervetune/POSITIONAL_SHELVED.md`, `POSITIONAL_AB_PLAN.md`,
  `TeamCode/src/main/res/xml/swerve_positional_p0.xml`.
- **Azimuth sensor: analog absolute encoder, 1:1 with pod azimuth.**
  `wheelThetaFromEncoder` is offset + reversal only; the servo→pod ratio does
  **not** appear in the CR code path. Per-pod offsets live in `PodCal`, written
  by the `saveCalibration` command.
- **Servo travel is programmed to 270°.** Shortest-path flip needs 180° of pod
  azimuth — that is why `verifyCoverage` exists. Any gear-ratio change must
  re-check coverage.
- **Measured pod slew: 214 °/s median (184–259).** A 90° step is ~65%
  slew-limited: 421 ms of gross travel inside a ~647 ms settle.
- **Servo PWM frame is 20 ms ≈ 50 Hz.** This is a hard ceiling on useful
  control rate. Do not chase loop rates far above it expecting steering gains.
- **Heading/odometry: goBILDA Pinpoint.** There is **no Control Hub IMU
  (BHI260AP/BNO055) in the control path.** `msHeading` ≈ **1.81 ms** and has
  been ruled out as a loop-time cost. Since 2026-10-10 `SwerveBringUp` pays it
  every loop in FOLLOW and in DRIVE with heading hold off too (the fence needs a
  fresh pose; FINDINGS.md), so those modes' loop rates are not comparable with
  earlier traces. **A full `localizer.update()` (Pinpoint bulk read, then on I2C bus 0 - now bus 1 since 2026-11-30 - at the default 100 kHz)
  measured 5.7–6.4 ms per loop in the blue auto (2026-11-24, `Follower.lastUpdateNs`)** - the 1.81 ms
  was not that read.
- Servo rail current is readable via `LynxGetADCCommand` on the
  `SERVO_CURRENT` channel — but it is a **rail total for all four servos** and
  is sampled on the **5 Hz** idle path, far too slow to catch a 0.37 s rise.
  One trace: mean 10 mA, max 341 mA (unreliable).
- Hub port map / config names live in `TeamCode/src/main/res/xml/ruckusbiobuzz.xml`
  (the built-in config, renamed from `swerve_bringup.xml` 2026-10-03). Names there
  must match the `hardwareMap` lookups — check both, do not invent them.

## 3. Code map

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── Config.java / DevOpModes.java   Config.branch 1 or 2 (comp; 2 also skips telemetry + /field) hides every OpMode except tele/TeleOp and the
│                                        visualizer autos in auto/ (still @TeleOp/@Autonomous). Dev OpModes carry no annotation:
│                                        add new ones to DevOpModes.register, or they show in comp
├── SystemConstants.java                every mechanism / TeleOp / field tunable, one nested @Config +
│                                        @Configurable class per subsystem (Dashboard + Panels groups). The
│                                        mechtune.py export splices here. Pedro stays in pedroPathing/Constants.java,
│                                        auto poses stay in the generated auto/*.java (configs/ removed 2026-11-05)
├── pedroPathing/
│   ├── Constants.java                  THE constants file (swerve only, Quickstart layout): TUNED VALUES block on top
│   │                                    (what robot.py constants splices), then follower / localizer / drivetrain + provenance
│   ├── SwerveFollower.java             UNUSED yet (2026-12-19): a Pedro Algorithm replacing Foresight for swerve - speed profile, tangent lead,
│   │                                    skew compensation, no braking projection. Sim only (tools/pedrosim/README.md), never run on the robot
│   ├── HeadingHold.java                UNUSED - no OpMode references it (2.x setTeleOpDrive era)
│   ├── PositionalPod.java               shelved positional pod; only diagnostics/swerve uses it
│   (Tuning.java + procedures/ = Pedro 3 AutoTune, REMOVED 2026-11-01 with Sloth; in history at cf5dcee9^, no branch)
├── tele/TeleOp.java                      REBUILT 2026-12-10 after 68faed17 ("fresh start") emptied it: SHOOTING ONLY, no drive yet.
│                                         Follower only tracks the pose (IDLE = drive stopped); start pose = PoseStorage or
│                                         SystemConstants.TeleOp *_START_*; alliance X blue / B red at init. D1 RIGHT TRIGGER held =
│                                         modules/ShotSequence: odometry aim -> one camera pose SNAP (own alliance, ACTIVE CELL)
│                                         -> gate + both intakes (Intake SHOOT) while Turret.aimed && HoodRegression.canShoot.
│                                         Camera pose correction (2026-12-11, modules/CameraPoseCorrection, SystemConstants.CameraPose):
│                                         every own-alliance ACTIVE CELL sighting corrects x/y (heading stays Pinpoint) against the pose
│                                         + turret angle AT THE FRAME'S TIME (1 s history), BLEND 0.3, held as a software offset while
│                                         moving and written into the Pinpoint only when still (a setPose while moving drops the motion
│                                         between the read and the write). Cluster -> field point: HivePosition.ofCluster, SCORING = UP
│                                         (ASSUMED: SCORING is the far-from-audience CELL). Shoot on the move: Turret.goal shifts the
│                                         hive by -velocity * Shooter.LEAD_MS (0 = off, untuned). Host checks tools/mechtune/
│                                         ShotSequenceCheck.java, CameraPoseCorrectionCheck.java. Fires nothing until
│                                         Turret.TICKS_PER_DEG and HoodRegression.TABLE are set (both empty in code).
├── auto/ REMOVED in 68faed17 (fresh start, 2026-12): the lines below describe the deleted autos; auto/{RedSoloAuto,BlueSoloAuto}.java   competition autos, Constants.createFollower + modules/AutoMechanisms
│   ├── {Red,Blue}CornerPark.java      park-only autos (2026-12-04): corner start -> LOADING ZONE, no mechanisms (modules/CornerParkAuto, G304 legality in its javadoc)
│   ├── modules/{AutoMechanisms,PathStep}.java   AutoMechanisms builds systems/Shooter, Intake, Scoopula for autos
│   ├── modules/FlowerWiggle.java        back-and-forth at each FLOWER, scoopula down (hand-wired steps 4 + 12 in both autos, 2026-12-02)
│   ├── legacy/{shortAutoRed,redOption2,ExampleSwerveAuto}.java   older autos
│   └── visualizerAutos/*.pp             visualizer sources: Red/BlueSoloAuto.pp (rebuilt from the Java 2026-11-15, export reproduces
│                                        the autos token-for-token; BLUE is NOT a pure mirror). A re-export drops the hand-wiring
│                                        (AutoMechanisms, AutoConstants durations, eventDone hook): transplant statics + buildPaths only
├── modules/                             compute only, no hardware: HoodRegression (2026-12-09: per distance three (speed, hood deg) pairs that score -> hood for the MEASURED flywheel speed; host check tools/mechtune/HoodRegressionCheck.java), predictiveAiming, shootingRegression (zoneCheck + the zone map REMOVED 2026-12-05)
├── systems/                             mechanisms (write hardware): v2 Turret (motor + encoder: aims at the hive from the pose, picks the reachable copy of the angle inside MIN/MAX_DEG so it can run past 360; KP + KPV (velocity error vs the aim point's rate: robot spin + travel from follower.velocity()) + KV feed-forward on that rate + KI + KS, 2026-12-13; servo turret removed 2026-12-09) and Hood (60-90 deg -> servo, SystemConstants.Hood), 2026-12-09; v2 Shooter owns Turret + Flywheel (one motor, hub velocity PIDF, F scaled by battery volts) + Hood + Gate: flywheel at HoodRegression.targetSpeed(distance), hood from the MEASURED speed, gate opens while shoot is held, turret aimed (AIM_TOL_DEG, no rate check so it can fire on the move) and HoodRegression.canShoot, stays open at least Shooter.MIN_GATE_OPEN_S; the intake feed is the OpMode's (shooting()). Quals robot leftovers: intake, scoopula (CONTINUOUS-ROTATION servo, no sensor: timed down/up moves + hold powers, SystemConstants.Scoopula SCOOP_*, 2026-12-03)
├── helpers/                             HivePosition, Alliance, PoseStorage (autos clear at init + save in stop(), TeleOp init take()s it once),
│                                        AimOffsets (driver 2's coach-perspective aim shift + flywheel offset; host check AimOffsetsCheck.java)
├── field/biobuzz_field.json             BIOBUZZ obstacles - ONE source: the visualizer imports it, the bring-up field fence loads it
├── fieldview/                           http://192.168.43.1:8080/field - live field, robot, predicted pose (TeleOp publishes at 20 Hz);
│                                        Camera tab = CameraFeed JPEG of the webcam after PollenDetectionPipeline (/field/camera.jpg)
├── diagnostics/                         PreMatchSystemCheck (drive response, then flywheel / intakes / gate - mechanism half ported to the v2 robot 2026-12-10, turret not moved), motorbreakin
├── diagnostics/tests/                   blobDetectionTest, colorTunerTest, spinUpTest
├── diagnostics/autosim/                 REMOVED 2026-12-10 (Auto Dry Run wrapped the autos 68faed17 deleted; in history at 1e76f754). Constants.dryRun* hooks left, unused
├── diagnostics/podlab/                  DIAGNOSTIC ONLY - "Pod Lab" (2026-12-19): one steering pod on raw hub ports (servo 0, analog 0-3, motor 0 - no config names), /podlab/state /cmd /rec.csv; its own controllers plus coax=1 = the real CoaxialPod (shipped law or PredictiveSteering); host tools/podlab (podlab.py, ab.py interleaved step A/B, track.py ramps, latency.py, center.py, sim/ plant model), results tools/podlab/FINDINGS.md
├── diagnostics/tuner/                   DIAGNOSTIC ONLY - "Mechanism Tuner v2" OpMode + http://192.168.43.1:8080/tuner (2026-12-09, v2 robot): flywheel PIDF + step test, hood calibration (Mark 60/90), turret zero / scale (turns) / wire limits / PID + step test + ramp test (lag while the target moves, KPV/KV), shot table builder (shots logged in FIRST/tuner_shots.csv -> HoodRegression.TABLE live), gate / depollinator / intake / hive camera; hardware names in SystemConstants.Names; host tools/mechtune/tuner.py, Claude task tools/mechtune/TUNER_TASK.md
├── diagnostics/tuning/                  DIAGNOSTIC ONLY — the v1 "Mechanism Tuner" OpMode (quals robot) was REMOVED 2026-12-10 (in history at 1e76f754); TuningWebApp / TuningHub / notify banners remain. What it was: /tune dashboard (+ /tune/qual one-day qual page:
│                                         relocalize + Park turret (Turret.RESET_POSE, as TeleOp relocalize), hive end nudged X (in front) / Y (beside) then copied to all four (hiveNudge, hiveFromOne; ray solve still on the backend), Mirror RED <-> BLUE, regression follow; hive/regression apply LIVE, not restored on STOP): flywheel PIDF
│                                         (step / kick / shot recovery / ff sweep, step-trial overlay), shooter gate
│                                         sequence + idle fraction, turrets (+offsets), gate, scoopula (CR: nudge, time each move with Arrived, test, holds), intake color + brake, intake motor direction, intake break-in;
│                                         app-level operator banners (/tune/notify, notify.js - also on /swerve)
├── diagnostics/swerve/                  DIAGNOSTIC ONLY — never ships
│   ├── SwerveBringUp.java               (~193 KB) bring-up OpMode + HTTP server
│   ├── dashboard.html                   (~72 KB) local web UI + browser-gamepad drive
│   ├── PodCal.java  PodRecorder.java  PodAutoTuner.java
│   ├── SwerveBench.java  SwerveExport.java  SwerveWebApp.java
│   ├── FenceGeometry.java               pure-Java keep-out geometry (host check: tools/swervetune/FenceGeometryCheck.java)
│   ├── ForesightBoxTuner.java           Pedro 3 Foresight Tuner stages (from cf5dcee9^) in FORESIGHT mode, room-planned inside
│   │                                    the fence; host: tools/swervetune/foresightbox.py; host check ForesightBoxTunerCheck.java
│   ├── SwerveDirectTeleOp.java  RawMotorTest.java  DashboardDriveTeleOp.java
│   ├── TeleLoopProbe.java  SwerveConfigWriter.java
│   (TeleDriveProbe.java REMOVED 2026-12-10: it drove tele/TeleOp's drive code, which 68faed17 deleted; restore from 1e76f754 when TeleOp drives again. teleprobe.py has no OpMode until then)
│   └── README.md
├── pipelines/                           HiveTags (2026-12-09: SDK 12 BIOBUZZ AprilTag clusters 30-33 RED SCORING, 34-37 RED AUDIENCE, 38-41 BLUE AUDIENCE, 42-45 BLUE SCORING -> aim point (2026-12-10: the black cap on top of the center post, AIM_ABOVE_TAG_ROW_IN 4.45 / AIM_BEHIND_TAGS_IN 0 from 4 phone photos; was the SDK cluster origin 7.19 in up + 5.62 in behind) -> turret correction deg, handles an upside-down tag strip, SystemConstants.HiveTags; test OpMode diagnostics/HiveTagTest; since 2026-12-27 its own webcam "Hive Camera" = SWYFT USB Camera, MJPEG 800x600, lens numbers in res/xml/teamwebcamcalibrations.xml, not tried on the robot; not in the config -> the one attached webcam that is not Camera.WEBCAM_NAME), HivePipeline (turret camera: alliance-colored hive rim -> angle off the midline, SystemConstants.HiveVision; test OpMode diagnostics/HiveVisionTest, host tuner tools/hivevision/hive_test.py), PollenDetectionPipeline (restored from 369cf64c^ 2026-11-23), PollenCamera (TeleOp opens the
│                                        webcam - "Webcam 1" or the first attached - when SystemConstants.Camera.ENABLED);
│                                        tools/ = blobDetection, colorTuner, getMedian
└── wiring/swervewiring.png
tools/swervetune/                        HOST-SIDE Python harness
├── swervebench.py    Bench client + scorer → trials.jsonl
├── drivecapture.py   chunked pod capture while a human drives → runs/
├── looprate_ab.py    randomized interleaved A/B driver
├── teleprobe.py      scripted-stick tests through TeleOp's drive code (TeleDriveProbe): line/strafe/reverse/flick/circle/spin/arc A/B
├── robot.py          front door for a Claude session: check/state/cmd/drive/stop/constants/foresight (ROBOT_CONTROL.md)
├── pedrocheck.py     VALIDATION through the real Pedro follower: suite / .pp path / report (TUNING_TASK.md)
└── ftcdash.py        FTC Dashboard WebSocket client (robot.py estop uses its STOP)
tools/pedrosim/                          HOST-SIDE: vendored Follower + Foresight (or SwerveFollower) against a simulated swerve; why autos jerk on curves (README)
tools/mechtune/tuner.py                  HOST-SIDE client for Mechanism Tuner v2: check / state / cmd / set / flystep / turretstep / turretramp (metrics -> runs/tuner_trials.jsonl) / shots / export [--write] (SystemConstants + HoodRegression.TABLE)
tools/mechtune/mechtune.py               HOST-SIDE front door for Mechanism Tuner + `ask`/`say` operator banners
                                         (works under any OpMode); task prompt: MECHANISM_TUNING_TASK.md
```

`CoaxialPod` owns the 17 turn tunables and is the class both `TeleOp` and
`SwerveBringUp` drive, so bring-up tuning transfers to competition code.

**`DriveTeleOp` was deleted 2026-09-18** and replaced by `TeleOp` (sticks →
`follower.manual()`, no heading hold, no braking clamp, pose taken once from `helpers/PoseStorage`, which autos save in `stop()`,
no `TeleLoopProbe`). Every `DriveTeleOp` number below — including the 99.3 Hz — was
measured on the deleted OpMode. **`TeleOp`'s loop rate is unmeasured.**

**`CoaxialPod` is NOT in `TeamCode/`.** It is
`com.pedropathing.revhub.drivetrains.CoaxialPod`, vendored at
`third_party/PedroPathing/revhub/src/main/java/com/pedropathing/revhub/drivetrains/`
(Pedro 3 renamed the `ftc` module `revhub`), and is wired as
`new Swerve(hardwareMap, SwerveConfig, pods...)` inside
`Constants.createSwerve` — Pedro 3 has no `FollowerBuilder`.
**A grep scoped to `TeamCode/` will miss the pod control loop, the
encoder→angle map, and the shortest-path flip.** Read the vendored tree, not
upstream docs. It is a **fork, not a wrapper**: in-place `RUCKUS PATCH` edits,
inventoried in `third_party/PedroPathing/RUCKUS_PATCHES.md`. The pod loop and
mixer were checked equal to the 2.1.2 fork on the host (2e-13° over 1200 steps)
at the port. Since 2026-10-10 they deliberately differ from it in four
release / flip-skip / stop cases (RUCKUS_PATCHES.md v3 table, 2026-10-10 rows);
step tests that call `pod.move()` directly (pidStep) are unaffected.

**Third bucket for the shipped/diagnostic rule: `vendored` —
`third_party/PedroPathing/**`.** Editing it forks an upstream dependency, and
`includeBuild` rebuilds it into every module with no version bump. Flag any
such change and name the upstream 3.0.0 behaviour it changes.

### Hard rule: diagnostic vs. shipped

`diagnostics/swerve/**`, `diagnostics/tuning/**`, `tools/swervetune/**` and `tools/mechtune/**` are **tools**. `tele/`,
`auto/`, `pedroPathing/` are **shipped**. Say which side of that line every
change falls on. The dashboard deliberately flags divergence between tool gains
and `Constants` in red — that is correct behaviour, not a bug.

**A tuning session ends in `Constants.java`.** `export` → `robot.py constants`
(dry run) → `--write` splices the TUNED VALUES block by name. That is a
**shipped** change: build, commit each value with its evidence. The task prompt
for a tuning run is **`TUNING_TASK.md`**: the tool's own tests (pidStep,
headingGoto, stick driving) only SEARCH; gains are accepted only on
`tools/swervetune/pedrocheck.py` (real Follower + Foresight), `--pods live`
before export and `--pods shipped` after deploy. Foresight Tuner output goes in
with `robot.py foresight`.

## 4. Telemetry and logging — how data actually gets off the robot

**Not FTC Dashboard.** `SwerveBringUp` runs its own HTTP server serving
`dashboard.html` and a `/state` JSON snapshot.

- Publish rate: `PUBLISH_INTERVAL_DEFAULT_S = 0.05` (20 Hz), changeable at
  runtime via the `setPublishHz` command, clamped [1, 200] Hz.
- Commands (`setPidf`, `setPublishHz`, `recStart`, `recStop`, `pidStep`,
  `pidStepAll`, `save`) are **queued and drained on the OpMode loop**
  (`saveCalibration` is the Java method, not an action — sent as an action it
  is an UNKNOWN COMMAND); `/state` serves the *last published* snapshot. Poll for identity
  (the run `label`), never for timing.
- Recorder: **3000 samples, one per loop, stops when full — it does not wrap.**
  ~30 s at 90 Hz. Columns include `tgt`, `wheel`, `dt`, `volts`, `loopHz`.
  `tgt` and `wheel` together are the discriminator between "demand is shaking"
  and "response is shaking".
- Host side: `SwerveBench.INSTANCE` ↔ `tools/swervetune/swervebench.py`, 1500 ms
  liveness window. Chunks land in `tools/swervetune/runs/`, scored trials append
  to `tools/swervetune/trials.jsonl`.
- Browser-gamepad drive path lives in `dashboard.html` (`stopEverything`,
  `setPadDriving` and the pad poll after it; it refuses any controller whose
  `mapping` is not `standard`): 60 ms poll,
  **400 ms watchdog**. A backgrounded tab stops reporting axes and the watchdog
  cuts the robot.
- The recorder is never written to `/sdcard` — it lives in RAM until pulled
  via `/swerve/rec.csv`. The hub *does* hold `FIRST/swerve_bringup_cal.txt`
  (tool calibration, every per-pod edit) and `FIRST/swerve_field_box.txt` (the
  box plus a witness pose).
- **Connecting and driving from a Claude session: `ROBOT_CONTROL.md`**, through
  `tools/swervetune/robot.py` (gates, watchdog keep-alive, stop-on-exit).

### Field frame and the safe-area hard limit

The dashboard's **FIELD** panel owns the working coordinate frame. Buttons:
Mark corner A / Mark corner B / Clear box / Reset pose / Clear trail. Readout is
`x`, `y` in **inches** and `v` in **in/s**, plus a pose trail and a robot
footprint + heading indicator.

- **Safe area currently set: 51 × 46 in, hard limit armed, persisted to the hub.**
- **Field fence (2026-10-01, never run on the robot yet):** `fieldFence x y
  headingDeg` writes an operator-measured FIELD pose (visualizer frame: x = 0
  red wall, y = 0 audience wall) into the Pinpoint and arms the perimeter as a
  wall (footprint, heading-aware, default 18 × 15 in since 2026-12-04, was 18 × 18) plus every obstacle in
  `field/biobuzz_field.json` as a keep-out (same 4 in + 0.30 s·v margin and
  6 in taper, along the obstacle normal, robot = half-diagonal circle).
  Follower paths are sampled against keep-outs. A marked box behaves exactly as
  before. ROBOT_CONTROL.md §3.4.1. **Border fence:** `borderFence width height
  x y headingDeg` - the same perimeter semantics on any W × H in area, no
  keep-outs (§3.4.2).
- **Odometry geometry lives only in `Constants.java`** (`pinpointX/YPodOffset`,
  `pinpointX/YPodReversed`); every OpMode configures the Pinpoint from
  `Constants.pinpointConfig`, device name included. `odoConfig` uses the same
  names, `/state` `odo` and `errors[]` flag a live difference, and `export` /
  `robot.py pinpoint` carry values back.
- The box is a **hard limit**, not an advisory: drive commands that would carry
  the robot out are **clamped at the wall**, and the box edges flash red while
  clamping.
- **The box lives in the pose frame. `Reset pose` clears it.** Origin is
  wherever the pose was last reset — this is *not* an absolute FTC field frame,
  and there is no 144 × 144 in field here. Any path work targets a **51 × 46 in
  practice area**.
- Because the clamp modifies the commanded velocity, it is in the control path
  for steering. **Verified 2026-09-18 against `SwerveBringUp.applyBoxLimit`:**
  it clamps *velocity*, **per field axis**, with a smoothstep taper over the
  last 6 in before a margin of 4 in + 0.30 s × outward velocity. Per-axis means
  engaging it *does* rotate the velocity vector (and the per-pod `atan2`
  targets); the taper makes that rotation continuous rather than a step. Treat
  any azimuth sample with `box.clamped=true` as suspect.
- The box **reloads from the hub file at OpMode init** and can survive a
  redeploy. The witness pose in the file is written when the box is armed and
  refreshed at `stop()` (and on `setPose`). Since 2026-10-10 the OpMode keeps a
  reloaded box **only if the current pose matches the witness within 1 in and
  2°**; anything else discards it with the old coordinates in `message` — no
  witness, a Pinpoint power cycle, any auto/TeleOp that set a start pose or
  drove, any OpMode that builds a Pedro `Follower`, a robot moved by hand. It
  also discards it if odometry jumps faster than the robot can move. Rule 6
  still applies: `/state` `box.valid` is the only authority, and a reloaded box
  still gets the corner check.

### Statistics rule (this repo has been burned by it three times)

`loopHz` in traces recorded before **2026-08-13** (commit `06b0a97`) is an EMA of
the instantaneous `1/dt` — rate-averaged, so it and `mean(loopHz)` overweight fast
loops and inflate the reported rate by **1.78–1.89×** across that archive. Since
`06b0a97`, `SwerveBringUp` records `1/EMA(dt)` (time-averaged, not inflated, but
smoothed and lagging). Either way it is a display column, not a statistic.

> Always report `loop_hz_true = 1 / mean(dt)`, plus `loop_dt_mean_ms` and
> `loop_dt_p90_ms`. Never report `mean(loopHz)` without the word "inflated"
> next to it.

Any loop-rate figure in a comment dated before **2026-08-13** is inflated. The
famous "33 → 100 Hz" was really ~18 → 50 Hz.

## 5. Current tuning state

```java
// pedroPathing/Constants.java — shipped. Pods REBUILT 2026-11-14 (~530 deg/s, was 214);
// values below accepted 2026-11-15 on pedrocheck + podstep (FINDINGS "candidate F").
// The PER-POD arrays are what buildPod() reads; turnKP/turnKS are legacy
// scalars kept only for the dashboard's divergence guard.
turnKPPerPod = {0.380, 0.380, 0.380, 0.380};   // NOT 0.320 — that is the scalar
turnKDPerPod = {0.015, 0.015, 0.015, 0.015};   // was 0.022 on the old pods
turnKSPerPod = {0.080, 0.080, 0.080, 0.080};   // was 0.022; NOT the 0.035 scalar
turnKSBandDegPerPod = {6.0, 6.0, 6.0, 6.0};  turnKI = 0.0;  turnKF = 0.0;   // band was 2.0
cache = 0.01;  motorCaching = 0.05;
pod.setPulsedApproach(true, 3.5°, 3.0°, 0.045, 20 ms, 20°/s, 0.10 s);   // was 6.0°, 0.6°, 0.035
CoaxialPod.TURN_GAIN_SCHEDULING = true;        // floor 0.30 (was 0.24), ramps on drive power
CoaxialPod demand-rate feed-forward kV 0.045 power/(rad/s), tau 0.015 s, only below 240 deg/s   // vendored patch
Swerve.epsilonTaper = true;  Swerve.demandSlewDegPerSec = 300;   // was 214, sized for the OLD 214 deg/s pods
// ^ these three: Constants.turnScheduleFloor / turnDemandRate* / demandSlewDegPerSec, applied by createSwerve
//   (applySteeringStatics) - 2026-11-15 TeleOp steering, FINDINGS. The old "0.24 vs 0.50 n.s." was not a
//   driving test: on a stick circle 0.24 stalls a rolling pod into a staircase (~25 wheel reversals/lap).
// Calibration 2026-11-14: podZeroDeg trimmed -3.9 deg (crab +0.6 deg); Pinpoint X/Y cables swapped,
// pinpointXPodReversed false, offsets -2.84 / -5.988 (scale = tape). 2026-12-04: X pod moved 8 mm right -> -3.155.
```

- **Do not tune `kF`.** `CoaxialPod` feeds the PIDF a *sign*, not an error, so
  F is a ±kF relay, not a feed-forward. It ships at 0; `kS` replaces it.
- **The lubrication pass HAPPENED** (before 2026-08-13) and the gains above were
  re-fitted after it. This section said "pending" until 2026-08-16. kS fell
  0.035 → 0.022 *because* of it: lubrication cut kinetic friction, so a kS sized
  to static breakaway now overdrives a moving pod. The 0.035-vs-0.045 argument
  below is pre-lube history, kept because the negative result still stands.
- The plant is **not stationary**: kinetic friction keeps falling as the pods
  warm through a session (pod 0 measured 0/20 wide, then 6/25 wide thirty
  minutes later at identical gains). The gains lean conservative deliberately.
- **`cache = 0.01` is a servo *write* deadband — not a read cache, not a time.**
  It is `servoCachingThreshold` in `CoaxialPod` (verified 2026-09-10 against
  both the 2.1.2 fork and the 3.0.0 port, where it is
  `CoaxialPodConfig.servoCachingThreshold`): `move()` calls
  `turnServo.setPower()` only when `|turnPower − lastTurnPower| > 0.01`
  (dimensionless power units), plus a forced write at zero. It is **not** a pod
  encoder-read interval and **not** LynxModule bulk caching.
  Why it was suspected: the PID takes error in **radians**, so at
  `turnKP = 0.200` a 0.01 command step ≈ `0.05 rad = 2.86°`, inside the
  measured 2.65–3.01° residual, and a stale CRServo command is a latched
  *speed*. **Corrected 2026-10-10:** this bullet used to say the kS term is
  forced to zero inside `turnKSBandDeg = 2.0`, so output ≤ `kP·err ≤ 0.0070`.
  The code does not do that: inside 2° only the *sign input to the kF relay*
  is zeroed (and kF = 0), while kS is continuous, `kS·tanh(err/band)`
  (`CoaxialPod` "continuous static-friction feed-forward"). At the shipped
  gains a 2° error commands ≈ 0.38·0.035 + 0.022·0.76 ≈ **0.030**, well above
  the deadband, and at rest the 6° pulsed approach owns the pod anyway. The
  hypothesis was A/B-tested 2026-08-16 and **not supported** — see §6.

## 6. Measured baseline (2026-08-13, ~12.2–12.5 V, on FTC tiles)

| Metric | Value |
|---|---|
| Loop, DRIVE, after batteryVolts fix | **30.9 Hz true** (was 19.4–27.4) — *different trace, see note* |
| Loop, DRIVE, bimodal | 29% @ 8.9 ms (publish skipped) / 71% @ 53.6 ms (publish runs) — *pre-fix trace* |

> **These two rows are from different traces and must not be mixed.** The 29/71
> split implies `0.29·8.9 + 0.71·53.6 = 40.6 ms = 24.6 Hz`, not 30.9 Hz.
> (`mean(1/dt)` on that split is 45.8 Hz — a 1.86× inflation, inside the
> documented band, which is a good sign the split itself is self-consistent.)
> Before claiming any DRIVE loop improvement, re-measure the split on a
> post-fix trace and report `1/mean(dt)`, the dt histogram with both mode
> locations and their sample fractions, and the fraction-weighted mean dt — the
> last two must agree within 5%. Do not benchmark against 30.9 Hz until they
> come from one trace.
| Loop, IDLE | ~130 Hz |
| `msPublish` | ~~**37.4 ms in DRIVE** (13.4 IDLE) ← still unexplained~~ **SOLVED 2026-08-16, see below** |
| `msTelemetry` / `msHeading` / `msMode` / encoders | 2.05 / 1.81 / 5–6 / 2.6 ms |
| 90° step settle to ±2° | ~647 ms vs a **350 ms** target |
| Rise 10–90% | 0.37 s |
| Steady-state azimuth residual | **2.65–3.01°** vs a **1.0°** criterion (2.9× over) |
| Driving \|azimuth err\| | mean 7.7–10.5°, p95 ~42° |
| Wheel path ÷ commanded path while driving | **1.7–3.0×** (one chunk 2.2×, 97 flips) |
| Wheel reversals / target reversals | 2.58–4.18 /s vs 0.41–0.53 /s |
| At-rest baseline | ~120° of encoder noise, 0.00 reversals/s |
| `DriveTeleOp` true loop rate | **unmeasured** (logged 75.8 Hz is inflated; likely ~40 Hz) |

### 2026-08-16 re-measurement — supersedes the DRIVE rows above

All from ONE trace each, `1/mean(dt)`, robot on tiles at 12.71 V. The
publish-vs-loop question the note above asks for is answered here.

| Metric | Value |
|---|---|
| `publish()` cost, **robot at rest, zero actuator writes** | **36.7 ms** (32.3–39.6, n=60) — so it was never the Lynx bus |
| `publish()`, cause | **`String.format`**. 61.0 µs/call × ~1000 calls. A/B, 6 randomised interleaved blocks, n=114/arm, identical payload: **11.77 ms → 1.62 ms** (8.4 µs/call), 95% CI [9.96, 10.34], t=105. 209 numeric fields compared, zero differed. |
| Loop, DRIVE, `String.format` | **34.6 Hz true**, dt mean 28.9 ms, p50 39.0, p90 52.2, p99 60.1 |
| Loop, DRIVE, hand-rolled | **95.6 Hz true**, dt mean 10.5 ms, p50 9.5, p90 14.0, p99 18.5 |
| Loop, PID mode, hand-rolled | **175–215 Hz true** |
| **`DriveTeleOp` loop, first honest measurement** | **99.3 Hz true** (45 s steady state), dt mean 10.07 ms, p50 10, p90 12, p99 16, n=4470 |
| Azimuth residual, 90° steps, n=48 pod-runs | **1.24° mean** all pods; **0.65° mean excluding pod 1**; pod 1 alone 3.03° |
| Rise 10–90% | **0.200–0.246 s** (was 0.37) |
| Settle to ±2° | **1.17–1.61 s mean** — worse than the 647 ms figure, and the definition is why: it is "stays inside the band for the rest of the record", so post-settle pulse activity dominates it |

**The bimodality is gone and it was a tooling artifact.** Publish runs off a
50 ms timer, so at 35 ms per publish nearly every loop paid it — that is the
29/71 split. At 1.6 ms nothing can dominate. `DriveTeleOp` has no publish path
at all and was never affected: it runs at 99 Hz and always did. **Do not port
any DRIVE loop-rate conclusion onto the competition OpMode.**

**Pod 1 throws intermittent ~5° residuals; the rest of the fleet meets
criterion 3.** Pods 0/2/3 measure **0.56–0.75° mean** across two independent
sessions (n=21 and n=36 pod-runs) — inside the 1.0° criterion. Pod 1 alone
ranges 1.0–3.9° mean depending on the session, with excursions to 5.1–5.5°.

A first look at n=12 trials showed those excursions landing 5/5 on the 90°→0°
direction, and this file briefly claimed the fault was one-directional. **A
further 56 pod-runs did not support that** — the large residuals appear in both
directions and in both arms of an unrelated A/B. Treat pod 1 as intermittent and
unexplained, not directional. It is the one thing standing between this
drivetrain and criterion 3.

**The `cache` hypothesis above was tested and is NOT supported.** Randomised
interleaved A/B, cache 0.010 (shipped) vs 0.002, n=21 pod-runs per arm on pods
0/2/3, 12.70 V, 90° steps: **Δ|ss| = +0.188°, 95% CI [−0.316, +0.692], t=0.73**.
The point estimate does favour the smaller deadband, so it is not ruled out at
this n — but a stale CRServo command is not the criterion-3 floor it was
proposed as. Note the residual is also non-stationary between sessions (1.24°
all-pod mean in one, 0.82° in the next an hour later), which is the warm-plant
effect §5 warns about and which any future A/B here has to out-power.

## 7. Hypotheses already tested — do not re-run these

| Hypothesis | Verdict |
|---|---|
| Loop rate sets the azimuth residual | **REFUTED.** 47.8 vs 92.1 Hz, n=40 pod-runs/arm, randomized interleaved: Δ|ss| +0.12° [−0.51, +0.71], p=0.70. Every metric p ≥ 0.39. |
| "Creep quantum" — residual = one control period of pod travel | **REFUTED.** Per-update travel 4.5° → 2.3°, residual unchanged. The 20 Hz coincidence was a coincidence. |
| `atan2(py, px)` with no magnitude gate causes the shake | **UNLIKELY.** Targets are smooth in the trace; it is the closed loop hunting. |
| `batteryVolts()` inline in `publish()` is the loop-time cost | **PARTLY.** Fixing it gave 19.4–27.4 → 30.9 Hz, but publish is still 37.4 ms. Main cost unfound. |
| 2× servo gear reduction | **Fails coverage** (270° → 135° pod, flip needs 180°). 2× *overdrive* gives 540° and is still open. |
| "torque halving is affordable at 7% of authority" | **RETRACTED — never measured.** CRServo command is a speed setpoint, not a torque fraction. |

**Still open:** what sets the 2.7° residual; what the remaining 37.4 ms of
`publish()` is; whether there is a knee in loop rate between 20–48 Hz in DRIVE
(the regime actually driven in); whether the shake is partly an artifact of
driving *through the dashboard* (`DriveTeleOp` does not run the publish path).

## 8. Working agreement

1. **Never assert as measured what you estimated.** If you did not measure it,
   say "estimated" or "unknown". A wrong number that sounds measured is worse
   than no number.
2. **Report n, spread, and uncertainty.** For A/B claims: randomized and
   interleaved arms (battery drifts), ≥10 repeats, 95% CI, p-value. Smoke-test
   one trial before committing to twenty.
3. **Correct the record in the code, not just in chat.** Wrong numbers in a
   comment get amended in the same commit that finds the error.
4. **One change, one test.** Do not batch fixes and test once.
5. **You deploy and start OpModes yourself. Motion keeps its gate.**
   (Changed 2026-11-10/11-15: the operator used to install and start every
   build.) A deploy is build green → commit → `ftcdash.py stop` (saves the box
   witness) → install → relaunch → init + START the OpMode → re-check `/state`
   (live, the build's values, the box per rule 6) before resuming, all through
   the §10 commands. No OPS REQUEST is needed. It restarts the app, which kills
   the OpMode and the HTTP server, so batch code changes so one deploy carries
   many experiments. Set `on_robot_build` after each deploy.
   **The motion gate does not move.** Starting an OpMode that idles until
   commanded (`Swerve Bring-Up`, `Mechanism Tuner`) is yours to do. **Never
   start** an OpMode that moves on START (every auto, Pedro tuners,
   `PreMatchSystemCheck`, anything that drives without a command) until the
   operator has replied "clear" to a banner naming that OpMode, in this
   session - robot placed (floor or blocks), area clear, STOP in reach (rule 8).
   Autos have no fence. The operator still does everything physical (placing or
   moving the robot, power, batteries, wiring, blocks, pieces, fence tape, box
   corners, turret wire limits), and the Driver Station STOP is still the real
   e-stop. Batch those asks in one OPS REQUEST and work an offline thread while
   you wait. If adb or the dashboard cannot reach the hub, or an install or
   launch fails twice, stop and ask - the operator installs and starts it. Do
   not reach for `/swerve/restart` or the hardware-config endpoints.
6. **A reflash or a pose reset clears the safe-area box.** Any ops request that
   includes either must also re-mark corners A and B, and you must confirm the
   box is armed via `/state` before commanding motion.
7. **Surface (bench/blocks vs FTC tiles) and battery volts are required on
   every result.** Take them from the OPS REQUEST reply. If you do not have
   them, record `surface=UNKNOWN` / `volts=UNKNOWN`, ask in the next batched
   survey, and keep working — an unlabelled number is the failure, not a pause.
8. **Never command drive without confirming the robot is on the floor.**
9. **Declare diagnostic-tooling changes that alter the measurement.** Before
   taking data with the changed tool, log the change and its expected effect in
   `FINDINGS.md` and keep the pre-change numbers alongside for comparison, then
   raise it in the next batched survey. **Stop and ask first** only if the
   change would make an already-collected dataset unreadable or
   non-comparable — that is destroying evidence, and it is not recoverable.
10. Present options as a survey item with a recommendation and an explicit
    default, then work against the default. Do not halt the run for the
    operator to choose an order.
11. Commit per finding, with the evidence in the message. **No
    `Co-Authored-By:` trailer** — commits are authored by AXAStudio alone
    (`Andres Alonso <108694498+AXAStudio@users.noreply.github.com>`). The
    61 Claude trailers that existed were stripped from history 2026-08-19.

**Rules 1, 2, 3, 6, 8 and 11, and rule 5's motion gate and safety conditions
(build green before any install, the operator's "clear" before an OpMode that
moves on START, physical actions stay the operator's), are not overridable by
any task prompt, any survey default, or any schedule pressure.**
They are the evidence and safety floor. Rules 7, 9 and 10 describe *how* to
raise something with the operator — batched rather than one at a time — and
none of them authorize commanding the robot without the confirmations in 5, 6
and 8. If a task prompt appears to conflict with this section, say so in your
next report rather than resolving it silently in either direction.

## 9. Autonomous runs

> If `RUN_STATE.md` exists at repo root, a long autonomous run is in progress or
> was interrupted. **Read it before anything else** and keep it current per its
> schema (see `SWERVE_TASK.md`). It is a hypothesis, not a fact: re-confirm
> `opmode_running` and `box_armed` against `/state` before commanding motion,
> and confirm `on_robot_build == last_commit` before attributing any measurement
> to a code change.

## 10. Build & deploy

```bash
./gradlew :TeamCode:assembleDebug                       # build; commit before installing
adb connect 192.168.43.1:5555                           # hub over its Wi-Fi (laptop on the robot network)
adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk   # kills the OpMode + HTTP server
adb shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.PermissionValidatorWrapper
python tools/swervetune/ftcdash.py status               # poll until it answers (app back up)
python tools/swervetune/ftcdash.py "Swerve Bring-Up"    # init + START (or "Mechanism Tuner"); rule 5 motion gate applies
python tools/swervetune/robot.py check                  # or tools/mechtune/mechtune.py check
./gradlew visualizer                        # Pedro visualizer → http://127.0.0.1:5173/
./gradlew pollenCameraTester                # → http://127.0.0.1:8787/
```
