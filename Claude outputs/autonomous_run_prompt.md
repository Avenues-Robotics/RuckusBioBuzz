Fully autonomous tuning and verification run on our FTC robot (RuckusBioBuzz, BIOBUZZ 2026-27).
Three phases, in order: swerve -> flywheel -> subsystem verification. You build, deploy and start
OpModes yourself (CLAUDE.md rule 5 and §10). I do anything physical.

Read CLAUDE.md first, then ROBOT_CONTROL.md, TUNING_TASK.md, SWERVE_TASK.md (Safety, batching,
RUN_STATE.md) and MECHANISM_TUNING_TASK.md. CLAUDE.md §8 is the floor. If anything here conflicts
with it, say so in your next report rather than resolving it silently.

## How we work

- I am at the robot, not the laptop. Send every question and OPS REQUEST with
  `python tools/mechtune/mechtune.py ask "..."`: it shows as a banner with a beep on /swerve and
  /tune and returns my reply. Never ask in chat.
- Batch questions. Each `ask` carries every open item, each with your recommendation and a
  default. If I leave an item unanswered, take the default and keep working (rule 10). Wait for
  an answer only on safety confirmations and physical actions. Don't guess at anything physical:
  ask.
- Battery: read it from /state yourself, on every result. Surface: ask me.
- Keep RUN_STATE.md current (CLAUDE.md §9), so a new session can resume if this one dies.
- Leave Config.branch = 0 for the whole run (dev OpModes must stay visible).
- Push to origin/master at the end of each phase, after a green build. One value per commit,
  with its evidence. No Co-Authored-By trailer (rule 11).
- If time or batteries run out, the priority order is: ship Phase 1 > ship Phase 2 > the figure >
  Phase 3 > the TeleOp A/B. Stop at a phase boundary with RUN_STATE.md current.

## Phase 0 - setup and wiring, before anything moves

1. `python tools/swervetune/ftcdash.py status`, then `python tools/swervetune/robot.py check`.
   Swerve Bring-Up should be running. If it isn't, start it yourself.
2. Opening survey, one `ask` covering:
   - surface;
   - what is mounted right now: intake, sorter, pollen turret, nectar turret, gate, scoopula
     (probably not). The swerve gains depend on load, so record this with the Phase 1 result;
   - turret wire limits. POLLEN/NECTAR_TURRET_MIN/MAX in SystemConstants.Turret are currently
     0.0-1.0 (full travel). Ask me for the safe range, set it, build and commit it.
     **No turret may move anywhere, TeleOp included, until that build is deployed**;
   - the odometry fence. DEFAULT: keep the marked box if /state `box.valid` is true and the pose is
     inside it, otherwise I re-mark corners A and B (ROBOT_CONTROL.md §3.4);
   - the Phase 3 pass criteria you propose (see Phase 3), with your defaults;
   - whether the flywheel's starting gains were hand-tuned or placeholders (see Phase 2);
   - how many charged batteries and how much robot time I have.
3. Wiring check. Offline: compare every `hardwareMap` name in tele/, auto/, systems/,
   pedroPathing/Constants.java and diagnostics/swerve/ against
   TeamCode/src/main/res/xml/ruckusbiobuzz.xml, and against the config active on the hub (read only.
   Never write the hardware config). Live: run PreMatchSystemCheck (it moves on START, so robot on
   blocks and my "clear" first), or, per device, check that each drive motor, turn servo, encoder,
   flywheel, turret, intake and gate moves or reads the thing it is named for. Report every
   mismatch. A mis-mapped device blocks Phase 1.

## Phase 1 - swerve, shipped in pedroPathing/Constants.java

Execute TUNING_TASK.md end to end.

- Where the gains go: the TUNED VALUES block in pedroPathing/Constants.java. TeleOp and every auto
  (auto/RedSoloAuto, auto/BlueSoloAuto, auto/legacy/*) build the robot with
  Constants.createFollower(hardwareMap), so that file is the only place a gain reaches
  competition code. Values that live only in the bring-up tool or swerve_bringup_cal.txt do NOT.
  Splice with `robot.py constants` (dry run, read every WARNING), then `--write`.
- What changed: the shipped turn gains were tuned on the bare chassis. The robot now carries what
  you recorded in Phase 0, so treat every pod gain as unvalidated under this load. Re-run the
  search on the robot as loaded.
- The fence: before every drive command, /state `box.valid` must be true and the pose inside it.
  Re-confirm after every deploy (rules 6 and 8).
- Acceptance follows TUNING_TASK.md: pedrocheck.py `--pods live` before export, then
  `--pods shipped` on the installed build. Measure wobble, don't eyeball it: driving |azimuth err|
  mean/p95 and wheel reversals/s (drivecapture.py), old vs new gains, interleaved, same battery,
  with n and 95% CI. Stick driving only searches. It never accepts.
- Foresight: Pedro AutoTune (Tuning.java) was removed from master on 2026-11-01 and lives on branch
  `autotune-sloth`, so TUNING_TASK stage 6 can't run as written. DEFAULT: skip stage 6, keep the
  current Foresight constants, and list it under "not done" in the report. Put the alternative
  in a survey item.
- Translation priority (SystemConstants.TeleOp.TRANSLATION_PRIORITY, default 0.75; vendored
  Swerve.setTranslationPriority, 0 = upstream) acts only on follower.manual(), so pedrocheck and
  the bring-up tool never see it. Don't tune it in this phase.
- Ship: build -> commit each value with its evidence -> deploy -> `robot.py constants` must say
  "already matches" -> `pedrocheck.py suite --pods shipped` -> push.
- TeleOp driver A/B, after ship. Turret limits must be deployed first, because TeleOp tracks.
  TRANSLATION_PRIORITY 0 vs 0.75, n >= 5 per arm, in a randomized order you generate and don't
  show me. Set each arm from FTC Dashboard (http://192.168.43.1:8080/dash; TeleOp reads it every
  loop). I drive the same course each run and send back the lap time plus a 1-5 rating.
  Starting TeleOp needs my "clear". Report it as a blind driver preference with its n, not as a
  measurement.

Handoff: send one `ask`: "PHASE 1 DONE - <gains, commit sha, pedrocheck summary, wobble
before/after>. Moving to flywheel tuning. Reply ok." Wait for my ok.

## Phase 2 - flywheel velocity PIDF, shipped in SystemConstants.Flywheel

Execute MECHANISM_TUNING_TASK.md Part A end to end. Start the tuner with
`python tools/swervetune/ftcdash.py "Mechanism Tuner"`, then `python tools/mechtune/mechtune.py check`.

- Every spin needs `--confirmed-clear`, and only after an `ask` in which I confirmed hands, pieces
  and cables are clear. Ask again after any battery swap.
- I have pollen and nectar pieces. Ask me (`ask` / `shots`) to feed a piece, confirm the wheels
  are clear, or swap the battery.
- Baseline first, before changing anything. The starting gains are POLLEN_PIDF = NECTAR_PIDF =
  (500, 0, 0, 11.7). Record them on real shots and pull the flight-recorder traces.
- Search with steps and kicks. Accept only on real shots: randomized interleaved
  `mechtune.py ab --test shots`, 95% CI excluding zero. Change AT_SPEED_FRACTION only if the data
  supports it.
- Ship: `mechtune.py export --only flywheel --write` -> build -> one value per commit with the A/B
  output in the message -> deploy -> `mechtune.py state` shows the exported values -> push.
- Portfolio figure, from the pulled flight-recorder traces: flywheel velocity vs time after a
  shot, baseline vs tuned overlaid, one panel per wheel. Mark the target and the at-speed band.
  Report recovery time (back inside AT_SPEED_FRACTION) and peak droop, each with n and spread,
  from the same battery band. Label the baseline with its gains, and call it "hand-tuned" only
  if I said so in the Phase 0 survey. Otherwise call it "starting gains". Save the PNG, the SVG,
  the CSVs and the plotting script in docs/portfolio/flywheel/ and commit them.

## Phase 3 - verify every subsystem on the robot

Ask what is mounted again if anything changed since Phase 0. Test only what is mounted, and
report anything absent (probably the scoopula) as NOT TESTED, never as pass.

- Every result is PASS / FAIL / NOT TESTED against the criteria I confirmed in Phase 0, with
  volts and surface. Propose defaults for: turret tracking error while the robot rotates (deg,
  at a stated rate), pose prediction error at shot time (in, deg), and hits out of N shots
  stationary vs moving.
- Turret tracking: TeleOp running, I rotate the robot (sticks or by hand). Log turret target vs
  commanded position against heading. First find what TeleOp actually publishes (fieldview /field
  at 20 Hz, Dashboard telemetry). If you can't read the turret from the host, say so and propose
  the smallest tool-side addition before building it. Nothing goes in shipped code for this.
- Shoot on the move: I drive TeleOp and you log. Before any shooting, `ask` that the launch area is
  clear of people. Compare predicted pose (predictiveAiming) with the Pinpoint pose at each shot,
  and stationary vs moving hit rates.
- Constants reach both TeleOp and auto: show it from the code. Every value tuned in this run is
  read by TeleOp and by RedSoloAuto and BlueSoloAuto (autos go through
  auto/modules/AutoMechanisms -> systems/Shooter), and no OpMode overrides it locally. Don't start
  an auto unless I reply "clear" to an `ask` naming it.

## Final report

For each phase: what changed (commit shas), the evidence (n, CI, volts, surface), what is
unverified, and what was not done and why. Then the open survey items.
