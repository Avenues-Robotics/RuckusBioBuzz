# pedrosim - Pedro 3 Foresight against a simulated swerve (host only, no robot)

`ForesightSim.java` runs the vendored `Follower` + `Foresight` unchanged, with the shipped
`Constants` follower values copied in, against a simulated swerve: per-pod demand slew
(300 deg/s), pod dead time 45 ms, pod slew 530 deg/s, drive = |cos(pod error)|, body
velocity first-order (K 70 in/s, tau 0.18 s), Pinpoint velocity noise (Gaussian, 1 in/s
and 0.05 rad/s by default), 15 ms loop. 10 seeds per row, mean +- SD.

**Model assumptions, none measured on the robot:** the velocity noise, the 15 ms loop, K /
tau (the ForesightBoxTunerCheck truth values), the 45 ms pod delay (v2 bench pod, Pod Lab),
no wheel slip or scrub. Read the rows against each other, not as robot numbers.

```bash
J="/c/Program Files/Android/Android Studio/jbr/bin"; O=$(mktemp -d)
"$J/javac" -nowarn -d $O -sourcepath third_party/PedroPathing/core/src/main/java tools/pedrosim/ForesightSim.java
"$J/java" -cp $O ForesightSim                       # Foresight ablations: line line+turn curve curve+turn auto2
# Foresight vs SwerveFollower (add the TeamCode file; -Dsf.lead= sf.kn= sf.skew= sf.decel= sf.accel= sf.cruise= sf.alat= sf.kh= override its defaults):
"$J/javac" -nowarn -d $O -sourcepath third_party/PedroPathing/core/src/main/java tools/pedrosim/ForesightSim.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/SwerveFollower.java
"$J/java" -cp $O ForesightSim compare
# Foresight with switchable fixes (generated from the vendored file, nothing vendored changes):
F=$(mktemp -d); python tools/pedrosim/make_fix.py $F
"$J/javac" -nowarn -d $O -sourcepath "$F;third_party/PedroPathing/core/src/main/java" tools/pedrosim/ForesightSim.java $F/com/pedropathing/algorithm/Foresight.java
"$J/java" -Dfix.latch=true -Dfix.current=true -Dfix.centripetal=0.0026 -cp $O ForesightSim
```

Columns: `dirJit` = RMS loop-to-loop change of the commanded travel direction (field frame,
mod 180 so a pod flip is free); `demand deg/s` = pod demand travel per pod; `side jerk` =
jerk perpendicular to the robot's velocity; `jumps>20/s` = commanded direction steps over 20 deg
per second. Paths: `line` 70 in, constant heading; `line+turn` same with 0 -> 90 deg; `curve`
quarter Bezier 45 in, constant heading; `curve+turn` 0 -> 90; `auto2` the deleted BlueSoloAuto
chain2 (5-point curve, 90 -> 262 deg).

## Result 2026-12-19

| path, baseline | dirJit deg/loop | jumps > 20 deg /s | side jerk in/s^3 |
|---|---|---|---|
| line | 1.0 | 0.0 | 150 |
| line+turn | 14.7 | 6.3 | 1304 |
| curve | 20.4 | 5.4 | 2353 |
| curve+turn | 17.4 | 4.1 | 1034 |
| auto2 | 12.2 | 5.2 | 1355 |

Reproduces "only straight lines are smooth". Ablations on `curve` (dirJit / side jerk):
no odometry noise 23.3 / 3936 (it is not noise); **ideal pods 25.5 / 3254 (it is not the pod
lag - the follower's command itself jumps)**; no brake projection 1.5 / 697; headingKP 2.5
21.5 / 2408; maxPathSpeed 0.5 4.7 / 297.

Mechanisms, from a per-loop dump of Foresight's internals on the noise-free curve:
1. **Brake decision chatter.** `isBraking` toggles on alternate loops near the end
   (10 toggles on `curve`, 7 on `line`). On a line that only pulses the drive along one axis
   (direction change 0.0 deg/loop); on a curve the translational correction is still pushing
   sideways, so every toggle swings the command 60-90 deg: 43.6 deg/loop while braking vs 9.0 before.
2. **Translational P on the projected pose oscillates at ~7 Hz** mid-curve (error 1.4 -> 0 ->
   0.6 -> 0 -> 1.2 in, command direction +-20 deg). The projected pose sits ~12 in ahead at 70 in/s.
3. **No centripetal feed-forward**: `allocatePowers` gets `Vector2D.zero()` as the normal
   feed-forward, so the only thing that bends the robot round a curve is the correction above.

Fixes (make_fix.py), `curve` / `auto2` dirJit: none 20.4 / 12.2; brake latch 11.6 / 12.0;
correction on the current pose 19.6 / 10.4; centripetal 0.0026 23.2 / 12.2; all three
6.3 / 11.7 (auto2 cross-track max 4.5 -> 8.0 in, worse). The three patches fix the simple
curve, not the real auto path: turning while driving fast (line+turn, auto2) stays at
10-15 deg/loop. Path speed 0.5 is the one lever that helps everywhere (auto2 12.2 -> 7.1,
side jerk 1355 -> 537, time 3.4 -> 3.6 s).

## SwerveFollower (2026-12-19) - `TeamCode/.../pedroPathing/SwerveFollower.java`

A Pedro `Algorithm`, so it drops into `new Follower(localizer, drivetrain, new SwerveFollower())`
and keeps Pedro paths, chains, heading interpolators and the visualizer. Per loop:
- closest point on the current segment from the **current** pose (no braking projection);
- a speed profile planned once per path over the whole chain: cruise, lateral-acceleration limit
  sqrt(aLat / curvature), a turn-sharing limit cruise / (1 + R * |dheading/ds|), and a backward
  pass with a fixed deceleration to 0 at the end - braking is a continuous ramp, it cannot toggle;
- commanded speed rate-limited by the acceleration, profile read `leadSeconds` ahead;
- travel direction = the path tangent `leadSeconds * speed` ahead (this is the centripetal
  feed-forward for a robot whose velocity lags its command);
- cross-track P on the current pose, clipped; heading feed-forward from the path's heading rate,
  plus heading P;
- field -> robot frame at the heading the robot will have `skewSeconds` from now (heading + turn
  rate x skew), which removes the drift when turning while driving (cross max on auto2: skew 0
  4.6 in, 0.1 2.4, 0.2 1.2);
- end: hands off to Pedro's hold within 2 in and under 5 in/s; hold is P with a 0.3 in / 1 deg
  deadband so a parked robot does not hunt.

Defaults (lead 0.25 s, cross-track 5 /s, skew 0.2 s, heading 4 /s, cruise 60, accel 150, decel 80,
lateral 150) are **sim-fitted to an assumed plant** (velocity tau 0.18 s, pod delay 45 ms): lead
and skew both stand in for that lag and must be re-fitted on the robot. Not run on the robot.
The sim plant's zero-power deceleration is exponential (far harder than the measured 74 in/s^2
coast), so Foresight's shorter times on the line and curve flatter it; the SwerveFollower times
depend on cruise / decel, which are guesses.

| follower | path | dir change deg/loop | jumps >20 deg /s | side jerk in/s^3 | cross max in | time s | end err in (after 1 s hold) |
|---|---|---|---|---|---|---|---|
| Foresight | line | 1.0 | 0.0 | 150 | 0.1 | 1.30 | 0.10 |
| Foresight, noise x3 | line | 3.6 | 0.2 | 401 | 0.2 | 1.30 | 0.10 |
| SwerveFollower | line | 0.0 | 0.0 | 0 | 0.5 | 2.00 | 0.00 |
| SwerveFollower, noise x3 | line | 0.0 | 0.0 | 0 | 0.2 | 2.00 | 0.00 |
| Foresight | line+turn | 14.7 | 4.1 | 1304 | 4.0 | 1.80 | 0.80 |
| Foresight, noise x3 | line+turn | 22.0 | 10.6 | 1866 | 4.1 | 2.10 | 0.60 |
| SwerveFollower | line+turn | 0.3 | 0.0 | 108 | 1.0 | 2.20 | 0.30 |
| SwerveFollower, noise x3 | line+turn | 0.3 | 0.0 | 113 | 1.0 | 2.20 | 0.40 |
| Foresight | curve | 20.4 | 3.2 | 2353 | 3.1 | 1.60 | 1.30 |
| Foresight, noise x3 | curve | 26.3 | 8.3 | 1891 | 3.4 | 1.50 | 0.50 |
| SwerveFollower | curve | 1.1 | 0.0 | 158 | 1.5 | 2.20 | 0.20 |
| SwerveFollower, noise x3 | curve | 1.1 | 0.0 | 159 | 1.5 | 2.10 | 0.30 |
| Foresight | curve+turn | 17.4 | 2.4 | 1034 | 1.8 | 1.40 | 1.20 |
| Foresight, noise x3 | curve+turn | 16.2 | 4.5 | 1289 | 2.1 | 1.60 | 0.60 |
| SwerveFollower | curve+turn | 0.8 | 0.0 | 111 | 0.9 | 2.20 | 0.00 |
| SwerveFollower, noise x3 | curve+turn | 0.8 | 0.0 | 112 | 0.9 | 2.20 | 0.00 |
| Foresight | auto2 | 12.2 | 4.0 | 1355 | 4.5 | 3.40 | 0.80 |
| Foresight, noise x3 | auto2 | 20.0 | 12.2 | 1829 | 5.3 | 3.70 | 0.30 |
| SwerveFollower | auto2 | 0.3 | 0.0 | 62 | 1.2 | 3.20 | 0.10 |
| SwerveFollower, noise x3 | auto2 | 0.3 | 0.0 | 62 | 1.2 | 3.10 | 0.10 |
