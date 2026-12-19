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
"$J/java" -cp $O ForesightSim                       # line line+turn curve curve+turn auto2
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
