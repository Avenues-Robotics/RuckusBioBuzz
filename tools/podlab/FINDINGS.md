# Pod Lab findings — v2 metal-gear pod, bench, no Servo Power Module (hub 5 V servo rail)

Single pod: servo port 0, drive motor port 0 (never commanded), Control Hub only.
OpMode `Pod Lab` (diagnostics/podlab), host tools here. All results: surface = bench (pod in the air), volts as listed.

## Hardware facts (2026-12-19, 13.0-12.8 V)
- Encoder is **analog 1** (analog 0/2/3 read 0 V). Range 0.05-3.25 V over one turn (vMin 0, vMax 3.26 used).
  Positive servo power LOWERS the voltage -> `reversed=1` so positive power = increasing angle.
- Hub analog value refreshes every **~10 ms** (median 10.3 ms, n=404) whatever the read path:
  bulk all channels, bulk one channel, or a direct ADC read (medians 9.9-10.5 ms, 3 runs each).
  Direct one-channel read runs the loop faster (~300 vs ~250 Hz) but the data is no fresher.
- Open loop (500-2500 us range, 20 ms frame): deadband about +-0.04 (breakaway -0.04 / +0.05),
  ~2200 deg/s per unit power in the linear part, **saturates ~550 deg/s above |power| 0.3-0.5**.
- Dead time to the first 1.5 deg of motion after a 0.3 step from rest (16 pulses/dir/arm, randomized
  interleaved, 12.99 V): 20 ms frame +79/-57 ms, 10 ms +53/-48, **5 ms +63/-43**, 3 ms +62/-40.
  Positive direction is ~20 ms slower than negative at every frame period.

## Closed loop (steps 10/30/60/80 deg, 700 ms dwell, settle = stays inside +-2 deg)
Confirmation A/B, 12.78 V, 5 interleaved blocks, ~39 steps/arm:

| arm | settled | settle ms | overshoot deg | final err deg |
|---|---|---|---|---|
| PD kp .006 ks .05/4, 20 ms frame | 17/40 | 575 | 16.8 | 3.49 |
| predictor PD kp .012 ks .065/3 tdPred 45, 20 ms frame | 39/39 | 352 | 6.9 | 0.75 |
| same, **5 ms frame** | **39/39** | **187** | **0.5** | **0.68** |

5 ms vs 20 ms with the same controller: settle -165 ms [-212, -117], overshoot -6.4 deg [-7.6, -5.2].
Predictor = PD on the angle the pod will reach after `tdPred` ms, integrating a model velocity
(deadband 0.04, 2200 deg/s per power, 550 deg/s cap) over the commands sent in that window.

## Tracking a moving target (1 s ramps, 200 and 400 deg/s, both directions)
All arms lag ~40 ms: |err| ~8 deg at 200 deg/s, ~17 deg at 400 deg/s (12.74 V, n=6 per rate).
With target-rate feed-forward (`ffV 1`) + target lead (`tLead`), 3 interleaved reps, n=6 per rate, 12.64-12.68 V:

| arm | 200 deg/s abs err | 400 deg/s abs err | mean lag 200/400 |
|---|---|---|---|
| no lead, no FF | 8.2 | 18.1 | 8.1 / 18.1 |
| lead 45 ms | 1.8 | 4.9 | 0.9 / 4.5 |
| FF + lead 25 ms | **3.0** | **3.0** | 0.2 / 0.8 |
| FF + lead 40 ms | 3.3 | 3.5 | -2.5 / -2.5 (leads) |

## Other things tried
- Loop rate (loopMs throttle), 4 blocks, 32 steps/arm, 12.62 V: 230 / 100 / 50 Hz settle 219 / 222 / 233 ms,
  no significant difference (cost CIs span 0). Same as the old fleet's result (CLAUDE.md section 7).
- 3 ms vs 5 ms frame: settle 233 vs 256 ms, n.s. 5 ms kept (more margin over a 2.5 ms max pulse).
- tol 0.5 vs 1 deg: final err 0.89 vs 1.10 deg, n.s.
- Profile controller (ctl 1, sqrt braking curve + velocity loop): never beat the predictor PD; 9-10 output reversals/step.
- Encoder wrap glitch: crossing 0/360 the analog output can be sampled mid-transition (352.6 -> 30.9 -> 4.4 deg in
  consecutive samples). Each one produced a 40-170 deg fake 'overshoot' and a real reversal. Fixed by rejecting
  jumps > 25 deg for up to 40 ms (`glitchDeg`, `glitchMs`); 2 caught in 80 steps. The A/B (5 blocks) had no
  glitch-hit step in the unfiltered arm, so it is n.s. — kept because the fault is real.

## Current best (Pod Lab defaults)
frameUs 5000, pred 1, tdPred 45, mDb 0.04, mGain 2200, mSat 550, kp 0.012, kd 0, ks 0.065, ksBand 3, tol 1,
ffV 1, tLead 25, glitchDeg 25. Steps (12.58 V, 40 steps): settled 39/40, settle 208 ms, t90 176 ms,
overshoot 0.1 deg, final err 0.9 deg. t90 is near the hardware floor: ~45 ms dead time + travel at ~550 deg/s.

## Not transferred / caveats
- Bench, pod in the air, one pod. On the floor the contact patch adds friction: ks / mDb will need raising.
- No Servo Power Module: hub 5 V rail. More voltage = faster servo = new mGain/mSat and probably shorter dead time.
- Shipped CoaxialPod has none of this (no predictor, no wrap-glitch reject beyond its median-of-3, 20 ms frame).

## Simulation subagent's recommendations, checked on the pod (2026-12-19, 12.41-12.45 V)
Model + optimizer in `sim/` (plant fit: dead time 25-40 ms + up to one frame, velocity lag 25 ms accel / 6 ms decel,
10.3 ms sensor refresh; replays the recorded 5 ms closed-loop run within ~0.5 deg overshoot, optimistic at 20 ms).
Steps, 5 interleaved blocks, 40 steps/arm:

| arm | settled | settle ms | t90 ms | overshoot | final err |
|---|---|---|---|---|---|
| current (predictor PD kp .012 ks .065/3) | 37/40 | 214 | 179 | 2.0 | 1.01 |
| sim_pd (no predictor, kp .0065 kd .00015 ks .046/1.7 tol 1.1 velWin 9) | **40/40** | **198** | **153** | 1.1 | **0.72** |
| sim_smith (predictor 42 ms, kp .0142 kd .00004 ks .065/0.66 tol .67) | 38/40 | 196 | 182 | 0.3 | 1.00 |

sim_pd - current: cost -108 [-201, -15], final err -0.29 [-0.51, -0.06] deg. sim_smith - current: n.s.
But ramp tracking (3 reps, n=6/rate, 12.42 V) reverses it:

| arm | 200 deg/s abs err | 400 deg/s | output reversals per 1 s ramp (200) |
|---|---|---|---|
| current, FF + lead 25 | 2.1 | 3.6 | 1.3 |
| sim_pd, FF + lead 0 (its best) | 2.4 | 4.1 | 14.7 |
| sim_pd, FF + lead 25 | 3.9 (runs ahead) | 6.7 | 10.3 |
| sim_smith, FF + lead 25 | 7.5 | 6.2 | 17.0 |

The narrow ks band (0.66-1.7 deg) is close to a relay: fine for steps, chatters on a moving target.
**Defaults stay on the predictor PD** (smooth tracking matters while driving); sim_pd is the better pure-step set.

## Four more strategies (2026-12-19, 12.29-12.33 V, bench) — all null, defaults unchanged
Each is 5 interleaved blocks, ~40 steps/arm, against the current defaults.
1. **Gain scheduling** (sim_pd step gains while the target is still, predictor gains while it moves): steps cost +42
   [-58, +141], overshoot +1.0 [+0.5, +1.6] deg; ramps 2.5 / 3.3 deg vs 1.6 / 2.9 at 200 / 400 deg/s. Worse.
   The current defaults did 191 ms settle, 0.11 deg overshoot in this session; sim_pd's earlier step win did not repeat here.
2. **Servo center**: open loop, the deadband is lopsided at a 1500 us center (0.04 power moves 0 / 18 deg in 400 ms,
   + / -) and symmetric at **1510 us** (lowUs 510 / highUs 2510: 13 / 13 deg; 0.05: 27 / 26). The ~15-19 ms slower start
   in the + direction does NOT change with the center (14.5 / 19.1 / 19.2 ms gap at 0 / +5 / +10 us, n=8 per arm),
   so it is in the servo or gear train. Closed loop: cost -5 [-59, +50], final err -0.08 [-0.27, +0.11]. n.s.
3. **Full power, then cut** at the predicted stop (ctl 2, coast 10 or 20 ms): cost +52 [-17, +121] and +4 [-28, +36].
   n.s. — kp .012 already saturates the output above ~33 deg of error, so the PD already is bang-bang where it matters.
4. **Velocity from fresh analog samples only** (velMode 1) vs a 15 ms window, both with kd .0003: cost +1 [-130, +131].
   n.s. Adding kd at all is worse than the default kd 0: cost -129 [-258, -0.4] in favour of kd 0.

Conclusion: on the bench this pod is at its hardware floor (~45 ms dead time, ~550 deg/s, 10 ms sensor). The next
gains are physical: Servo Power Module (speed, dead time), floor load (retune ks), or a faster encoder interface.
