# Mechanism Tuner v2 - task for a Claude session

Robot: v2 (pollen only). Page: http://192.168.43.1:8080/tuner. OpMode: **Mechanism Tuner v2**
(Diagnostics). It idles until commanded, so you may INIT + START it yourself (CLAUDE.md rule 5).
Laptop tool: `tools/mechtune/tuner.py`. Every step trial is appended to
`tools/mechtune/runs/tuner_trials.jsonl` with its gains and battery volts.

Before anything moves: `tuner.py check` must say live + started, and nothing listed as missing
for the mechanism you are tuning. The tuner stops everything if nothing has talked to it for 30 s;
`tuner.py` keeps it alive while a step runs. Ask the operator (banner or chat) before spinning the
flywheel with pollen loaded or moving the turret for the first time in a session.

Rules from CLAUDE.md section 8 apply: report n, spread and volts; never present an estimate as measured;
one change per test; values reach the code only through `tuner.py export --write`, then build and
commit each value with its evidence.

## Flywheel (hub velocity PIDF, `SystemConstants.Flywheel.POLLEN_PIDF`)

1. **F first.** With P = I = D = 0, run `flystep --from 0 --to <match speed>` and raise F until the
   steady error is within about 1%. F alone should get there; P only fixes what F misses.
2. **P.** Add P in steps (roughly x1.5 each). Stop when the step shows overshoot above about 3% or
   the steady-state noise (`noise_pp`) grows. Use steps of 1200 -> 1800 and 1800 -> 1200 both.
3. **I/D.** Leave at 0 unless a steady error remains with F right (I) or overshoot cannot be
   removed with P (D). Say why if you add either.
4. **Shot recovery** is what matters for rapid fire. Ask the operator to load pollen, then fire
   single shots from the Shot table tab (or `cmd cmd=shoot`) and read `tuner.py shots`: the "dip"
   column is the lowest speed after the gate opened. Compare gain sets on dip depth and on time
   back to within 2% (from `rec` on during a shot). At least 5 shots per gain set, interleaved.
5. Repeat the best set at the end of the session: battery sag changes F.

Report per trial: from, to, rise_ms, overshoot_pct, settle_ms, steady_error, noise_pp, volts.

## Turret (motor + encoder PID, `SystemConstants.Turret`, code in `systems/Turret`)

Prerequisites (operator, on the Turret tab): **Zero here** with the turret forward, **Set scale**
after whole turns (TICKS_PER_DEG), and **Mark min / Mark max** at the wire limits. Without the scale the
turret refuses closed loop. Check `state turret` and the MIN/MAX in `state tunables` before stepping.

The controller, every loop:
`power = KP*error + KPV*(targetRate - turretRate) + KV*targetRate + KI*integral (+ KS*sign(error) outside AIM_TOL_DEG)`.
targetRate is how fast the aim point moves (deg/s): in a match, the robot's spin and travel seen from
the turret; in the tuner, the ramp speed. On steps targetRate is 0, so KPV acts like a D term there.

1. **KS** (static friction): KP small (0.01), KPV 0, KV 0. Raise KS until 5 deg steps start moving
   promptly but the turret does not buzz while holding.
2. **KP**: raise until 30 deg steps overshoot by about 5%, then back off 20%.
3. **KPV**: add to remove the overshoot on 60 deg steps. Too much shows as noise in `noise_pp`.
4. **KV** (moving target), with `turretramp`: start at 0 and raise until `lag_deg` on 90 deg/s ramps
   is near 0 without going negative (the turret running ahead). A first guess: the power the turret
   needs per deg/s, e.g. if 0.3 power spins it about 300 deg/s, KV is about 0.001. Then check
   30 and 180 deg/s ramps; `end_overshoot_deg` must stay small (the target stops dead at the end).
   If lag is still there with KV right, raise KPV a little and re-check the 60 deg steps.
5. **KI** only if a steady error above AIM_TOL_DEG (0.5) remains. Keep I_LIMIT small.
6. **MAX_POWER**: raise only if 60 deg steps are too slow and the wires allow it.

Step both directions (`--from 0 --to 30`, `--from 30 --to 0`), small (5) and large (60), at least
3 repeats per gain set, interleaved. Target: settle within 1 deg in under about 300 ms for 30 deg
(estimate - set the real target from what the shooter needs).

Report per trial: from, to, rise_ms, overshoot_pct, settle_ms, steady_error, noise_pp, volts.

Ramps: `tuner.py turretramp --from -60 --to 60 --rate 90` and back (`--from 60 --to -60`), rates 30,
90 and 180 deg/s, inside MIN_DEG / MAX_DEG, at least 3 repeats per gain set, interleaved with steps
so a KV change that hurts the steps shows. Report per ramp: rate, lag_deg, lag_ms, worst_miss_deg,
rate_error, end_overshoot_deg, volts. The ramp only checks the turret's own control; that the match
targetRate has the right sign (the robot's spin from Pinpoint) is checked later on the floor, not here.

## Finish

`tuner.py export` (dry run) and show the operator the changed values. Only with their OK:
`tuner.py export --write`, build, commit per mechanism with the trial numbers in the message.
