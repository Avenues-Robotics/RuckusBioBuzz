#!/usr/bin/env python3
"""Laptop side of Mechanism Tuner v2 (http://192.168.43.1:8080/tuner).

  python tools/mechtune/tuner.py check
  python tools/mechtune/tuner.py state [key]
  python tools/mechtune/tuner.py cmd cmd=fly value=1800
  python tools/mechtune/tuner.py set Turret.KP 0.03
  python tools/mechtune/tuner.py flystep --from 1200 --to 1800 [--hold 2.5]
  python tools/mechtune/tuner.py turretstep --from 0 --to 30 [--hold 1.5]
  python tools/mechtune/tuner.py turretramp --from -60 --to 60 --rate 90
  python tools/mechtune/tuner.py shots
  python tools/mechtune/tuner.py export [--write]
"""
import argparse
import json
import os
import re
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

ROBOT = os.environ.get("TUNER_URL", "http://192.168.43.1:8080")
REPO = Path(__file__).resolve().parents[2]
CONSTANTS = REPO / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SystemConstants.java"
REGRESSION = REPO / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/modules/HoodRegression.java"
TRIALS = REPO / "tools/mechtune/runs/tuner_trials.jsonl"


def get(path):
    with urllib.request.urlopen(ROBOT + path, timeout=3) as r:
        return r.read().decode()


def state():
    return json.loads(get("/tuner/state"))


def cmd(**params):
    get("/tuner/cmd?" + urllib.parse.urlencode({k: str(v) for k, v in params.items()}))


def wait_for(test, seconds):
    end = time.time() + seconds
    while time.time() < end:
        s = state()
        if test(s):
            return s
        time.sleep(0.05)
    return None


def recording():
    lines = get("/tuner/rec.csv").strip().splitlines()
    head = lines[0].split(",")
    return [dict(zip(head, map(float, line.split(",")))) for line in lines[1:]]


def keep_alive_sleep(seconds):
    end = time.time() + seconds
    while time.time() < end:
        state()
        time.sleep(0.1)


def step_metrics(rows, key, target_key, start, end, band):
    begin = next((r for r in rows if abs(r[target_key] - end) < 0.01), None)
    if begin is None:
        return {"error": "no step in the recording"}
    after = [r for r in rows if r["t"] >= begin["t"]]
    span = end - start
    direction = 1 if span > 0 else -1

    def time_to(fraction):
        level = start + fraction * span
        hit = next((r for r in after if direction * (r[key] - level) >= 0), None)
        return None if hit is None else hit["t"] - begin["t"]

    values = [r[key] for r in after]
    peak = max(values) if direction > 0 else min(values)
    settle = 0.0
    for i in range(len(after) - 1, -1, -1):
        if abs(after[i][key] - end) > band:
            settle = after[i + 1]["t"] - begin["t"] if i + 1 < len(after) else None
            break
    tail = [r[key] - end for r in after if r["t"] > after[-1]["t"] - 0.3]
    t10, t90 = time_to(0.1), time_to(0.9)
    return {
        "rise_ms": None if t10 is None or t90 is None else round((t90 - t10) * 1000),
        "overshoot_pct": round(100 * direction * (peak - end) / abs(span), 1),
        "settle_ms": None if settle is None else round(settle * 1000),
        "steady_error": round(sum(tail) / max(1, len(tail)), 2),
        "noise_pp": round(max(tail) - min(tail), 2) if tail else None,
        "volts": round(after[0]["volts"], 2),
    }


def log_trial(kind, gains, args, metrics):
    TRIALS.parent.mkdir(parents=True, exist_ok=True)
    row = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "from": args.start, "to": args.end, "gains": gains, **metrics}
    with TRIALS.open("a") as f:
        f.write(json.dumps(row) + "\n")
    print(json.dumps(row))


def flystep(args):
    cmd(cmd="fly", value=args.start)
    if not wait_for(lambda s: abs(s["fly"]["speed"] - args.start) < 0.02 * max(1, args.start), 6):
        print("flywheel never reached", args.start)
    keep_alive_sleep(0.5)
    cmd(cmd="rec", value="on")
    keep_alive_sleep(0.2)
    cmd(cmd="fly", value=args.end)
    keep_alive_sleep(args.hold)
    cmd(cmd="rec", value="off")
    keep_alive_sleep(0.3)
    t = state()["tunables"]
    gains = {k.split(".")[-1]: float(t[k]) for k in t if k.startswith("Flywheel.POLLEN_PIDF.")}
    band = max(20, 0.02 * abs(args.end))
    log_trial("flystep", gains, args, step_metrics(recording(), "flyVel", "flyTarget", args.start, args.end, band))
    if args.off:
        cmd(cmd="fly", value=0)


def turret_gains():
    t = state()["tunables"]
    return {k: float(t["Turret." + k]) for k in ("KP", "KPV", "KV", "KI", "KS", "MAX_POWER")}


def ramp_metrics(rows, end, rate):
    moving = [r for r in rows if r["turretTargetRate"] != 0]
    if not moving:
        return {"error": "no ramp in the recording"}
    direction = 1 if moving[0]["turretTargetRate"] > 0 else -1
    steady = [r for r in moving if r["t"] >= moving[0]["t"] + 0.25]
    lags = [direction * (r["turretTarget"] - r["turretDeg"]) for r in steady]
    rate_errors = [direction * (r["turretTargetRate"] - r["turretRate"]) for r in steady]
    after = [r for r in rows if r["t"] > moving[-1]["t"]]
    lag = sum(lags) / max(1, len(lags))
    return {
        "rate": rate,
        "lag_deg": round(lag, 2),
        "lag_ms": round(1000 * lag / rate),
        "worst_miss_deg": round(max(lags, key=abs), 2) if lags else None,
        "rate_error": round(sum(rate_errors) / max(1, len(rate_errors)), 1),
        "end_overshoot_deg": round(max(direction * (r["turretDeg"] - end) for r in after), 2) if after else None,
        "volts": round(rows[0]["volts"], 2),
    }


def turretramp(args):
    cmd(cmd="turret", value=args.start)
    if not wait_for(lambda s: s["turret"].get("atTarget"), 4):
        print("turret never settled at", args.start)
    keep_alive_sleep(0.3)
    cmd(cmd="rec", value="on")
    keep_alive_sleep(0.2)
    cmd(cmd="turretRamp", value=args.end, rate=args.rate)
    keep_alive_sleep(abs(args.end - args.start) / args.rate + args.hold)
    cmd(cmd="rec", value="off")
    keep_alive_sleep(0.3)
    log_trial("turretramp", turret_gains(), args, ramp_metrics(recording(), args.end, args.rate))


def turretstep(args):
    cmd(cmd="turret", value=args.start)
    if not wait_for(lambda s: s["turret"].get("atTarget"), 4):
        print("turret never settled at", args.start)
    keep_alive_sleep(0.3)
    cmd(cmd="rec", value="on")
    keep_alive_sleep(0.2)
    cmd(cmd="turret", value=args.end)
    keep_alive_sleep(args.hold)
    cmd(cmd="rec", value="off")
    keep_alive_sleep(0.3)
    log_trial("turretstep", turret_gains(), args, step_metrics(recording(), "turretDeg", "turretTarget", args.start, args.end, 1.0))


def shots(_):
    print(f"{'#':>4} {'dist':>6} {'setpt':>6} {'gate':>6} {'dip':>6} {'hood':>5}  result")
    for s in state()["shots"]:
        print(f"{s['id']:>4} {s['distance'] or 0:>6.1f} {s['target']:>6.0f} {s['speed']:>6.0f} {s['min']:>6.0f} {s['hood'] or 0:>5.1f}  {s['result']}")


def java_value(text):
    if text in ("true", "false"):
        return text
    try:
        float(text)
        return text
    except ValueError:
        return json.dumps(text)


def splice_field(source, owner, field, value):
    block = re.search(r"public static class " + owner + r" \{.*?\n    \}", source, re.S)
    if not block:
        raise SystemExit(f"class {owner} not found in SystemConstants.java")
    pattern = re.compile(r"(public static \w+ " + field + r"\s*=\s*)([^;]+);")
    inner, count = pattern.subn(lambda m: m.group(1) + value + ";", block.group(0), count=1)
    if count == 0:
        raise SystemExit(f"{owner}.{field} not found in SystemConstants.java")
    return source[:block.start()] + inner + source[block.end():]


def read(path):
    with open(path, encoding="utf-8", newline="") as f:
        return f.read()


def write(path, text):
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(text)


def export(args):
    s = state()
    now, initial = s["tunables"], s["initial"]
    changed = {k: now[k] for k in now if now[k] != initial.get(k)}
    if not changed and not s["table"]:
        print("nothing changed since INIT")
        return
    source = read(CONSTANTS)
    pidf = {}
    for key, value in changed.items():
        print(f"{key}: {initial.get(key)} -> {value}")
        parts = key.split(".")
        if len(parts) == 3:
            pidf[parts[1]] = parts[0]
        else:
            source = splice_field(source, parts[0], parts[1], java_value(value))
    for field, owner in pidf.items():
        p = [now[f"{owner}.{field}.{c}"] for c in "PIDF"]
        source = splice_field(source, owner, field, "new PIDFCoefficients(" + ", ".join(p) + ")")
    table = "{\n" + "".join("            {" + ", ".join(f"{x:g}" for x in row) + "},\n" for row in s["table"]) + "    }"
    if s["table"]:
        print("HoodRegression.TABLE:\n    " + table)
    if not args.write:
        print("\ndry run - add --write to change SystemConstants.java / HoodRegression.java")
        return
    write(CONSTANTS, source)
    if s["table"]:
        reg = read(REGRESSION)
        reg = re.sub(r"public static double\[\]\[\] TABLE = .*?;", lambda m: "public static double[][] TABLE = " + table + ";", reg, count=1, flags=re.S)
        write(REGRESSION, reg)
    print("written. Build, then commit each value with its evidence.")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="what", required=True)
    sub.add_parser("check")
    st = sub.add_parser("state")
    st.add_argument("key", nargs="?")
    c = sub.add_parser("cmd")
    c.add_argument("params", nargs="+")
    se = sub.add_parser("set")
    se.add_argument("key")
    se.add_argument("value")
    for name, hold in (("flystep", 2.5), ("turretstep", 1.5)):
        p = sub.add_parser(name)
        p.add_argument("--from", dest="start", type=float, required=True)
        p.add_argument("--to", dest="end", type=float, required=True)
        p.add_argument("--hold", type=float, default=hold)
        p.add_argument("--off", action="store_true")
    ramp = sub.add_parser("turretramp")
    ramp.add_argument("--from", dest="start", type=float, required=True)
    ramp.add_argument("--to", dest="end", type=float, required=True)
    ramp.add_argument("--rate", type=float, required=True)
    ramp.add_argument("--hold", type=float, default=1.0)
    sub.add_parser("shots")
    ex = sub.add_parser("export")
    ex.add_argument("--write", action="store_true")
    args = ap.parse_args()

    try:
        if args.what == "check":
            s = state()
            print("live" if s.get("live") else "NOT live", "| started" if s.get("started") else "| INIT", "|", s.get("message"))
            if s.get("missing"):
                print("missing from the config:", s["missing"])
            if s.get("live"):
                print(f"battery {s['volts']:.2f} V")
        elif args.what == "state":
            s = state()
            print(json.dumps(s.get(args.key) if args.key else s, indent=1))
        elif args.what == "cmd":
            cmd(**dict(p.split("=", 1) for p in args.params))
        elif args.what == "set":
            cmd(cmd="set", key=args.key, value=args.value)
        elif args.what == "flystep":
            flystep(args)
        elif args.what == "turretstep":
            turretstep(args)
        elif args.what == "turretramp":
            turretramp(args)
        elif args.what == "shots":
            shots(args)
        elif args.what == "export":
            export(args)
    except OSError as e:
        sys.exit(f"robot not reachable at {ROBOT}: {e}")


if __name__ == "__main__":
    main()
