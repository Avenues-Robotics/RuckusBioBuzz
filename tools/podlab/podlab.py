import csv
import io
import json
import math
import os
import random
import statistics as st
import sys
import time
import urllib.parse
import urllib.request

BASE = os.environ.get("PODLAB_URL", "http://192.168.43.1:8080/podlab")
RUNS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs")


def http(path, timeout=5):
    for attempt in range(5):
        try:
            with urllib.request.urlopen(BASE + path, timeout=timeout) as r:
                return r.read().decode()
        except OSError:
            if attempt == 4:
                raise
            time.sleep(0.5 * (attempt + 1))


def state():
    return json.loads(http("/state"))


def cmd(c, **kw):
    kw["c"] = c
    http("/cmd?" + urllib.parse.urlencode(kw))


def set_params(**kw):
    cmd("set", **kw)
    time.sleep(0.15)
    s = state()
    for k, v in kw.items():
        if abs(s["p"][k] - float(v)) > 6e-5:
            raise RuntimeError("param %s did not apply: %s" % (k, s["p"][k]))


def wait_seq(timeout):
    t0 = time.time()
    time.sleep(0.2)
    while time.time() - t0 < timeout:
        if not state()["seqActive"]:
            return
        time.sleep(0.1)
    raise RuntimeError("sequence timeout")


def rows():
    text = http("/rec.csv", timeout=20)
    return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(io.StringIO(text))]


def save(name, data, meta):
    os.makedirs(RUNS, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    path = os.path.join(RUNS, "%s-%s.json" % (stamp, name))
    with open(path, "w") as f:
        json.dump({"meta": meta, "rows": data}, f)
    return path


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def step_metrics(rs, t0, t1, target, start_angle, flip=True, band=2.0):
    seg = [r for r in rs if t0 <= r["t_ms"] < t1]
    if len(seg) < 5:
        return None
    tail_angles = [r["ang"] for r in seg if r["t_ms"] >= t1 - 100] or [seg[-1]["ang"]]
    final_ang = tail_angles[-1]
    goal = target
    if flip and abs(wrap180(target + 180 - final_ang)) < abs(wrap180(target - final_ang)):
        goal = (target + 180) % 360

    def err(a):
        return wrap180(goal - a)

    e0 = err(start_angle)
    size = abs(e0)
    errs = [(r["t_ms"] - t0, err(r["ang"])) for r in seg]
    sign = 1 if e0 >= 0 else -1
    rise10 = rise90 = None
    for t, e in errs:
        progress = 1 - (e * sign) / size if size > 0 else 1
        if rise10 is None and progress >= 0.1:
            rise10 = t
        if rise90 is None and progress >= 0.9:
            rise90 = t
            break
    overshoot = max(0.0, max(-(e * sign) for t, e in errs))
    settle = None
    for i in range(len(errs)):
        if all(abs(e) <= band for _, e in errs[i:]):
            settle = errs[i][0]
            break
    tail = [abs(e) for t, e in errs if t >= (t1 - t0) - 200]
    final = st.mean(tail) if tail else None
    outs = [r["out"] for r in seg]
    reversals = sum(1 for a, b in zip(outs, outs[1:]) if a * b < 0)
    return {
        "size": round(size, 2),
        "long_way": size > 90.5,
        "rise_ms": None if rise10 is None or rise90 is None else round(rise90 - rise10, 1),
        "t90_ms": None if rise90 is None else round(rise90, 1),
        "overshoot_deg": round(overshoot, 2),
        "settle_ms": None if settle is None else round(settle, 1),
        "final_err_deg": None if final is None else round(final, 2),
        "out_reversals": reversals,
    }


def run_steps(targets, dwell_ms, label, params=None, band=2.0):
    if params:
        set_params(**params)
    cmd("rec")
    time.sleep(0.1)
    cmd("seq", v=",".join(str(t) for t in targets), dwell=dwell_ms)
    wait_seq(len(targets) * dwell_ms / 1000 + 5)
    data = rows()
    s = state()
    tgt_changes = []
    for a, b in zip(data, data[1:]):
        if b["tgt"] != a["tgt"] or (not tgt_changes and b["mode"] == 2 and a["mode"] != 2):
            tgt_changes.append((b["t_ms"], b["tgt"], a["ang"]))
    first = next((r for r in data if r["mode"] == 2), None)
    if first and (not tgt_changes or tgt_changes[0][0] != first["t_ms"]):
        idx = data.index(first)
        prev = data[idx - 1]["ang"] if idx > 0 else first["ang"]
        tgt_changes.insert(0, (first["t_ms"], first["tgt"], prev))
    flip = s["p"]["flip"] != 0
    results = []
    for i, (t0, tgt, a0) in enumerate(tgt_changes):
        t1 = tgt_changes[i + 1][0] if i + 1 < len(tgt_changes) else t0 + dwell_ms
        m = step_metrics(data, t0, t1, tgt, a0, flip, band)
        if m:
            m["target"] = tgt
            results.append(m)
    meta = {"label": label, "params": s["p"], "volts": s["volts"], "targets": targets, "dwell": dwell_ms}
    path = save("steps-" + label, data, meta)
    return results, meta, path, data


def summarize(results, min_size=5):
    rs = [r for r in results if r["size"] >= min_size]

    def m(key):
        v = [r[key] for r in rs if r[key] is not None]
        return (round(st.mean(v), 2), round(st.stdev(v), 2) if len(v) > 1 else 0, len(v)) if v else None

    unsettled = sum(1 for r in rs if r["settle_ms"] is None)
    return {
        "n": len(rs),
        "t90_ms": m("t90_ms"),
        "rise_ms": m("rise_ms"),
        "settle_ms": m("settle_ms"),
        "overshoot_deg": m("overshoot_deg"),
        "final_err_deg": m("final_err_deg"),
        "out_reversals": m("out_reversals"),
        "unsettled": unsettled,
        "long_way": sum(1 for r in rs if r.get("long_way")),
    }


def loop_stats(data):
    dts = [r["dt_ms"] for r in data[1:]]
    dts_sorted = sorted(dts)
    return {
        "loop_hz_true": round(1000 / st.mean(dts), 1),
        "dt_mean_ms": round(st.mean(dts), 2),
        "dt_p90_ms": round(dts_sorted[int(0.9 * len(dts))], 2),
    }


def random_targets(n, seed, sizes=(10, 30, 60, 80)):
    rnd = random.Random(seed)
    cur = 0.0
    out = []
    for _ in range(n):
        d = rnd.choice(sizes) * rnd.choice((-1, 1))
        cur = (cur + d) % 360
        out.append(round(cur, 1))
    return out


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "state"
    if what == "state":
        print(json.dumps(state(), indent=1))
    elif what == "idle":
        cmd("idle")
