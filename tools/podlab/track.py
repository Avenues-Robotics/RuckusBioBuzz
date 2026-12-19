import podlab as P, time, statistics as st, random, json, sys

def ramp(rate, sign, dur=1.0, step_ms=10):
    s = P.state()
    a0 = s["angle"]
    n = int(dur * 1000 / step_ms)
    tg = [round((a0 + sign * rate * (i + 1) * step_ms / 1000) % 360, 2) for i in range(n)]
    P.cmd("target", v=a0); time.sleep(0.4)
    P.cmd("rec"); time.sleep(0.05)
    P.cmd("seq", v=",".join(map(str, tg)), dwell=step_ms)
    P.wait_seq(dur + 4)
    time.sleep(0.3)
    d = P.rows()
    mv = [r for r in d if r["mode"] == 2]
    t0 = next(r["t_ms"] for r in mv if r["tgt"] != mv[0]["tgt"]) if mv else 0
    errs = [abs(P.wrap180(r["tgt"] - r["ang"])) for r in d if t0 + 200 <= r["t_ms"] <= t0 + dur * 1000]
    lag = [sign * P.wrap180(r["tgt"] - r["ang"]) for r in d if t0 + 200 <= r["t_ms"] <= t0 + dur * 1000]
    outs = [r["out"] for r in d if t0 <= r["t_ms"] <= t0 + dur * 1000]
    rev = sum(1 for a, b in zip(outs, outs[1:]) if a * b < 0)
    return {"rate": rate, "sign": sign, "mean_abs_err": st.mean(errs), "p95": sorted(errs)[int(0.95 * len(errs))], "mean_lag": st.mean(lag), "out_reversals": rev}

if __name__ == "__main__":
    arms = json.loads(sys.argv[1]); reps = int(sys.argv[2])
    rnd = random.Random(3)
    res = {k: [] for k in arms}
    for b in range(reps):
        for rate in (200, 400):
            for sign in (1, -1):
                order = list(arms); rnd.shuffle(order)
                for k in order:
                    P.set_params(**arms[k])
                    res[k].append(ramp(rate, sign))
    json.dump({"arms": arms, "res": res, "volts": P.state()["volts"]}, open("runs/%s-track.json" % time.strftime("%Y%m%d-%H%M%S"), "w"))
    print("volts", P.state()["volts"])
    for k in arms:
        for rate in (200, 400):
            rr = [r for r in res[k] if r["rate"] == rate]
            print("%-8s %d deg/s n=%d |err| %.2f±%.2f p95 %.2f lag %.2f rev %.1f" % (k, rate, len(rr), st.mean(r["mean_abs_err"] for r in rr), st.stdev([r["mean_abs_err"] for r in rr]), st.mean(r["p95"] for r in rr), st.mean(r["mean_lag"] for r in rr), st.mean(r["out_reversals"] for r in rr)))
