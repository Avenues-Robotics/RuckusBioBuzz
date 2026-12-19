import podlab as P, time, statistics as st, random, json, math, sys

def cost(r, dwell):
    s = r["settle_ms"] if r["settle_ms"] is not None else dwell * 1.5
    return s + 20 * max(0, r["overshoot_deg"] - 2)

def welch(a, b):
    ma, mb = st.mean(a), st.mean(b)
    va, vb = st.variance(a) / len(a), st.variance(b) / len(b)
    se = math.sqrt(va + vb) or 1e-9
    d = mb - ma
    dfree = (va + vb) ** 2 / ((va ** 2) / (len(a) - 1) + (vb ** 2) / (len(b) - 1)) if va + vb > 0 else 1
    return d, d - 1.96 * se, d + 1.96 * se, d / se

def run_ab(arms, blocks, steps=8, dwell=700, seed=None, sizes=(10, 30, 60, 80), label="ab"):
    rnd = random.Random(seed if seed is not None else int(time.time()))
    results = {name: [] for name in arms}
    loops = {name: [] for name in arms}
    for b in range(blocks):
        tg = P.random_targets(steps, rnd.randint(0, 10 ** 6), sizes)
        order = list(arms)
        rnd.shuffle(order)
        for name in order:
            P.set_params(**arms[name])
            P.cmd("target", v=tg[-1])
            time.sleep(0.6)
            res, meta, path, data = P.run_steps(tg, dwell, "%s-%s" % (label, name))
            res = [r for r in res if r["size"] >= 5]
            for r in res:
                r["block"] = b
                r["cost"] = cost(r, dwell)
            results[name] += res
            loops[name].append(P.loop_stats(data)["loop_hz_true"])
    volts = P.state()["volts"]
    out = {"arms": arms, "results": results, "volts": volts, "loops": loops, "dwell": dwell}
    with open("runs/%s-%s.json" % (time.strftime("%Y%m%d-%H%M%S"), label), "w") as f:
        json.dump(out, f)
    print("volts", volts, "dwell", dwell)
    names = list(arms)
    for name in names:
        rs = results[name]
        sm = P.summarize(rs)
        c = [r["cost"] for r in rs]
        print("%-10s cost %.0f±%.0f  %s  loopHz %.0f" % (name, st.mean(c), st.stdev(c), json.dumps(sm), st.mean(loops[name])))
    base = names[0]
    for name in names[1:]:
        for key in ("cost", "overshoot_deg", "final_err_deg"):
            a = [r[key] for r in results[base]]
            b = [r[key] for r in results[name]]
            d, lo, hi, t = welch(a, b)
            print("  %s - %s %s: %+.2f [%+.2f, %+.2f] t=%.2f" % (name, base, key, d, lo, hi, t))
        a = [r["settle_ms"] is not None for r in results[base]]
        b = [r["settle_ms"] is not None for r in results[name]]
        print("  settled %d/%d vs %d/%d" % (sum(a), len(a), sum(b), len(b)))
    return out

if __name__ == "__main__":
    spec = json.loads(sys.argv[1])
    run_ab(spec["arms"], spec.get("blocks", 4), spec.get("steps", 8), spec.get("dwell", 700), label=spec.get("label", "ab"))
