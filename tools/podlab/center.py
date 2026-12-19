import podlab as P, time, statistics as st, random, json

def pulses(seq, dwell):
    P.cmd("rec"); time.sleep(0.05)
    P.cmd("pseq", v=",".join(map(str, seq)), dwell=dwell)
    P.wait_seq(len(seq) * dwell / 1000 + 4)
    d = P.rows()
    segs = []; cur = None
    for r in d:
        if r["mode"] != 1: continue
        if cur is None or r["out"] != cur[0]: cur = [r["out"], []]; segs.append(cur)
        cur[1].append(r)
    return segs

def run(off):
    P.set_params(lowUs=500 + off, highUs=2500 + off, frameUs=5000)
    time.sleep(0.3)
    lat = []
    for o, rs in pulses([0.3, 0, -0.3, 0] * 2, 300):
        if o == 0: continue
        u0 = rs[0]["unw"]
        lat.append((o, next((r["t_ms"] - rs[0]["t_ms"] for r in rs if abs(r["unw"] - u0) > 5), None)))
    moves = []
    for o, rs in pulses([0.03, 0, -0.03, 0, 0.04, 0, -0.04, 0, 0.05, 0, -0.05, 0], 400):
        if o == 0: continue
        moves.append((o, round(abs(rs[-1]["unw"] - rs[0]["unw"]), 1)))
    return lat, moves

arms = [0, 5, 10]
rnd = random.Random(11)
res = {a: {"lat": [], "moves": []} for a in arms}
for b in range(4):
    order = arms[:]; rnd.shuffle(order)
    for a in order:
        lat, moves = run(a)
        res[a]["lat"] += lat; res[a]["moves"] += moves
P.set_params(lowUs=500, highUs=2500)
json.dump({str(k): v for k, v in res.items()}, open("runs/%s-center.json" % time.strftime("%Y%m%d-%H%M%S"), "w"))
print("volts", P.state()["volts"])
for a in arms:
    pos = [t for o, t in res[a]["lat"] if o > 0 and t]; neg = [t for o, t in res[a]["lat"] if o < 0 and t]
    line = "offset %+3d us  t5 +%.1f±%.1f  -%.1f±%.1f  gap %.1f |" % (a, st.mean(pos), st.stdev(pos), st.mean(neg), st.stdev(neg), st.mean(pos) - st.mean(neg))
    for p in (0.03, 0.04, 0.05):
        for sgn in (1, -1):
            m = [mv for o, mv in res[a]["moves"] if abs(o - sgn * p) < 1e-9]
            line += " %+.2f:%.0f" % (sgn * p, st.mean(m))
    print(line)
