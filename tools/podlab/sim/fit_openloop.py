import json, sys, glob, os
import numpy as np
from scipy.optimize import least_squares

RUNS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'runs')

def load_openloop():
    f = sorted(glob.glob(os.path.join(RUNS, '*-openloop.json')))[-1]
    r = json.load(open(f))['rows']
    t = np.array([x['t_ms'] for x in r]) / 1e3
    u = np.array([x['out'] for x in r])
    a = -np.array([x['unw'] for x in r])
    v = np.array([x['v'] for x in r])
    return t, u, a, v

def fresh(t, a, v):
    keep = np.r_[True, np.diff(v) != 0]
    return t[keep], a[keep]

def seg_model(p, tt, kind, V0, V1):
    L, tau = p
    x = np.zeros_like(tt)
    s = np.clip(tt - L, 0, None)
    dv = V1 - V0
    x = V0 * tt + dv * (s - tau * (1 - np.exp(-s / tau)))
    return x

def main():
    t, u, a, v = load_openloop()
    seg = np.where(np.diff(u) != 0)[0] + 1
    out = []
    prevV = 0.0
    bounds = np.r_[0, seg, len(u)]
    for i in range(len(bounds) - 1):
        s = np.arange(bounds[i], bounds[i + 1])
        if len(s) < 20:
            continue
        tt, aa = t[s] - t[s[0]], a[s]
        m = tt > 0.3
        V1 = np.polyfit(tt[m], aa[m], 1)[0] if m.sum() > 5 else 0.0
        if abs(V1) < 2: V1 = 0.0
        uu = u[s[0]]
        if abs(V1 - prevV) > 40:
            tf, af = fresh(tt, aa, v[s])
            w = tf < 0.35
            tf, af = tf[w], af[w]
            V0 = prevV
            def res(p):
                return seg_model(p, tf, None, V0, V1) - (af - af[0]) + 0 * p[0]
            # include offset: fit a0 too
            def res2(q):
                return seg_model(q[:2], tf, None, V0, V1) + q[2] - af
            q0 = [0.06, 0.03, af[0]]
            sol = least_squares(res2, q0, bounds=([0, 0.002, -1e9], [0.3, 0.3, 1e9]))
            L, tau, a0 = sol.x
            rms = np.sqrt(np.mean(sol.fun ** 2))
            kind = 'start' if prevV == 0 else ('stop' if V1 == 0 else 'chg')
            out.append(dict(u=uu, kind=kind, V0=prevV, V1=V1, L=L, tau=tau, rms=rms))
            print(f"u={uu:+.3f} {kind:5s} V0={prevV:7.1f} V1={V1:7.1f}  L={L*1e3:5.1f} ms tau={tau*1e3:5.1f} ms rms={rms:.2f} deg")
        prevV = V1
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'openloop_fit.json'), 'w'), indent=1)

if __name__ == '__main__':
    main()
