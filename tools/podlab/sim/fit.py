import json, math, os, sys
import numpy as np
from scipy.optimize import minimize
from podsim import openloop, closed, vss, VSS_U, VSS_V, HERE

H = 0.0005


def grid_cmd(d, frame, t_end=None):
    t0, t1 = d['t'][0] - 0.3, (d['t'][-1] if t_end is None else t_end)
    g = np.arange(t0, t1, H)
    return g


def replay_v(d, P, Dp, Dn, frame, t_end=None):
    g = grid_cmd(d, frame, t_end)
    tw, uw = d['t'], d['out']
    lag = frame / 2.0
    ip = np.searchsorted(tw, g - Dp - lag, side='right') - 1
    inn = np.searchsorted(tw, g - Dn - lag, side='right') - 1
    up = np.where(ip >= 0, uw[np.clip(ip, 0, None)], 0.0)
    un = np.where(inn >= 0, uw[np.clip(inn, 0, None)], 0.0)
    vs = P['vscale']
    vp = np.interp(up, VSS_U, VSS_V) * vs
    vn = np.interp(un, VSS_U, VSS_V) * vs
    ea = 1 - math.exp(-H / P['tau_acc'])
    ed = 1 - math.exp(-H / P['tau_dec'])
    v = 0.0
    rest = 0.0
    bp, bn = P.get('brk_p', 0.0), P.get('brk_n', 0.0)
    out = np.empty(len(g))
    for i in range(len(g)):
        if v > 1.0:
            tg = vp[i]
        elif v < -1.0:
            tg = vn[i]
        else:
            tg = vp[i] if vp[i] > 0 else (vn[i] if vn[i] < 0 else 0.0)
            if tg != 0.0:
                rest += H
                if rest < (bp if tg > 0 else bn):
                    tg = 0.0
            else:
                rest = 0.0
        if abs(v) > 1.0:
            rest = 0.0
        if abs(tg) > abs(v) and tg * v >= 0:
            v += (tg - v) * ea
        else:
            v += (tg - v) * ed
        out[i] = v
    x = np.cumsum(out) * H
    return g, x


def residuals(d, P, Dp, Dn, frame, horizon=0.15, every=0.05):
    g, x = replay_v(d, P, Dp, Dn, frame)
    keep = np.r_[True, np.diff(d['v']) != 0]
    tf, af = d['t'][keep], d['unw'][keep]
    xs = np.interp(tf, g, x)
    res = []
    last = -1e9
    for i in range(len(tf)):
        if tf[i] - last < every:
            continue
        last = tf[i]
        j = i + 1
        while j < len(tf) and tf[j] - tf[i] <= horizon:
            res.append((xs[j] - xs[i]) - (af[j] - af[i]))
            j += 1
    r = np.array(res)
    return r[np.abs(r) < 40]


def unpack(q):
    P = dict(tau_acc=q[0], tau_dec=q[1], vscale=q[2])
    if len(q) > 7:
        P['brk_p'] = q[7]
        P['brk_n'] = q[8]
    return P, dict(Dp20=q[3], Dn20=q[4], Dp5=q[5], Dn5=q[6])


LAT_DETECT = 0.0074


def latency_pred(P, Dp, Dn, frame, p):
    t = np.arange(-0.05, 0.4, 0.001) + 0.0
    d = dict(t=np.array([-0.3, 0.0]), out=np.array([0.0, p]))
    g, x = replay_v(dict(t=np.array([-0.3, 0.0]), out=np.array([0.0, p]), v=None), P, Dp, Dn, frame, t_end=0.4)
    ax = np.abs(x - x[0])
    r = []
    for th in (1.5, 5.0, 15.0):
        k = np.argmax(ax >= th)
        r.append(g[k] + LAT_DETECT if ax[k] >= th else 1.0)
    return np.array(r)


def latency_meas():
    import glob
    f = sorted(glob.glob(os.path.join(HERE, '..', 'runs', '*-latency.json')))[-1]
    d = json.load(open(f))
    out = {}
    for arm, L in d['arms'].items():
        for s in (1, -1):
            X = [x for x in L if np.sign(x['p']) == s]
            out[(int(float(arm)), s)] = np.array([np.median([x[k] for x in X]) for k in ('t1.5', 't5', 't15')]) / 1e3
    return out


def main():
    OL = openloop()
    C20 = closed(20000)
    C5 = closed(5000)

    def cost(q, verbose=False):
        if min(q[:7]) <= 0.001 or min(q) < 0:
            return 1e9
        P, D = unpack(q)
        r1 = residuals(OL, P, D['Dp20'], D['Dn20'], 0.02)
        r2 = residuals(C20, P, D['Dp20'], D['Dn20'], 0.02)
        r3 = residuals(C5, P, D['Dp5'], D['Dn5'], 0.005)
        rms = [float(np.sqrt(np.mean(r ** 2))) for r in (r1, r2, r3)]
        lat = []
        for (fr, sg), m in LAT.items():
            if fr not in (20000, 5000):
                continue
            k = '20' if fr == 20000 else '5'
            pr = latency_pred(P, D['Dp' + k], D['Dn' + k], fr / 1e6, 0.3 * sg)
            lat.append((pr - m) * 1e3)
        lat_rms = float(np.sqrt(np.mean(np.array(lat) ** 2)))
        if verbose:
            return rms + [lat_rms]
        return sum(rms) + W_LAT * lat_rms / 10.0

    LAT = latency_meas()
    W_LAT = float(os.environ.get('W_LAT', '1.0'))
    q0 = np.array([0.025, 0.006, 1.0, 0.040, 0.035, 0.025, 0.025, 0.010, 0.000])
    print('start', cost(q0, True))
    sol = minimize(cost, q0, method='Nelder-Mead', options=dict(maxiter=600, xatol=1e-4, fatol=1e-3))
    P, D = unpack(sol.x)
    rms = cost(sol.x, True)
    print('fit', P, D, 'rms openloop/cl20/cl5 (deg, 150ms horizon) + latency (ms) =', rms)
    for (fr, sg), m in sorted(LAT.items()):
        if fr in (20000, 5000):
            k = '20' if fr == 20000 else '5'
            print('latency', fr, sg, 'meas', np.round(m * 1e3, 1), 'pred', np.round(latency_pred(P, D['Dp' + k], D['Dn' + k], fr / 1e6, 0.3 * sg) * 1e3, 1))
    json.dump(dict(P=P, D=D, rms=rms), open(os.path.join(HERE, os.environ.get('FIT_OUT', 'fit_result.json')), 'w'), indent=1)


if __name__ == '__main__':
    main()
