import json, os, sys, math, time
import numpy as np
from multiprocessing import Pool
from scipy.optimize import differential_evolution
from podsim import simulate, closed, flip_err, HERE

R = json.load(open(os.path.join(HERE, 'fit_result.json')))
STEPS = [10.0, 30.0, 60.0, 89.0]
HORIZON = 1.0

SPACES = {
    'ctl0': [('kp', 0.001, 0.03), ('kd', 0.0, 0.0006), ('ks', 0.0, 0.12), ('ksBand', 0.5, 10.0),
             ('tol', 0.5, 1.8), ('velWinMs', 8.0, 40.0)],
    'ctl1': [('vMaxDegS', 200.0, 600.0), ('aDec', 500.0, 20000.0), ('db', 0.0, 0.08), ('slope', 0.0002, 0.0012),
             ('kvp', 0.0, 0.002), ('kp', 0.0, 0.02), ('td', 0.0, 100.0), ('tol', 0.5, 1.8), ('velWinMs', 8.0, 40.0)],
    'ctl0smith': [('kp', 0.001, 0.03), ('kd', 0.0, 0.0006), ('ks', 0.0, 0.12), ('ksBand', 0.5, 10.0),
                  ('tol', 0.5, 1.8), ('velWinMs', 8.0, 40.0), ('smithMs', 0.0, 100.0)],
    'ctl1smith': [('vMaxDegS', 200.0, 600.0), ('aDec', 500.0, 20000.0), ('db', 0.0, 0.08), ('slope', 0.0002, 0.0012),
                  ('kvp', 0.0, 0.002), ('kp', 0.0, 0.02), ('tol', 0.5, 1.8), ('velWinMs', 8.0, 40.0), ('smithMs', 0.0, 100.0)],
}
FIXED = {'ctl0': dict(ctl=0.0), 'ctl1': dict(ctl=1.0), 'ctl0smith': dict(ctl=0.0, smith=1.0), 'ctl1smith': dict(ctl=1.0, smith=1.0)}


def plants(frame):
    k = '20' if frame == 20000 else '5'
    base = dict(R['P'])
    base['Dp'] = R['D']['Dp' + k]
    base['Dn'] = R['D']['Dn' + k]
    slow = dict(base, Dp=base['Dp'] + 0.008, Dn=base['Dn'] + 0.008, tau_acc=base['tau_acc'] * 1.2,
                brk_p=base.get('brk_p', 0) + 0.005, vscale=0.95)
    fast = dict(base, Dp=base['Dp'] - 0.005, Dn=base['Dn'] - 0.005, vscale=1.05)
    return [base, slow, fast]


_DT = {}


def dtpool(frame):
    if frame not in _DT:
        _DT[frame] = closed(frame)['dt']
    return _DT[frame]


def run_step(P, prm, frame, size, sign, seed):
    x0 = (37.0 + 61.0 * seed) % 360
    tgt = (x0 + sign * size) % 360
    r = simulate(P, prm, [tgt], HORIZON, frame / 1e6, seed=seed, x0=x0, dt_pool=dtpool(frame), t_pre=0.03)
    m = ~np.isnan(r['tgt'])
    t = r['t'][m] - r['t'][m][0]
    e = flip_err(r['tgt'][m], r['ang'][m])
    ex = flip_err(r['tgt'][m], r['x'][m] % 360)
    opp = -np.sign(e[0]) * ex
    opp = opp[np.abs(ex) < 60]
    over = max(0.0, float(opp.max())) if len(opp) else 0.0
    bad = np.where(np.abs(ex) > 2.0)[0]
    st = 0.0 if len(bad) == 0 else (float(t[bad[-1] + 1]) if bad[-1] + 1 < len(t) else HORIZON)
    tail = t > HORIZON - 0.2
    return st, over, float(np.mean(np.abs(ex[tail])))


def evaluate(prm, frame, seeds=(0, 1), which=None):
    res = []
    pl = plants(frame)
    if which is not None:
        pl = [pl[which]]
    for P in pl:
        for size in STEPS:
            for sg in (1, -1):
                for s in seeds:
                    res.append((size,) + run_step(P, prm, frame, size, sg, s))
    return res


def cost_of(res):
    c = 0.0
    for size, st, over, fin in res:
        c += st + (2.0 if st > 0.6 else 0.0) + 0.05 * max(0.0, over - 3.0)
    return c / len(res)


def make_prm(name, x):
    prm = dict(FIXED[name])
    for (k, lo, hi), v in zip(SPACES[name], x):
        prm[k] = float(v)
    return prm


class Obj:
    def __init__(self, name, frame):
        self.name, self.frame = name, frame

    def __call__(self, x):
        return cost_of(evaluate(make_prm(self.name, x), self.frame))


def report(name, frame, prm, label):
    out = {}
    for which, tag in ((0, 'nominal'), (1, 'slow'), (2, 'fast')):
        res = evaluate(prm, frame, seeds=(0, 1, 2, 3), which=which)
        by = {}
        for size, st, over, fin in res:
            by.setdefault(size, []).append((st, over, fin))
        out[tag] = {str(int(s)): dict(settle_ms=round(1e3 * float(np.mean([a[0] for a in v])), 0),
                                      settle_max_ms=round(1e3 * float(np.max([a[0] for a in v])), 0),
                                      over=round(float(np.mean([a[1] for a in v])), 2),
                                      over_max=round(float(np.max([a[1] for a in v])), 2),
                                      final=round(float(np.mean([a[2] for a in v])), 2)) for s, v in by.items()}
        out[tag]['cost'] = round(cost_of(res), 4)
    return out


def main():
    names = sys.argv[1].split(',') if len(sys.argv) > 1 else ['ctl0', 'ctl1']
    frames = [int(f) for f in sys.argv[2].split(',')] if len(sys.argv) > 2 else [20000, 5000]
    maxiter = int(os.environ.get('MAXITER', '40'))
    results = {}
    path = os.path.join(HERE, 'opt_results.json')
    if os.path.exists(path):
        results = json.load(open(path))
    with Pool(int(os.environ.get('WORKERS', '20'))) as pool:
        for frame in frames:
            for name in names:
                t0 = time.time()
                bounds = [(lo, hi) for k, lo, hi in SPACES[name]]
                sol = differential_evolution(Obj(name, frame), bounds, maxiter=maxiter, popsize=12, seed=1,
                                             workers=pool.map, updating='deferred', polish=False, tol=1e-4)
                prm = make_prm(name, sol.x)
                rep = report(name, frame, prm, name)
                key = '%s@%d' % (name, frame)
                results[key] = dict(cost=float(sol.fun), params=prm, report=rep, secs=time.time() - t0)
                print(key, 'cost', round(sol.fun, 4), json.dumps({k: round(v, 5) for k, v in prm.items()}), flush=True)
                print('   nominal', json.dumps(rep['nominal']), flush=True)
                json.dump(results, open(path, 'w'), indent=1)


if __name__ == '__main__':
    main()
