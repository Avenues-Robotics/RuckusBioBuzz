import json, os, sys
import numpy as np
from podsim import closed, simulate, step_metrics, HERE


def plant_for(R, frame):
    P = dict(R['P'])
    k = '20' if frame == 20000 else '5'
    P['Dp'] = R['D']['Dp' + k]
    P['Dn'] = R['D']['Dn' + k]
    return P


def summarize(ms, skip_first=True):
    ms = ms[1:] if skip_first else ms
    over = np.array([m['over'] for m in ms])
    st = np.array([m['settle'] for m in ms])
    fin = np.array([m['final'] for m in ms])
    return dict(over_med=float(np.median(over)), over_mean=float(np.mean(over)),
                settled=int(np.sum(~np.isnan(st))), n=len(st),
                settle_med=float(np.nanmedian(st)) * 1e3 if np.any(~np.isnan(st)) else float('nan'),
                final_mean=float(np.mean(fin)))


def main(fitfile='fit_result.json', seeds=8):
    R = json.load(open(os.path.join(HERE, fitfile)))
    for frame in (20000, 5000):
        d = closed(frame)
        meta = d['meta']
        prm = {k: meta['params'][k] for k in ('kp', 'kd', 'ks', 'ksBand', 'tol', 'maxPower', 'flip', 'velWinMs', 'ctl', 'holdZero', 'writeEps')}
        mm = step_metrics(d['t'], d['tgt'], d['ang'], unw=d['unw'])
        meas = summarize(mm)
        print('frame', frame, 'MEASURED', {k: round(v, 2) for k, v in meas.items()})
        print('   per-step over meas:', [round(m['over'], 1) for m in mm[1:]])
        P = plant_for(R, frame)
        dtpool = d['dt']
        allm = []
        for s in range(seeds):
            x0 = float(d['ang'][0])
            r = simulate(P, prm, meta['targets'], meta['dwell'] / 1e3, frame / 1e6, seed=s, x0=x0, dt_pool=dtpool)
            sm = step_metrics(r['t'], r['tgt'], r['ang'])
            allm.append(summarize(sm))
            if s == 0:
                print('   per-step over sim0:', [round(m['over'], 1) for m in sm[1:]])
        agg = {k: round(float(np.nanmean([a[k] for a in allm])), 2) for k in allm[0]}
        print('frame', frame, 'SIM (mean of %d seeds)' % seeds, agg)


if __name__ == '__main__':
    main(*(sys.argv[1:2]))
