import json, glob, os, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, '..', 'runs')

VSS_U = np.array([-1.0, -0.75, -0.5, -0.3, -0.2, -0.15, -0.1, -0.08, -0.06, -0.05, -0.04, -0.03,
                  0.0, 0.04, 0.05, 0.06, 0.08, 0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0])
VSS_V = np.array([-548, -545, -548, -522, -413, -326, -198, -136, -95, -86, -45, 0,
                  0, 0, 25, 74, 136, 196, 317, 409, 519, 562, 558, 590], float)

DEG_PER_LSB = 360.0 / 3.26 * 0.001


def vhat(u):
    return math.copysign(min(560.0, max(0.0, abs(u) - 0.035) * 2300.0), u)


def vss(u):
    return float(np.interp(u, VSS_U, VSS_V))


DEFAULT_PLANT = dict(Dp=0.060, Dn=0.040, tau_acc=0.025, tau_dec=0.006, vscale=1.0, brk=0.0)


def load_rows(path, rev_sign):
    r = json.load(open(path))
    rows = r['rows']
    d = dict(
        t=np.array([x['t_ms'] for x in rows]) / 1e3,
        dt=np.array([x['dt_ms'] for x in rows]) / 1e3,
        out=np.array([x['out'] for x in rows]),
        unw=rev_sign * np.array([x['unw'] for x in rows]),
        v=np.array([x['v'] for x in rows]),
        tgt=np.array([x['tgt'] for x in rows]),
        ang=np.array([x['ang'] for x in rows]),
        meta=r.get('meta', {}),
    )
    return d


def latest(pattern, reversed_only=True):
    fs = sorted(glob.glob(os.path.join(RUNS, pattern)))
    if reversed_only:
        fs = [f for f in fs if json.load(open(f))['meta']['params'].get('reversed', 0) == 1]
    return fs[-1]


def openloop():
    return load_rows(latest('*-openloop.json', False), -1.0)


def closed(frame):
    return load_rows(latest('*-steps-pd-base-f%d.json' % frame), 1.0)


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


class Plant:
    def __init__(self, P, frame_s, rng, deterministic_frame=False, x0=0.0):
        self.P = P
        self.F = frame_s
        self.rng = rng
        self.phase = 0.0 if deterministic_frame else rng.uniform(0, frame_s)
        self.det = deterministic_frame
        self.x = x0
        self.v = 0.0
        self.hist_t = [-1e9]
        self.hist_u = [0.0]
        self.rest = 0.0

    def write(self, t, u):
        self.hist_t.append(t)
        self.hist_u.append(u)

    def cmd_at(self, t):
        if self.det:
            t = t - self.F / 2.0
        else:
            k = math.floor((t - self.phase) / self.F)
            t = self.phase + k * self.F
        ht = self.hist_t
        lo, hi = 0, len(ht) - 1
        if t < ht[0]:
            return 0.0
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if ht[mid] <= t:
                lo = mid
            else:
                hi = mid - 1
        return self.hist_u[lo]

    def advance(self, t0, t1, h=0.0005):
        P = self.P
        t = t0
        while t < t1 - 1e-12:
            s = min(h, t1 - t)
            vp = vss(self.cmd_at(t - P['Dp'])) * P['vscale']
            vn = vss(self.cmd_at(t - P['Dn'])) * P['vscale']
            if self.v > 1.0:
                tgt = vp
            elif self.v < -1.0:
                tgt = vn
            else:
                tgt = vp if vp > 0 else (vn if vn < 0 else 0.0)
                if tgt != 0.0:
                    self.rest += s
                    if self.rest < (P.get('brk_p', 0.0) if tgt > 0 else P.get('brk_n', 0.0)):
                        tgt = 0.0
                else:
                    self.rest = 0.0
            if abs(self.v) > 1.0:
                self.rest = 0.0
            accel = abs(tgt) > abs(self.v) and tgt * self.v >= 0
            tau = P['tau_acc'] if accel else P['tau_dec']
            self.v += (tgt - self.v) * (1 - math.exp(-s / tau))
            self.x += self.v * s
            t += s


class PodLabCtl:
    def __init__(self, prm):
        self.p = dict(kp=0.006, kd=0.0, ks=0.05, ksBand=4.0, tol=1.0, maxPower=1.0, flip=1.0,
                      vMaxDegS=600.0, aDec=4000.0, db=0.05, slope=0.001, kvp=0.001, velWinMs=15.0,
                      writeEps=0.0005, holdZero=1.0, ctl=0.0, td=0.0, smith=0.0, smithMs=50.0)
        self.p.update(prm)
        self.histT = []
        self.histA = []
        self.unw = None
        self.prev = None
        self.vel = 0.0
        self.lastWritten = float('nan')
        self.uhist = []

    def read(self, t, ang):
        if self.prev is None:
            self.unw = ang
        else:
            self.unw += wrap180(ang - self.prev)
        self.prev = ang
        self.histT.append(t)
        self.histA.append(self.unw)
        if len(self.histT) > 64:
            self.histT.pop(0)
            self.histA.pop(0)
        win = self.p['velWinMs'] / 1e3
        idx = len(self.histT) - 1
        for k in range(1, len(self.histT)):
            j = len(self.histT) - 1 - k
            idx = j
            if t - self.histT[j] >= win:
                break
        span = t - self.histT[idx]
        self.vel = (self.unw - self.histA[idx]) / span if span > 1e-4 else 0.0

    def control(self, t, target, ang):
        p = self.p
        a = ang
        if p['smith']:
            a = ang + self.smith_pred(t)
        err = wrap180(target - a)
        if p['flip'] and abs(err) > 90:
            err = wrap180(err + 180)
        tol = p['tol']
        if p['ctl'] == 1:
            e_eff = err - self.vel * p['td'] / 1e3 if not p['smith'] else err
            rem = max(0.0, abs(e_eff) - tol)
            vDes = math.copysign(min(p['vMaxDegS'], math.sqrt(2 * p['aDec'] * rem)), e_eff) if rem > 0 else 0.0
            ff = 0.0 if vDes == 0 else math.copysign(p['db'] + abs(vDes) * p['slope'], vDes)
            o = ff + p['kvp'] * (vDes - self.vel) + p['kp'] * err
            if abs(err) <= tol and p['holdZero']:
                o = 0.0
        else:
            o = p['kp'] * err - p['kd'] * self.vel
            if p['ksBand'] > 0:
                o += p['ks'] * math.tanh(err / p['ksBand'])
            if abs(err) <= tol and p['holdZero']:
                o = 0.0
        mp = p['maxPower']
        return max(-mp, min(mp, o))

    def smith_pred(self, t):
        T = self.p['smithMs'] / 1e3
        s = 0.0
        h = self.uhist
        for i in range(len(h) - 1, -1, -1):
            ti, ui = h[i]
            t_end = h[i + 1][0] if i + 1 < len(h) else t
            lo = max(ti, t - T)
            if t_end > lo:
                s += vhat(ui) * (t_end - lo)
            if ti <= t - T:
                break
        return s

    def written(self, t, u):
        self.uhist.append((t, u))
        if len(self.uhist) > 200:
            self.uhist.pop(0)


def simulate(P, ctl_prm, targets, dwell, frame_s, seed=0, x0=None, dt_pool=None, sensor_T=0.0103,
             sensor_jit=0.0008, sensor_lag=0.0, noise_lsb=0.5, t_pre=0.1):
    rng = np.random.default_rng(seed)
    if x0 is None:
        x0 = rng.uniform(0, 360)
    plant = Plant(P, frame_s, rng, x0=x0)
    ctl = PodLabCtl(ctl_prm)
    if dt_pool is None:
        dt_pool = np.full(1, 0.0045)
    t = 0.0
    next_sample = rng.uniform(0, sensor_T)
    held = x0 % 360.0
    T_end = t_pre + dwell * len(targets)
    out = 0.0
    rows = []
    while t < T_end:
        dt = float(rng.choice(dt_pool))
        plant.advance(t, t + dt)
        t += dt
        while next_sample <= t:
            pos = plant.x
            q = round((pos % 360.0) / DEG_PER_LSB + rng.normal(0, noise_lsb)) * DEG_PER_LSB
            held = q % 360.0
            next_sample += sensor_T + rng.uniform(-sensor_jit, sensor_jit)
        ctl.read(t, held)
        k = int((t - t_pre) // dwell)
        if t < t_pre:
            tgt = None
        else:
            tgt = targets[min(k, len(targets) - 1)]
        if tgt is None:
            out = 0.0
        else:
            out = ctl.control(t, tgt, held)
        lw = ctl.lastWritten
        if math.isnan(lw) or abs(out - lw) > ctl.p['writeEps'] or (out == 0 and lw != 0):
            plant.write(t, out)
            ctl.lastWritten = out
            ctl.written(t, out)
        rows.append((t, tgt if tgt is not None else float('nan'), held, plant.x, out, ctl.vel))
    a = np.array(rows)
    return dict(t=a[:, 0], tgt=a[:, 1], ang=a[:, 2], x=a[:, 3], out=a[:, 4], vel=a[:, 5])


def flip_err(tgt, ang):
    e = wrap180(tgt - ang)
    return np.where(np.abs(e) > 90, wrap180(e + 180), e)


def step_metrics(t, tgt, ang, band=2.0, unw=None):
    idx = np.r_[np.where(np.diff(tgt) != 0)[0] + 1]
    idx = [i for i in idx if not np.isnan(tgt[i])]
    idx.append(len(t))
    res = []
    for i in range(len(idx) - 1):
        s = np.arange(idx[i], idx[i + 1])
        e = flip_err(tgt[s], ang[s])
        e0 = e[0]
        tt = t[s] - t[s[0]]
        opp = -np.sign(e0) * e
        opp = opp[np.abs(e) < 60]
        over = max(0.0, float(np.max(opp))) if len(opp) else 0.0
        bad = np.where(np.abs(e) > band)[0]
        if len(bad) == 0:
            st = 0.0
        elif bad[-1] + 1 < len(tt):
            st = float(tt[bad[-1] + 1])
        else:
            st = float('nan')
        tail = tt > tt[-1] - 0.2
        res.append(dict(e0=float(e0), over=over, settle=st, final=float(np.mean(np.abs(e[tail]))),
                        tailmax=float(np.max(np.abs(e[tail])))))
    return res
