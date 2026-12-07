#!/usr/bin/env python3
"""The vertical-force-to-longitudinal-force coefficient of a one-sided hit and of road texture, fitted on ACR's true tyre forces.
A wheel rolling over a bump or into a rut takes a longitudinal force of its vertical force step times the tangent of the contact's
slope: Fx = c * dFz (c negative: the obstacle pushes the tyre back). The pair's difference acts on the scrub radius, tau = -scrub *
(Fx_FL - Fx_FR) (ffb_engine.front_torque), so the RBR route (per-wheel strut load, which ACR also sends as tyre_load) plays
c * (Fz_FL - Fz_FR) in place of the missing Fx_FL - Fx_FR.
  1  steps: Fx_FL - Fx_FR against Fz_FL - Fz_FR over WINDOW (ffb_kick.Kick.WINDOW), moving samples, held-out by drive (the scale
     fitted on the other drives), r2, sign agreement over the larger steps.
  2  band: the same difference band-passed BAND (the road's band), the coefficient per drive and held-out, and the true column torque of
     that band (front_torque over the tyre forces) against the derived -scrub * c * bp(dFz): rms, spectrum shape by sub-band, correlation.
Log: ~/.cache/ffb-hit-fit/latest.log. Read only."""
import os as _os, sys as _sys
_log = _os.path.expanduser("~/.cache/ffb-hit-fit"); _os.makedirs(_log, exist_ok=True)
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__))); _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
class _Tee:
    def __init__(self, *f): self.f = f
    def write(self, s): [x.write(s) for x in self.f]
    def flush(self): [x.flush() for x in self.f]
_sys.stdout = _Tee(_sys.stdout, open(_os.path.join(_log, "latest.log"), "w"))
import argparse, numpy as np
from scipy import signal
import ffb_tools as ft, ffb_benchmark as fb
from oversteer import ffb_engine as fe, ffb_kick

DEFAULT = ['20261120-163519', '20261120-153833', '20261121-202302', '20261120-215151', '20261121-203413']
BAND = (6.0, 30.0)
SUB = ((6, 10), (10, 15), (15, 20), (20, 30))
FS = 300.0
ap = argparse.ArgumentParser(description=__doc__.split('Log:')[0])
ap.add_argument('captures', nargs='*', default=DEFAULT)
ap.add_argument('--window', type=float, default=ffb_kick.Kick.WINDOW)
args = ap.parse_args()


def load(name):
    rows = []
    for t, s in fb._walk(ft.capture_path(name))[1]:
        if None in (s.tyre_fx, s.tyre_load, s.tyre_fy, s.tyre_mz, s.accel) or s.speed is None:
            continue
        rows.append((t, s.speed, s.tyre_load[0], s.tyre_load[1], s.tyre_fx[0], s.tyre_fx[1],
                     s.tyre_fy[0] + s.tyre_fy[1], s.tyre_mz[0] + s.tyre_mz[1], s.accel[1] if s.accel else 0.0))
    return np.array(rows, float)


def steps(a, w):
    t, v = a[:, 0], a[:, 1]
    dz, dx = a[:, 2] - a[:, 3], a[:, 4] - a[:, 5]
    j = np.searchsorted(t, t - w)
    ok = (t - t[j] > 0.5 * w) & (t - t[j] < 3 * w) & (v > ffb_kick.Kick.MIN_SPEED)
    return dz[ok] - dz[j][ok], dx[ok] - dx[j][ok]


def segments(a, gap=0.05):
    """Continuous stretches (no gap over `gap` s) with the car moving."""
    cut = np.flatnonzero((np.diff(a[:, 0]) > gap) | ((a[1:, 1] > ffb_kick.Kick.MIN_SPEED) != (a[:-1, 1] > ffb_kick.Kick.MIN_SPEED))) + 1
    return [s for s in np.split(a, cut) if s[0, 1] > ffb_kick.Kick.MIN_SPEED]


def bandpass(x, lo, hi):
    sos = signal.butter(2, [lo, hi], 'bandpass', fs=FS, output='sos')
    return signal.sosfiltfilt(sos, x)


def banded(a):
    """Per moving continuous stretch, on a uniform grid, band-passed: dFz, Fz_FL + Fz_FR times the 2 Hz low-passed ay / g, and the true
    front torque Mz - CASTER_TRAIL * Fy - SCRUB * dFx."""
    lp = signal.butter(2, 2.0, 'low', fs=FS, output='sos')
    out = []
    for seg in segments(a):
        if len(seg) < 600:
            continue
        t = np.arange(seg[0, 0], seg[-1, 0], 1.0 / FS)
        c = [np.interp(t, seg[:, 0], seg[:, k]) for k in range(2, 9)]
        dz, sz, dx, fy, mz = c[0] - c[1], c[0] + c[1], c[2] - c[3], c[4], c[5]
        ay = signal.sosfiltfilt(lp, c[6]) / 9.80665
        out.append((bandpass(dz, *BAND), bandpass(sz, *BAND) * ay, bandpass(mz - fe.CASTER_TRAIL * fy - fe.SCRUB * dx, *BAND)))
    return out


def r2(y, p):
    return 1 - ((y - p) ** 2).sum() / (((y - y.mean()) ** 2).sum() or 1.0)


def spectrum(x):
    f, p = signal.welch(x, FS, nperseg=1024)
    return np.array([p[(f >= lo) & (f < hi)].sum() for lo, hi in SUB])


data = {n: load(n) for n in args.captures}
S = {n: steps(a, args.window) for n, a in data.items()}
print("1. Fx_FL - Fx_FR steps over %.0f ms against Fz_FL - Fz_FR steps (moving samples, %d drives); c held out by drive" % (args.window * 1000, len(S)))
for thr in (0.0, 1000.0, 2000.0):
    cs, rs, sg = [], [], []
    for h in S:
        X = np.concatenate([S[n][0] for n in S if n != h]); Y = np.concatenate([S[n][1] for n in S if n != h])
        m = np.abs(X) > thr
        c = (X[m] @ Y[m]) / (X[m] @ X[m])
        x, y = S[h]
        mm = np.abs(x) > thr
        cs.append(c); rs.append(r2(y[mm], c * x[mm])); sg.append(np.mean(np.sign(c * x[mm]) == np.sign(y[mm])))
        print("   |dFz step| > %5.0f N  %-16s c %.4f  r2 %6.3f  sign agreement %.2f  n %d" % (thr, h, c, rs[-1], sg[-1], mm.sum()))
    X = np.concatenate([S[n][0] for n in S]); Y = np.concatenate([S[n][1] for n in S]); m = np.abs(X) > thr
    print("   pooled all drives c %.4f  mean held-out r2 %.3f" % ((X[m] @ Y[m]) / (X[m] @ X[m]), np.mean(rs)))
B = {n: banded(a) for n, a in data.items()}
X = np.concatenate([S[n][0] for n in S]); Y = np.concatenate([S[n][1] for n in S])
C = (X @ Y) / (X @ X)
print("2. %g-%g Hz band: true front torque (Mz - trail Fy - scrub dFx) against the derived  -SCRUB * c * bp(dFz) + w * bp(Fz_FL + Fz_FR) * ay/g" % BAND)
print("   c = %.4f (the steps' pooled fit above, SCRUB %.4f m); w fitted on the other drives" % (C, fe.SCRUB))
ws = []
for h in B:
    tr = [b for n in B if n != h for b in B[n]]
    f1 = np.concatenate([-fe.SCRUB * C * b[0] for b in tr]); f2 = np.concatenate([b[1] for b in tr]); T = np.concatenate([b[2] for b in tr])
    w = (f2 @ (T - f1)) / (f2 @ f2)
    ws.append(w)
    b = B[h]
    p1 = np.concatenate([-fe.SCRUB * C * x[0] for x in b]); p2 = np.concatenate([x[1] for x in b]); true = np.concatenate([x[2] for x in b])
    pred = p1 + w * p2
    sp_t, sp_d = spectrum(true), spectrum(pred)
    print("   %-16s w %.4f  r2 %6.3f  rms true %.2f derived %.2f (ratio %.2f)  scrub part alone rms %.2f | spectrum share (%s Hz) true %s derived %s" % (
        h, w, r2(true, pred), true.std(), pred.std(), pred.std() / true.std(), p1.std(),
        '/'.join('%d-%d' % u for u in SUB), ' '.join('%.2f' % v for v in sp_t / sp_t.sum()), ' '.join('%.2f' % v for v in sp_d / sp_d.sum())))
f1 = np.concatenate([-fe.SCRUB * C * x[0] for n in B for x in B[n]]); f2 = np.concatenate([x[1] for n in B for x in B[n]]); T = np.concatenate([x[2] for n in B for x in B[n]])
print("   pooled w %.4f m (mean held-out %.4f)" % ((f2 @ (T - f1)) / (f2 @ f2), np.mean(ws)))
