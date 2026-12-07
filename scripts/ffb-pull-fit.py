#!/usr/bin/env python3
"""Does an estimate of the front tyres' longitudinal force difference dFx = Fx_FL - Fx_FR (the Drive pull's couple is scrub x dFx) hold up
against ACR's true tyre_fx, using ONLY the channels another game sends? Two routes:
  rbr   RBR sends the brake pedal, per-wheel loads and the body's acceleration: ffb_forza.BrakePull (shared brake command, load-limited per
        wheel, water-filled to the front's share of m|a_x|), the class the engine plays. The pedal is ACR's brake (0..1).
  fh6   Forza sends wheel speeds, normalised slip ratio and angle, no loads: Fx_i = mu Fz_i u(sigma) kappa_n / sigma, Fz_i from the mass,
        acceleration and geometry (lateral transfer by the suspension travel, its gain fitted on the drive). ACR's slip ratio is built from
        wheel_rot, the radius from free rolling, and its slip angle / ratio are normalised by constants (--kappa-peak, --alpha-peak).
Per capture and car (the car live per sample), over braking samples (pedal > 0.05, decelerating) and over all moving samples: held-out r2
(the scale fitted on the other half, blocks of 500 samples, and the played gain unscaled) and the best scale. A route under r2 0.3 is not
played. Two more routes:
  fh6loads  FH6's brake pull: the loads estimated from the mass, b/L, a_x, a_y and the front travel difference (ffb_forza.WheelLoads, its
        spring rate learnt on the drive), through BrakePull; ACR's true loads are the reference (route rbr). ACR's drivetrain is
        not sent: DRIVETRAIN names it per car.
  throttle  the throttle side (torque steer, front-driven cars): BrakePull's drive branch over ACR's samples under throttle, with the true
        loads and with the estimated ones. ACR's captures hold no front-driven car: the all-wheel-drive ones are taken at the front
        share of their true Fx (a front-driven car is 1), over all throttle samples and near-straight ones (|a_y| < 1.5).
Log: ~/.cache/ffb-pull-fit/latest.log. Read only."""
import os as _os, sys as _sys
_log = _os.path.expanduser("~/.cache/ffb-pull-fit"); _os.makedirs(_log, exist_ok=True)
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__))); _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
class _Tee:
    def __init__(self, *f): self.f = f
    def write(self, s): [x.write(s) for x in self.f]
    def flush(self): [x.flush() for x in self.f]
_sys.stdout = _Tee(_sys.stdout, open(_os.path.join(_log, "latest.log"), "w"))
import argparse, numpy as np
import ffb_tools as ft, ffb_benchmark as fb
from oversteer import ffb_forza as ff

DEFAULT = ['20261120-163519', '20261120-153833', '20261121-202302', '20261120-215151', '20261121-203413']
ap = argparse.ArgumentParser(description=__doc__.split('Log:')[0])
ap.add_argument('captures', nargs='*', default=DEFAULT, help='ACR captures (default: the five post-update drives)')
ap.add_argument('--hl', type=float, help='ffb_forza.WHEEL_HL what-if')
ap.add_argument('--roll', type=float, help='ffb_forza.WHEEL_ROLL what-if')
ap.add_argument('--route', choices=('rbr', 'fh6', 'fh6loads', 'throttle', 'both'), default='both')
ap.add_argument('--kappa-peak', type=float, default=0.10, help='ACR slip ratio taken as normalised 1 (fh6)')
ap.add_argument('--alpha-peak', type=float, default=0.12, help='ACR slip angle (rad) taken as normalised 1 (fh6)')
ap.add_argument('--roll-share', type=float, default=0.7, help='front share of the roll moment (fh6 loads)')
ap.add_argument('--cg-height', type=float, default=0.5, help='m (fh6 loads)')
args = ap.parse_args()
G = ff.G
if args.hl is not None:
    ff.WHEEL_HL = args.hl
if args.roll is not None:
    ff.WHEEL_ROLL = args.roll
DRIVETRAIN = {'Alpine_A110': 'rwd', 'FIAT Abarth 124 Rally': 'rwd', 'Skoda Fabia RS Rally2': 'awd', 'Audi Quattro Gr4': 'awd', 'Lancia Delta S4': 'awd'}


def load(name):
    """Per-sample rows of an ACR capture: the channels the routes use (t, car, speed, vx, yaw, brake, ax, ay, Fz x4, Fx x4, wheel_rot x4, slip angle x4, susp x4; the car is dropped from the arrays)."""
    rows = []
    for t, s in fb._walk(ft.capture_path(name))[1]:
        if None in (s.tyre_fx, s.tyre_load, s.vel, s.speed, s.wheel_rot, s.accel, s.susp, s.tyre_slip_angle) or s.yaw_rate is None:
            continue
        rows.append((t, s.car or '', s.speed, s.vel[0], s.yaw_rate, s.brake or 0.0, s.accel[0], s.accel[1], *s.tyre_load, *s.tyre_fx,
                     *s.wheel_rot, *s.tyre_slip_angle, *s.susp, s.throttle or 0.0))
    return rows


def fit_stats(d, p, mask, gain):
    """(held-out r2 with the scale fitted on the other half, held-out r2 of the prediction as is, mean fitted scale, n)."""
    blk = (np.arange(len(d)) // 500) % 2
    out = []
    for a, b in ((0, 1), (1, 0)):
        tr, te = mask & (blk == a), mask & (blk == b)
        if te.sum() < 50 or tr.sum() < 50:
            continue
        sc = (d[tr] @ p[tr]) / ((p[tr] @ p[tr]) or 1.0)
        den = (d[te] ** 2).sum() or 1.0
        out.append((1 - ((d[te] - sc * p[te]) ** 2).sum() / den, 1 - ((d[te] - p[te]) ** 2).sum() / den, sc))
    return (*np.mean(out, 0), int(mask.sum())) if out else (np.nan, np.nan, np.nan, int(mask.sum()))


def rbr_predict(a):
    """BrakePull over the rows, at the played gain."""
    bp = ff.BrakePull()
    out = np.zeros(len(a))
    for i, r in enumerate(a):
        v = bp.step(r[0], (r[5], r[6]), r[1], r[7:11], r[4])
        out[i] = v or 0.0
    return out


def est_loads(a, car):
    """Per-sample [FL, FR, RL, RR] from ffb_forza.WheelLoads (mass: the median of the true loads' sum, which the engine's MassLearner knows)."""
    m = np.median(a[:, 7:11].sum(1)[a[:, 1] > 5]) / G
    bl = ff.front_share(DRIVETRAIN.get(car.split('/')[-1]))
    wl = ff.WheelLoads()
    out = np.zeros((len(a), 4))
    for i, r in enumerate(a):
        ds = r[23] - r[24]
        wl.learn(r[0], (r[5], r[6]), ds, m, r[1])
        out[i] = wl.step((r[5], r[6]), ds, m, bl)
    return out


def loads_predict(a, car, loads, throttle=False, drive=0.0):
    bp = ff.BrakePull()
    out = np.zeros(len(a))
    for i, r in enumerate(a):
        out[i] = bp.step(r[0], (r[5], r[6]), r[1], loads[i], r[4], throttle=r[27], drive=drive if throttle else 0.0) or 0.0
    return out


def fh6_predict(a, parts=False):
    t, spd, vx, yaw, br, ax, ay = (a[:, i] for i in range(7))
    fz, wr, sa, su = a[:, 7:11], a[:, 15:19], a[:, 19:23], a[:, 23:27]
    m = np.median(fz.sum(1)[spd > 5]) / G                   # (the engine's MassLearner knows it)
    free = (np.abs(ax) < 0.4) & (np.abs(yaw) < 0.03) & (spd > 10) & (wr[:, 0] > 1)
    radius = np.array([np.median(vx[free] / wr[free, i]) for i in range(4)])        # free rolling
    side = np.array([0.75, -0.75, 0.75, -0.75])             # half the track, an assumed 1.5 m
    vw = vx[:, None] - yaw[:, None] * side
    kn = ((wr * radius - vw) / np.maximum(np.abs(vw), 3.0))[:, :2] / args.kappa_peak
    an = sa[:, :2] / args.alpha_peak
    sig = np.maximum(np.hypot(kn, an), 1e-3)
    mu = max(np.percentile(np.abs(ay[spd > 8]), 95), np.percentile(np.abs(ax[spd > 8]), 95)) / G
    h, wb, bl = args.cg_height, 2.7, 0.58
    axle = m * G * bl - m * ax * h / wb                      # front axle load: braking (ax < 0) loads it
    ds = su[:, 0] - su[:, 1]
    roll = -args.roll_share * m * ay * h / 1.5
    live = np.abs(ay) > 2
    c = (ds[live] @ roll[live]) / ((ds[live] @ ds[live]) or 1.0)       # (the lateral transfer per metre of travel difference, fitted on the drive)
    d_load = c * ds
    f = np.stack([axle / 2 + d_load / 2, axle / 2 - d_load / 2], 1)
    f = np.maximum(f, 0.05 * axle[:, None])
    u = np.vectorize(ff.grip_use)(sig)
    p = mu * f * u * kn / sig
    return p[:, 0] - p[:, 1]


rows_by_car = {}
_load_cols = None
for name in args.captures:
    rows = load(name)
    for car in sorted({r[1] for r in rows}):
        a = np.array([r[:1] + r[2:] for r in rows if r[1] == car], float)
        if len(a) >= 3000:
            rows_by_car.setdefault((name, car), a)
print("BRAKE_PULL_GAIN %.2f is amplitude-matched (the prediction's braking rms equals ACR's true dFx rms); a value under 1 is the load sensitivity: the estimate's errors in the load split inflate its rms. The friction-circle cap was tried and does not explain it" % ff.BRAKE_PULL_GAIN)
print("pull fit on ACR: %d capture/car groups; the estimate sees only the route's channels" % len(rows_by_car))
for route in (('rbr', 'fh6loads', 'throttle', 'fh6') if args.route == 'both' else (args.route,)):
    print('\n== route %s ==' % route)
    if route == 'throttle':
        print('throttle side, ACR all-wheel-drive cars at their true front Fx share; true loads | estimated loads: held r2 over all throttle samples, '
              'over near-straight ones, amplitude-matched gain at drive 1 (THROTTLE_PULL_GAIN %.2f)' % ff.THROTTLE_PULL_GAIN)
        amps = []
        for (name, car), a in rows_by_car.items():
            spd, br, ax, ay, th = a[:, 1], a[:, 4], a[:, 5], a[:, 6], a[:, 27]
            d = a[:, 11] - a[:, 12]
            thr = (th > 0.2) & (spd > 8) & (ax > 0.3) & (br < 0.05)
            fx = a[:, 11:15]
            share = float(np.clip(fx[thr, :2].sum(1).mean() / max(fx[thr].sum(1).mean(), 1.0), 0, 1))
            if share < 0.2:
                print('%-16s %-24s | front Fx share %.2f: rear-driven, no throttle side' % (name, car[:24], share))
                continue
            near = thr & (np.abs(ay) < 1.5)
            row = []
            for which, loads in enumerate((a[:, 7:11], est_loads(a, car))):
                p = loads_predict(a, car, loads, True, share)
                row += [fit_stats(d, p, thr, 1.0)[0], fit_stats(d, p, near, 1.0)[0]]
                if which == 0:
                    amp = float(np.sqrt((d[thr] ** 2).sum() / max((p[thr] ** 2).sum(), 1e-9))) * ff.THROTTLE_PULL_GAIN
            amps.append(amp)
            print('%-16s %-24s | front Fx share %.2f | true loads %5.2f / %5.2f | estimated %5.2f / %5.2f | gain (true loads, at this share) %.2f' % (name, car[:24], share, *row, amp))
        print('amplitude-matched gain: mean %.2f, per car %.2f-%.2f' % (np.mean(amps), min(amps), max(amps)))
        continue
    print('%-16s %-24s | braking: held r2  as-played r2  best scale  n | all moving: held r2  best scale' % ('capture', 'car'))
    pool, amps = [], []
    for (name, car), a in rows_by_car.items():
        spd, br, ax = a[:, 1], a[:, 4], a[:, 5]
        d = a[:, 11] - a[:, 12]
        if route == 'rbr':
            p = rbr_predict(a)
        elif route == 'fh6loads':
            p = loads_predict(a, car, est_loads(a, car))
        else:
            p = fh6_predict(a)
        brake = (br > 0.05) & (spd > 8) & (ax < -1)
        moving = spd > 8
        rb, rs = fit_stats(d, p, brake, 1.0), fit_stats(d, p, moving, 1.0)
        print('%-16s %-24s | %6.2f %12.2f %11.2f %7d | %10.2f %11.2f' % (name, car[:24], rb[0], rb[1], rb[2], rb[3], rs[0], rs[2]))
        amp = float(np.sqrt((d[brake] ** 2).sum() / max((p[brake] ** 2).sum(), 1e-9))) * (ff.BRAKE_PULL_GAIN if route in ('rbr', 'fh6loads') else 1.0)
        print('%41s   amplitude-matched gain (braking rms of the true dFx over the prediction at gain 1) %.2f' % ('', amp))
        amps.append(amp)
        pool.append((rb[0], rb[1], rb[2], rs[0]))
    print('amplitude-matched gain: mean %.2f, per car %.2f-%.2f (BRAKE_PULL_GAIN is %.2f)' % (np.mean(amps), min(amps), max(amps), ff.BRAKE_PULL_GAIN))
    pool = np.array(pool)
    print('%-41s | %6.2f %12.2f %11.2f         | %10.2f' % ('mean over groups', *np.nanmean(pool[:, [0, 1, 2]], 0), np.nanmean(pool[:, 3])),
          '   (min braking held r2 %.2f)' % np.nanmin(pool[:, 0]))
