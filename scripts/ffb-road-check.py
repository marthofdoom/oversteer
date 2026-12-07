#!/usr/bin/env python3
"""What the road texture and the hit-direction (Kickback) term do on a recorded RBR drive: replays RbrRack over the capture's raw levels
(inside ffb_score._sandbox, the only way two replays of a drive agree) with the texture on top, and reports, with the rim at PEAK_NM:
the rim force's 6-30 Hz rms (all of it, and the texture's own), the Kickback pulse's p99 (driver Nm) and share of time on, the played
force's |p50| and |p99| (share of full scale) and its largest step between telemetry samples. Run it in two trees (before / after).
Log: ~/.cache/ffb-road-check/latest.log. Read only."""
import os as _os, sys as _sys
_log = _os.path.expanduser("~/.cache/ffb-road-check"); _os.makedirs(_log, exist_ok=True)
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__))); _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
class _Tee:
    def __init__(self, *f): self.f = f
    def write(self, s): [x.write(s) for x in self.f]
    def flush(self): [x.flush() for x in self.f]
_sys.stdout = _Tee(_sys.stdout, open(_os.path.join(_log, "latest.log"), "a"))
import argparse, math, numpy as np
from scipy import signal
import ffb_tools as ft, ffb_benchmark as fb, ffb_score as fs
from oversteer import ffb_engine as fe, ffb_texture as ftx, car_data

ap = argparse.ArgumentParser(description=__doc__.split('Log:')[0])
ap.add_argument('captures', nargs='+')
ap.add_argument('--label', default='')
args = ap.parse_args()
FULL = fe.FULL


def replay(name):
    path = ft.capture_path(name)
    raw, _ext, header = fb._levels(path)
    out = []
    with fs._sandbox():
        rack = fb._rbr_rack(header)
        tex = ftx.Texture()
        tex.set(1.0)
        strength = (((header or {}).get('settings') or {}).get('learnt') or {}).get('rbr_strength')
        ri = 0
        for t, s in fb._walk(path)[1]:
            ev = []
            while ri < len(raw) and raw[ri][0] <= t:
                ev.append(raw[ri]); ri += 1
            rack.set_level(t if not ev else ev[-1][0], ev[-1][1] if ev else None, (car_data.entry(s.car) or {}).get('ffb_sensitivity'),
                           strength if isinstance(strength, (int, float)) else 1.0)
            rack.set_car(s.car)
            rack.feed(t, s, ev[-1][1] if ev else None, bool(ev))
            if rack.column is None or s.speed is None:
                continue
            base = float(rack.force(s))
            try:
                tx = float(tex.force(t, s, base, rack))
            except TypeError:
                tx = float(tex.force(t, s, base))
            kick = rack._kick._value(rack._now) if rack.kick_on else 0.0
            out.append((t, s.speed, base / FULL, tx / FULL, kick))
    return np.array(out, float)


def band(t, x, fs_):
    if len(x) < 200:
        return np.nan
    g = np.arange(t[0], t[-1], 1.0 / fs_)
    y = np.interp(g, t, x)
    return float(signal.sosfiltfilt(signal.butter(2, [6, 30], 'bandpass', fs=fs_, output='sos'), y).std())


for name in args.captures:
    a = replay(name)
    if len(a) < 200:
        print("%s %s: too few samples" % (args.label, name)); continue
    m = a[:, 1] > 8
    t = a[m, 0]; base, tx, kick = a[m, 2], a[m, 3], a[m, 4]
    played = base + tx
    peak = fb.PEAK_NM
    split = np.flatnonzero(np.diff(t) > 0.5) + 1
    rms_all, rms_tex = [], []
    for ts, ps, xs in zip(np.split(t, split), np.split(played, split), np.split(tx, split)):
        if len(ts) > 2000:
            rms_all.append(band(ts, ps, 600.0)); rms_tex.append(band(ts, xs, 600.0))
    print("%s %s  n %d  rim 6-30 Hz rms %.3f Nm (texture alone %.3f)  kick p99 %.3f Nm (on %.1f %% of the time, max %.2f)  played |p50| %.4f |p99| %.4f  largest step %.4f (of full scale)" % (
        args.label, name, m.sum(), peak * np.nanmean(rms_all) if rms_all else np.nan, peak * np.nanmean(rms_tex) if rms_tex else np.nan,
        np.percentile(np.abs(kick), 99), 100.0 * np.mean(np.abs(kick) > 1e-6), np.abs(kick).max(), np.median(np.abs(played)), np.percentile(np.abs(played), 99),
        np.abs(np.diff(played)).max()))
