"""Seat shaker calibration: what the controllers under the chair actually deliver, measured with their own motion
sensors, kept per controller and read back by the shaker (no I/O with a device here: seat_shaker_calrun plays the
signals and reads the sensors; this is the file, the lookups the live path uses, and the analysis).

The sensors (kernel 7.0 drivers/hid/hid-playstation.c and hid-nintendo.c; read 2026-12-08):
- DualShock 4, "... Motion Sensors": ABS_X/Y/Z the accelerometer at 8192 per g (DS4_ACC_RES_PER_G), ABS_RX/RY/RZ the
  gyro at 1024 per deg/s, both calibrated by the driver, one sample per input report: every 4 ms on USB ("Default to
  4ms poll interval, which is same as USB (not adjustable)"), so 250 Hz and a Nyquist frequency of 125 Hz.
  MSC_TIMESTAMP is the controller's own clock in microseconds (from its 5.33 us counter).
- Switch Pro, "... (IMU)": the accelerometer at 4096 per g (JC_IMU_ACCEL_RES_PER_G), the gyro at 14247 per deg/s
  (the driver's x1000 precision scale), three samples per input report 0x30, "usually 5ms apart": about 200 Hz,
  Nyquist 100 Hz. Its MSC_TIMESTAMP is made by the driver (the mean report interval / 3 per sample), not measured.
  The driver puts the controller in report mode 0x30 and enables the IMU at probe; the shaker's own raw rumble
  reports (0x10, output) do not change that.
- Both declare a fuzz (16 and 10 counts: 2 mg and 2.4 mg), which makes the input core hold back small changes; the
  calibration sets it to 0 on its own descriptor's device while it measures (seat_shaker_calrun.ImuReader).
The rates are measured again from the timestamps of every run; nothing here assumes them.

Above a sensor's Nyquist frequency a vibration folds down (aliases). That is used knowingly:
- a vibration's power survives the folding, so the detrended RMS still measures a motor whose speed is unknown;
- an actuator driven at a known frequency is fitted as a sine of that frequency on the sample times (`tone`), which
  is the folded line exactly and nothing else; drive frequencies are moved off the few places where the fold lands on
  0 Hz or on the Nyquist frequency itself for either sensor (`clear_frequency`);
- the two sensors run at different rates, so a motor's speed that both see folded is still told (`resolve_hz`).
What stays unknown is each sensor's own low-pass above its Nyquist frequency. So two outputs are only ever compared
as a RATIO on the same sensors (`ratio`: a sensor's gain cancels, and with a sensor on each controller so does where
they sit); a figure that had to use a folded view, or one sensor only, is marked and is only ever used to LOWER a
floor below its shipped default.

The seat's level (`seat`), the one figure every start is set by. A vibration "at the seat" is the geometric mean
of what the sensors saw (one on each controller: each is the near one for one output and the far one for the other,
so no output is favoured by sitting on a sensor), each sensor's reading first put on a common scale by its own
reading of gravity at rest (`scale_of`: 1 g is the one acceleration of known size both sensors measure; the
DualShock 4 here reads 0.838 g, the Switch 1.023 g, so the same vibration would read 18 % apart). The basis and its
limits: this takes a sensor's error for a gain error, the same on its three axes (an offset would not scale a
vibration; with one resting position the two cannot be told apart, and a 16 % offset is far outside what these
sensors do, where a driver's calibration data being off is a gain error). The bursts both sensors see are not used
for the scale: their ratio is the seat's transmission between two places and changes with the motor's speed
(0.88, 1.05 and 1.30 on 2026-12-08).
FEEL_MG (seat_shaker: 100 mg, the user's figure; the pad's strong motor at 0.45, which they felt as its start,
measures 101 mg so) is the least that is felt, and every actuator's start is the command that delivers it.

What is found (seat_shaker_calrun for how it is played):
- Motor start, per ERM motor: the magnitude at which the motor, started from rest, delivers FEEL_MG at the seat,
  between the two steps either side of it. The noise at rest only says which steps count: those from the smallest
  ('turns') from which the motor shows on the sensor above DETECT times the noise, with every larger step doing so
  too. A motor over the threshold at its first turn starts there; one that never reaches it plays from its first
  turn without a curve, as an uncalibrated motor (both flagged). And the seat's level at each step up to 1.0 (mg, noise power taken off): the curve the shaker then
  plays through, by the response curve every actuator shares (seat_shaker.feel_curve).
- Rise and fall, per ERM motor: the time from the command to 10 %, 63 % and 90 % of the settled vibration, and from
  the stop to 37 %. From those, whether the gear change's clunk can be played by that motor at all (`clunk_view`).
- The Switch actuators' ladder: at each frequency of the low band (dense from 41 to 200 Hz) and a few of the high,
  the response at five amplitudes; their slope (response per unit of amplitude) is the output at that frequency.
  The frequencies themselves are not calibrated (the encoding is right; confirmed by feel).
- The floor per frequency: the amplitude at which the Switch delivers FEEL_MG at the seat (its response is a line
  through 0 up to its limit), so the smallest sound is the same size on every actuator; at least the amplitude
  that shows above the noise, at most FLOOR_MAX.
- The crossover: the frequency from which the Switch at full amplitude delivers as much as the pad's strong motor
  at full. (The strengths, the stronger of the two against the other, are reported and no longer set: the shared
  response curve levels the actuators.)
- The coupling: how much of each output's vibration reaches the other controller's sensor.
- Drift: each run is kept with its date; a motor whose start or full response has moved since the run before is
  flagged (`drift`), an early sign of wear."""
import json
import logging
import math
import os
import time

from . import seat_shaker as ss

VERSION = 2                      # (2: starts and curves by the seat's level in mg, not by the noise)
FILE = 'seat-shaker-calibration.json'
G = 9.80665
DETECT = 2.0                     # x the largest noise seen at rest: a vibration that is there
SCALE_RANGE = (0.7, 1.4)         # a gravity reading outside this is not a sensor's scale (it moved, or it is broken): 1 then
TONE_DETECT = 3.0                # the same for a fitted sine (its noise is far smaller, and its spread larger)
SNR_MIN = 10.0                   # x a sensor's own noise (amplitude: an RMS against the rest's RMS, a fitted sine against the
                                 # same fit on the rest): a reading is used as a NUMBER (stored, or decided on) only from here.
                                 # Under it it is "not measurable at this level". DETECT and TONE_DETECT only say that
                                 # something still moves (silence after a step, a line that left its fit): never a level.
                                 # (2026-12-08: at gentle levels the Switch's own sensor read 1 mg of its actuators on 1.2 mg of noise.)
ENVELOPE_S = 0.06                # s: the running RMS a rise and a fall are timed on
BAD_ALIAS_HZ = 10.0              # a drive frequency this near a fold onto 0 Hz or onto Nyquist is moved (clear_frequency)
HARMONIC_HZ = 4.0                # a harmonic that folds this near the tone itself cannot be told from it (a 0.3 s window)
MOUNT_DEG = 5.0                  # a gravity vector this far from the calibration's: the mount moved (a choice)
START_DRIFT = 0.05               # a start that moved by this much since the run before (two fine steps of the sweep)
RESPONSE_DRIFT = 3.0             # x the runs' own repeat spread, and at least RESPONSE_DRIFT_MIN, for a response to have moved
RESPONSE_DRIFT_MIN = 0.15
LIMIT_STEP = 0.1                 # the amplitude ladder's step: a Switch limit must come down by more than one to be flagged
STRENGTH_MIN = 10                # %: a calibrated strength is never under this (flagged where it would be)
HISTORY = 50                     # runs kept per controller
CLUNK_SHARE = 0.5                # the share of its settled vibration a motor must reach within the clunk for it to play it

_path = None
_cache = (None, None, None)      # (path, mtime, data)


# -- the file --

def use(path):
    """Keep the calibration in `path` (the tests'); None: the app's data folder."""
    global _path, _cache
    _path, _cache = path, (None, None, None)


def path():
    if _path is not None:
        return _path
    from .diagnostics import data_home
    return os.path.join(data_home(), 'oversteer', FILE)


def load(fresh=False):
    """The stored calibration ({'version', 'devices', 'pairs', 'pending'}); empty where there is none or it cannot be
    read. Read again only when the file changed."""
    global _cache
    where = path()
    try:
        mtime = os.stat(where).st_mtime_ns
    except OSError:
        return {'version': VERSION, 'devices': {}, 'pairs': {}}
    if not fresh and _cache[0] == where and _cache[1] == mtime:
        return _cache[2]
    try:
        with open(where) as f:
            data = json.load(f)
        if not isinstance(data, dict) or data.get('version') != VERSION or not isinstance(data.get('devices'), dict):
            raise ValueError("not a calibration of this version")
        data.setdefault('pairs', {})
    except (OSError, ValueError) as e:
        logging.warning("Seat shaker calibration: %s is not read (%s)", where, e)
        data = {'version': VERSION, 'devices': {}, 'pairs': {}}
    _cache = (where, mtime, data)
    return data


def store_erm_model(key, model):
    """Set the ERM model (`model`: {motor: ErmModel.to_dict}) of the stored entry `key`, every other key as it is; returns the data. A controller without a
    stored calibration is a ValueError."""
    data = dict(load(fresh=True))
    data['devices'] = dict(data.get('devices') or {})
    if not isinstance(data['devices'].get(key), dict):
        raise ValueError("no calibration of {}".format(key))
    data['devices'][key] = dict(data['devices'][key], erm_model=model)
    save(data)
    return data


def save(data):
    where = path()
    os.makedirs(os.path.dirname(where), exist_ok=True)
    tmp = '{}.{}.tmp'.format(where, os.getpid())
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=1, sort_keys=True)
    os.replace(tmp, where)


def key_of(vendor, product, uniq=None):
    """A controller's key: vendor:product:uniq (hex ids, the unit's own address in lower case; empty where it has none)."""
    return '{:04x}:{:04x}:{}'.format(vendor & 0xffff, product & 0xffff, (uniq or '').strip().lower())


def entry(data, vendor, product, uniq=None):
    """The stored calibration of that controller; where its address is not known (or it has none), that of the only
    stored controller of the model. None where there is none."""
    key = entry_key(data, vendor, product, uniq)
    found = ((data or {}).get('devices') or {}).get(key) if key else None
    return found if isinstance(found, dict) else None


def entry_key(data, vendor, product, uniq=None):
    """The key `entry` resolves that controller to (its own, or the only stored one of its model where its address is not known), or None."""
    devices = (data or {}).get('devices') or {}
    key = key_of(vendor, product, uniq)
    if key in devices:
        return key
    if not uniq:
        prefix = key_of(vendor, product)
        same = [k for k in devices if k.startswith(prefix)]
        return same[0] if len(same) == 1 else None
    return None


# -- what the live path reads (each tolerant of anything in the file: a bad value is the shipped default) --

MOTORS = ('strong', 'weak')


def _motor(item, index):
    motor = ((item or {}).get('motors') or {}).get(MOTORS[index])
    return motor if isinstance(motor, dict) else {}


# The seated pass (seat_shaker_calrun.seated, `--seated`) is stored beside the empty-chair calibration, never over it: item['seated'].
# Precedence for the readers: what is FELT (the Switch's floors per frequency, the pad's response curve and its linear share) comes from
# the seated reading where there is one, since the seat answers differently with a driver on it; what PROTECTS (the Switch's amplitude
# limits: the lower of the two per frequency; a motor's start: never under the one the empty chair measured, it is the motor's own
# turning threshold) keeps the empty chair's and takes anything stricter the seated pass found. A file without 'seated' reads as before.

def _seated(item):
    seated = (item or {}).get('seated') if isinstance(item, dict) else None
    return seated if isinstance(seated, dict) else {}


def _seated_motor(item, index):
    motor = (_seated(item).get('motors') or {}).get(MOTORS[index]) if isinstance(_seated(item).get('motors'), dict) else None
    return motor if isinstance(motor, dict) else {}


def _felt_curve(item, index):
    """One motor's response curve for the live path: the seated one where there is one, from no lower a magnitude than the empty chair's
    start (the motor does not turn under it: points under it are cut and the curve begins there at its level interpolated), else the empty one."""
    empty = ss.clean_curve(_motor(item, index).get('curve'))
    seated = ss.clean_curve(_seated_motor(item, index).get('curve'))
    if not seated:
        return empty
    start = empty[0][0] if empty else None
    if start is None:
        try:
            value = float(_motor(item, index).get('start'))
            start = value if 0.0 < value <= 1.0 else None
        except (TypeError, ValueError):
            start = None
    if start is None or seated[0][0] >= start - 1e-9:
        return seated
    kept = [p for p in seated if p[0] > start + 1e-9]
    before = [p for p in seated if p[0] <= start + 1e-9]
    if not kept:
        return empty
    level = before[-1][1] + (kept[0][1] - before[-1][1]) * (start - before[-1][0]) / (kept[0][0] - before[-1][0]) if len(before) else kept[0][1]
    return ss.clean_curve([(start, level)] + kept) or empty


def erm_curves(item):
    """(strong, weak): each motor's response curve for seat_shaker.curve_magnitude, or None (the seated one where there is one: _felt_curve)."""
    return tuple(_felt_curve(item, i) for i in (0, 1))


# The demand: what the telemetry asks of each output at its 99th percentile BEFORE any ceiling, cap or curve, from shipped real
# captures (RBR and ACR through the synth at strengths 100 %): the commanded amplitude (0..1 is the device's range; above 1 is
# asked for and not deliverable), the larger of the two games' p99s. scripts/dev/shaker-demand.py (output in shaker-demand.txt),
# 2026-12-08, 8 captures per game (the first 180 s of each, spread over the folder; one rig, one driver). The Switch's low band
# carries the engine part (hd_engine: firing, clunk and surge over the crossover), its high band the traction pulses (hd_traction).
# The synth's traction targets are logarithmic above 2.5 x the tyre's peak slip (seat_shaker.slip_target) and otherwise unchanged;
# what they ask over the device's range (amplitude 1) is compressed by the response curve, which ends at the device's max at the
# top of this demand (DEMAND_TOP_AMP, p99.95), so an output is at its cap for at most 0.05 % of the time it is commanded.
# None: not commanded in the captures (the weak motor), the shipped linear share then stays.
DEMAND_P99_AMP = {'erm_strong': 1.287, 'erm_weak': None, 'hd_low': 0.371, 'hd_high': 1.35}
DEMAND_TOP_AMP = {'erm_strong': 1.476, 'hd': 1.366}     # p99.95 (the Switch's: the larger of its engine 0.411 and its traction 1.366)


def demand_cap(kind, item=None):
    """The amplitude an output's synth levels may reach before the curve and at which the curve ends at the device's max: the top of
    the real demand (DEMAND_TOP_AMP, p99.95), at least 1. `kind`: 'erm_strong' or 'hd'. A stored calibration's knee entry carries
    its own ('xmax') where it has one."""
    stored = ((item or {}).get('knee') or {}) if isinstance(item, dict) else {}
    value = stored.get('xmax') if isinstance(stored, dict) else None
    try:
        value = float(value if value is not None else DEMAND_TOP_AMP.get(kind) or 1.0)
    except (TypeError, ValueError):
        value = 1.0
    return min(max(value, 1.0), 2.0)


def demand_mg(amplitude, slope):
    """The level in mg at the seat the shared line asks for at a commanded `amplitude`: FEEL_MG x (1 + slope x amplitude)
    (seat_shaker.feel_curve before its knee; `slope` the rig's feel_slope). None where either is unknown."""
    if amplitude is None or not slope:
        return None
    return ss.FEEL_MG * (1.0 + slope * amplitude)


def knee_entry(kind, capability, maximum, demand=None, amplitude=None, slope=None):
    """The chosen linear share of an output's response curve and why: {'share', 'capability' (the highest level it delivers while
    still linear, mg at the seat, from the phone), 'demand' (p99, mg), 'max' (its most under the 1.0 cap and the duty guard),
    'why'}. The share is clamp(capability / demand, 0.5, 1): 1.0 where the output delivers the demand linearly (1:1 all the
    way), else the bottom share of the demand plays 1:1 and the rest is compressed into the headroom up to `max`; the shipped
    share (None) where the demand or the capability is unknown. The demand: `demand` in mg, else the shipped p99 of
    `kind` (DEMAND_P99_AMP) through the rig's `slope` (demand_mg), or `amplitude` given."""
    if demand is None:
        demand = demand_mg(amplitude if amplitude is not None else DEMAND_P99_AMP.get(kind), slope)
    share = ss.knee_share(capability, demand)
    if share is None:
        why = "the demand at the 99th percentile is not known for {}: the shipped share {:.2f} stays".format(kind, ss.KNEE)
    else:
        why = "{} delivers {:.0f} mg linearly (most {}) against a demand of {:.0f} mg (p99): {}".format(
            kind, capability, '-' if not maximum else '{:.0f} mg'.format(maximum), demand,
            "1:1 all the way" if share >= 1.0 else "the bottom {:.0f} % of the demand 1:1, the rest compressed into the headroom".format(100.0 * share))
    return {'share': share, 'capability': capability, 'demand': demand, 'max': maximum, 'why': why}


def hd_knees(item):
    """{band: linear share} stored for the Switch (item['knee'], per band), only the valid ones."""
    out = {}
    for band, entry in ((item or {}).get('knee') or {}).items():
        try:
            share = float((entry or {}).get('share'))
        except (TypeError, ValueError):
            continue
        if ss.KNEE_SHARES[0] <= share <= ss.KNEE_SHARES[1]:
            out[band] = share
    return out


def erm_knee(item):
    """The linear share stored for a pad's motors (item['knee']['share'], the seated pass's where there is one), None where there is none (the shipped one)."""
    for knee in ((_seated(item).get('knee') if isinstance(_seated(item).get('knee'), dict) else None), (item or {}).get('knee')):
        try:
            share = float((knee or {}).get('share'))
        except (TypeError, ValueError, AttributeError):
            continue
        if ss.KNEE_SHARES[0] <= share <= ss.KNEE_SHARES[1]:
            return share
    return None


def erm_starts(item):
    """(strong, weak): each motor's measured start (None where it was not measured), for seat_shaker.erm_start."""
    out = []
    for i in (0, 1):
        start = _motor(item, i).get('start')
        out.append(float(start) if isinstance(start, (int, float)) and 0.0 < start <= 1.0 else None)
    return tuple(out)


def hd_floors(item):
    """{band: ((Hz, floor), ...)} of a Switch controller, for seat_shaker_hd.HdMapper(floors=); {} where not measured. A seated pass's low
    band (item['seated']['floors']) replaces the empty chair's where it is fit to use; the high band is the empty chair's."""
    from .seat_shaker_hd import clean_floors
    out = clean_floors((item or {}).get('floors'))
    try:
        seated = clean_floors({'low': _seated(item).get('floors', {}).get('low')})
    except AttributeError:
        seated = {}
    out.update(seated)
    return out


def hd_limits(item, side=None):
    """A Switch controller's measured amplitude limits ([[Hz, limit or None]]) for seat_shaker_hd.HdMapper(limits=);
    () where not measured. The sweep's per-side check of the ladder's top ('sweep_sides': {left, right, both: {'limits': [[Hz, limit, onset,
    mg]]}}) is in it too: with `side`, that side's rows; without, the lowest limit at each frequency over every side (what both actuators
    playing together must stay under). The seated pass's limits count too, the lower of the two (see _seated). Files without the sweep or the seated pass read as before."""
    from .seat_shaker_hd import clean_limits
    try:
        rows = {}
        for hz, limit in [row[:2] for row in (item or {}).get('limits') or ()]:
            rows[hz] = limit
    except (TypeError, ValueError, AttributeError, IndexError):
        return ()
    ladder = dict(rows)
    try:
        # (protection: the empty chair's limits, and the seated pass's where lower: its flat 'limits' and its sweep_sides' own)
        for part in (item or {}, _seated(item)):
            sides = part.get('sweep_sides') or {}
            flat = part.get('limits') or () if part is not item else ()
            for name in ((side,) if side else tuple(sides)):
                flat = tuple(flat) + tuple((sides.get(name) or {}).get('limits') or ())
            for row in flat:
                hz, limit = row[0], row[1]
                if limit is not None and (rows.get(hz) is None or limit < rows[hz]):
                    rows[hz] = limit
        return clean_limits(sorted(rows.items(), key=lambda kv: kv[0]))
    except (TypeError, ValueError, AttributeError, IndexError):          # (a malformed sweep part leaves the ladder's own limits)
        try:
            return clean_limits(sorted(ladder.items(), key=lambda kv: kv[0]))
        except (TypeError, ValueError):
            return ()


HD_RESPONSE_SOURCES = ('acc',)   # the sweep's rows a response is read from: a tone the phone read at its true frequency (not 'acc_alias': over half its rate, 'unseen', ...)
ALIAS_SLOPE_TOL = 1.5            # an 'acc_alias' row (a fit at the true frequency over the phone's Nyquist, repeatable to 0 to 3 % and continuous across it in the 2026-12 tests)
                                 # joins a response while its signed log-log slope to the row before it is no steeper a FALL than this times the steepest rise between true-frequency rows (and rises by ALIAS_RISE_MAX at most)
ALIAS_RISE_MAX = 1.0             # the most an alias row may rise over the row before it, as a log-log slope (past the response's peak it falls)
ALIAS_REACH = 1.5                # and no further over the last true-frequency row than this ratio (the engine's band needs a few tens of Hz over it, no more)


def _response_table(rows, amp, sources, alias_tol=None):
    """([(Hz, gain)], [Hz of the alias rows kept]) from a sweep's `rows` ((Hz, mg, source)) at amplitude `amp`. `alias_tol`: with 'acc_alias' not in `sources`, the alias rows
    that continue the true-frequency ones (signed log-log slope to the row before: a fall of at most alias_tol x the steepest rise among the true rows, a rise of at most ALIAS_RISE_MAX; within ALIAS_REACH of the last true row), in rising order up to the first that does not."""
    def clean(selected):
        table = []
        for hz, gain in sorted(selected):
            if hz > 0.0 and gain > 0.0 and math.isfinite(gain) and (not table or hz > table[-1][0]):
                table.append((hz, gain))
        return table
    table = clean((float(f), float(mg) / amp) for f, mg, source in rows if mg and source in sources)
    kept = []
    if alias_tol and 'acc_alias' not in sources and len(table) >= 2:
        steepest = max((math.log(b[1] / a[1]) / math.log(b[0] / a[0]) for a, b in zip(table, table[1:])), default=0.0)         # (the steepest RISE among the true rows)
        reach = table[-1][0] * ALIAS_REACH
        for hz, gain in clean((float(f), float(mg) / amp) for f, mg, source in rows if mg and source == 'acc_alias' and float(f) > table[-1][0]):
            before = table[-1]
            slope = math.log(gain / before[1]) / math.log(hz / before[0])        # (signed: past the response's peak it falls; a rise there is no continuation)
            if hz > reach or slope > ALIAS_RISE_MAX or slope < -alias_tol * max(steepest, 1.0):
                break
            table.append((hz, gain))
            kept.append(hz)
    return table, kept


def hd_responses_flagged(item, sources=HD_RESPONSE_SOURCES, alias_tol=ALIAS_SLOPE_TOL):
    """(hd_responses, {mode: [Hz of its alias rows kept]})."""
    out, aliased = {}, {}
    for part in (_seated(item), item or {}):
        sides = part.get('sweep_sides') if isinstance(part, dict) else None
        if not isinstance(sides, dict) or not sides:
            continue
        try:
            amp = float(part.get('sweep_amp') or part.get('sweep_response_amp') or 0.9)
            for mode in ('both', 'right', 'left'):
                table, kept = _response_table((sides.get(mode) or {}).get('response') or (), amp, sources, alias_tol)
                if len(table) >= 2:
                    out[mode] = tuple(table)
                    aliased[mode] = kept
        except (TypeError, ValueError, AttributeError):
            out, aliased = {}, {}
            continue
        if 'both' in out:
            break
    return out, aliased


def hd_responses(item, sources=HD_RESPONSE_SOURCES, alias_tol=ALIAS_SLOPE_TOL):
    """The Switch's seated (else the empty chair's) response from its per-side sweep, for seat_shaker_engine.EngineLaw: {mode: ((Hz, mg at the body per
    unit of amplitude), ...)} rising, modes 'both' (every actuator at that amplitude), 'right' and 'left'. The rows the phone read at the tone's own
    frequency (`sources`, HD_RESPONSE_SOURCES) and, over about 200 Hz where the sweep's rows are fits at the true frequency over the phone's Nyquist, those that
    continue them (ALIAS_SLOPE_TOL; `alias_tol` None: none; hd_responses_flagged says which). The response is linear in amplitude up to the ceiling (the limits say
    where it stops being), so a row at the sweep's amplitude is divided by it. With 'acc_alias' in `sources` every such row counts (an estimate of what was played
    there, for the check scripts). {} where there is no sweep."""
    return hd_responses_flagged(item, sources, alias_tol)[0]


def hd_feel_mg(item):
    """The seat's mg at the feel threshold of this controller's calibration (a seated one: SEATED_FEEL_MG, as stored in its conditions), else the shipped FEEL_MG."""
    try:
        value = float(((item or {}).get('conditions') or {}).get('feel_mg'))
        return value if value > 0.0 else ss.FEEL_MG
    except (TypeError, ValueError, AttributeError):
        return ss.FEEL_MG


def hd_own(item):
    """What a Switch controller's own sensor saw per unit of amplitude: ((Hz, m/s2), ...) rising, both bands, for the
    live watch on its response (seat_shaker_hd.SagWatch); None where it was not measured. 'spread': hd_spread."""
    out = []
    try:
        for hz, gain in sorted((float(f), float(g)) for f, g in (item or {}).get('own') or () if g):
            if hz > 0.0 and gain > 0.0 and math.isfinite(gain) and (not out or hz > out[-1][0]):
                out.append((hz, gain))
    except (TypeError, ValueError):
        return None
    return tuple(out) if len(out) >= 2 else None


def hd_spread(item):
    """How far a Switch controller's repeated bursts were apart (share of their mean; None where not measured)."""
    try:
        return _spread((item or {}).get('repeat'))
    except TypeError:
        return None


def erm_far(item):
    """What the OTHER controller's sensor saw of a pad's motors: (strong, weak), each ((magnitude, m/s2), ...) rising
    or None. For the live watch on the Switch's response: the pad's part of what its sensor sees."""
    out = []
    for i in (0, 1):
        rows = []
        try:
            for step in _motor(item, i).get('steps') or ():
                if step.get('far_net'):
                    rows.append((float(step['m']), float(step['far_net'])))
        except (TypeError, ValueError, KeyError, AttributeError):
            rows = []
        out.append(tuple(sorted(rows)) or None)
    return tuple(out)


KICK_REST = 0.15                 # s a motor has to have been off before a kick, where its fall was not measured


def erm_fall(item):
    """Each motor's measured time to fall to 37 % after it is switched off (s; 'fall_37' at its start), None where it
    was not measured: (strong, weak). A rotor that was off for less still turns."""
    out = []
    for index in (0, 1):
        try:
            value = _motor(item, index).get('fall_37')
            out.append(float(value) if value is not None and 0.0 < float(value) < 5.0 else None)
        except (TypeError, ValueError, AttributeError):
            out.append(None)
    return tuple(out)


def erm_speeds(item):
    """The pad's strong motor's speed per magnitude: ((magnitude, Hz), ...) rising, from the steps whose speed was
    told; None where there are fewer than two. For seat_shaker_process.hand_back."""
    rows = []
    try:
        for step in _motor(item, 0).get('steps') or ():
            if step.get('hz'):
                rows.append((float(step['m']), float(step['hz'])))
    except (TypeError, ValueError, KeyError, AttributeError):
        return None
    rows = sorted(set(rows))
    if any(b[1] < 0.97 * a[1] for a, b in zip(rows, rows[1:])):          # (a speed that falls as the magnitude rises is a table mixing two sensors' readings)
        return None
    return tuple(rows) if len(rows) >= 2 else None


def erm_model(item, motor):
    """A motor's stored dynamic model (calibration's 'erm_model': seat_shaker_erm.ErmModel with its per-rate corrections in `.rates`), or None
    where it was not measured or is not whole. `motor`: 'strong', 'weak' or its index. Where the pad has a usable seated pass (item['seated']['motors'][name]
    ['steps']) the model's output map and top drive are the seated ones (a driver damps the empty mount's resonance; the empty chair's peak would cap
    the drive too low); a file without one reads as the empty chair's; a calibration made seated (conditions.seated) is used as stored. For the synth, later."""
    name = MOTORS[motor] if isinstance(motor, int) and motor in (0, 1) else motor
    entry = ((item or {}).get('erm_model') or {}).get(name) if isinstance(item, dict) and isinstance((item or {}).get('erm_model'), dict) else None
    if not isinstance(entry, dict):
        return None
    from .seat_shaker_erm import ErmModel, with_seated
    model = ErmModel.from_dict(entry)
    if model is None or model.motor != name:
        return None
    if (item.get('conditions') or {}).get('seated'):      # (the calibration is itself the seated one: its map is the seated response, in the shaker's units: nothing to swap in)
        return model
    try:
        seated = ((item.get('seated') or {}).get('motors') or {}).get(name) or {}
        empty = ((item.get('motors') or {}).get(name) or {}).get('steps')
        return with_seated(model, empty, seated.get('steps'))
    except (AttributeError, TypeError, KeyError):
        return model


def clunk_on_erm(item):
    """Whether the pad's strong motor plays the gear change's clunk: True unless its calibration measured that it
    cannot (clunk_view)."""
    return ((item or {}).get('clunk') or {}).get('on_erm') is not False


def crossover(data=None):
    """The crossover (Hz) the newest calibration of a pad with a Switch controller found, or None."""
    pairs = [p for p in ((load() if data is None else data).get('pairs') or {}).values()
             if isinstance(p, dict) and isinstance(p.get('crossover'), (int, float))]
    return max(pairs, key=lambda p: str(p.get('date')))['crossover'] if pairs else None


def pair_ratios(data, erm_key):
    """The transfer between a pad and the Switch controller it was calibrated with: ((Hz, the Switch at full amplitude
    over the pad's strong motor at full), ...) with the frequencies rising, from the newest pair of that pad; None
    where there is none. For seat_shaker_hd.take_load."""
    pairs = [p for k, p in ((data or {}).get('pairs') or {}).items()
             if isinstance(p, dict) and k.split('|')[0] == erm_key and isinstance(p.get('ratios'), list)]
    if not pairs:
        return None
    out = []
    try:
        for row in sorted(r for r in max(pairs, key=lambda p: str(p.get('date')))['ratios'] if r[1] is not None):
            hz, value = float(row[0]), float(row[1])
            if hz > 0.0 and value > 0.0 and math.isfinite(value) and (not out or hz > out[-1][0]):
                out.append((hz, value))
    except (TypeError, ValueError, IndexError):
        return None
    return tuple(out) or None


def take_pending():
    """What a finished calibration wants set once in the app's settings ({'crossover': Hz or None, 'strengths':
    {controller key: %}, 'date'}), marked as taken in the file; None where there is nothing new."""
    data = load()
    pending = data.get('pending')
    if not isinstance(pending, dict):
        return None
    data = dict(load(fresh=True))
    pending = data.pop('pending', None)
    if not isinstance(pending, dict):
        return None
    save(data)
    return pending


# -- the analysis (numpy; never imported by the shaker's process) --

class Stream:
    """A sensor's samples: t (s, the run's clock), a (n x 3, m/s2), g (n x 3, deg/s)."""

    def __init__(self, t, a, g):
        import numpy as np
        self.t = np.asarray(t, float)
        self.a = np.asarray(a, float).reshape(-1, 3)
        self.g = np.asarray(g, float).reshape(-1, 3)

    def __len__(self):
        return len(self.t)

    def cut(self, t0, t1):
        keep = (self.t >= t0) & (self.t < t1)
        return Stream(self.t[keep], self.a[keep], self.g[keep])


def sample_rate(stream):
    """Hz, from the median step of the sample times; None with fewer than 10 samples."""
    import numpy as np
    if stream is None or len(stream) < 10:
        return None
    steps = np.diff(stream.t)
    steps = steps[steps > 1e-5]
    return float(1.0 / np.median(steps)) if len(steps) else None


def _detrended(stream, what):
    import numpy as np
    x = getattr(stream, what)
    if len(x) < 8:
        return None
    t = stream.t - stream.t.mean()
    basis = np.stack([np.ones_like(t), t], axis=1)
    return x - basis @ np.linalg.lstsq(basis, x, rcond=None)[0]


def rms(stream, what='a'):
    """The vibration in a window: the root of the three axes' summed variance about a straight line (gravity and a
    slow lean taken out). A folded vibration keeps its power, so this holds above Nyquist too. None: too few samples."""
    import numpy as np
    x = None if stream is None else _detrended(stream, what)
    return None if x is None else float(np.sqrt((x * x).sum(axis=1).mean()))


TONE_SEARCH = 0.015              # the fitted sine's frequency is looked for this far either side of the one played
TONE_TRIES = 31


def tone(stream, hz, what='a', search=None, tries=None):
    """The RMS (three axes) of the sine of `hz` in a window, fitted on the sample times with a mean and a slope: where
    `hz` is over Nyquist this is its folded line, exactly. The controller's clock, the sensor's and the time stamps
    (hid-nintendo makes its own up from the reports' mean interval) do not agree to better than a part in a hundred
    or so, so the best fit within TONE_SEARCH of `hz` is taken (the rest is fitted the same way, so the noise it is
    compared with is as large). None where the window is too short or the fit cannot tell the sine from the mean (a
    fold onto 0 Hz or Nyquist: clear_frequency avoids those). `search`: the frequency range to look in (default
    TONE_SEARCH); `tries`: how many frequencies are tried across it (default TONE_TRIES)."""
    import numpy as np
    if stream is None or len(stream) < 16:
        return None
    t = stream.t - stream.t.mean()
    x = getattr(stream, what)
    span = max(float(np.ptp(t)), 1e-9)
    tries = tries or TONE_TRIES
    best = None
    for k in range(tries):
        w = 2.0 * math.pi * hz * (1.0 + (TONE_SEARCH if search is None else search) * (2.0 * k / (tries - 1) - 1.0))
        basis = np.stack([np.sin(w * t), np.cos(w * t), np.ones_like(t), t / span], axis=1)
        if k == tries // 2 and np.linalg.cond(basis) > 20.0:
            return None
        coef = np.linalg.lstsq(basis, x, rcond=None)[0]
        value = float(np.sqrt(0.5 * (coef[0] ** 2 + coef[1] ** 2).sum()))
        best = value if best is None or value > best else best
    return best


def fold(hz, rate):
    """Where a vibration of `hz` shows on a sensor sampling at `rate`: 0 .. rate / 2."""
    x = hz % rate
    return min(x, rate - x)


def clear_frequency(hz, rates, step=1.0 / 32.0, reach=6):
    """`hz` moved by as few of the Switch's frequency steps (2^(1/32)) as needed so that on no sensor (`rates`, Hz) it
    folds within BAD_ALIAS_HZ of 0 Hz or of Nyquist, nor has its second or third harmonic fold within HARMONIC_HZ of
    itself (at a quarter or a third of a sample rate: 50, 66.7, 150 Hz at 200 Hz; a response that is no longer linear
    would hide in the sine there); unchanged where it already is clear or nothing within `reach` steps is."""
    def bad(f):
        return any(r and (fold(f, r) < BAD_ALIAS_HZ or r / 2.0 - fold(f, r) < BAD_ALIAS_HZ
                          or any(abs(fold(k * f, r) - fold(f, r)) < HARMONIC_HZ for k in (2, 3))) for r in rates)
    for n in range(reach + 1):
        for sign in ((1,) if n == 0 else (1, -1)):
            f = hz * 2.0 ** (sign * n * step)
            if not bad(f):
                return f
    return hz


def peak_hz(stream, rate):
    """The strongest line in a window's acceleration (Hz, 3 Hz up to Nyquist: folded where the vibration is faster);
    None where there are too few samples."""
    import numpy as np
    x = None if stream is None else _detrended(stream, 'a')
    if x is None or not rate or len(x) < 32:
        return None
    n = len(x)
    window = np.hanning(n)[:, None]
    power = (np.abs(np.fft.rfft(x * window, axis=0)) ** 2).sum(axis=1)
    freqs = np.fft.rfftfreq(n, 1.0 / rate)
    power[freqs < 3.0] = 0.0
    k = int(np.argmax(power))
    if 0 < k < len(power) - 1 and power[k] > 0.0:               # (the peak between two bins: a parabola through three)
        a, b, c = power[k - 1], power[k], power[k + 1]
        shift = 0.5 * (a - c) / (a - 2.0 * b + c) if a - 2.0 * b + c else 0.0
        return float((k + shift) * rate / n)
    return float(freqs[k])


def beat(stream, rate, low=1.0, high=30.0, smooth_s=0.02):
    """The slow throb of a window's vibration: (Hz, depth) of the strongest line between `low` and `high` in its
    power (the three axes' squares together, smoothed over `smooth_s`), the depth as that line's swing over the mean
    power (0: steady; 1: the power goes to nothing and back). Two motors turning at different speeds throb at the
    difference. (None, 0.0) with too few samples."""
    import numpy as np
    x = None if stream is None else _detrended(stream, 'a')
    if x is None or not rate or len(x) < 64:
        return None, 0.0
    power = (x * x).sum(axis=1)
    k = max(int(round(rate * smooth_s)), 1)
    power = np.convolve(power, np.ones(k) / k, mode='valid')
    mean = float(power.mean())
    if not mean > 0.0:
        return None, 0.0
    window = np.hanning(len(power))
    lines = np.abs(np.fft.rfft((power - mean) * window)) * 2.0 / window.sum()
    freqs = np.fft.rfftfreq(len(power), 1.0 / rate)
    keep = (freqs >= low) & (freqs <= high)
    if not keep.any():
        return None, 0.0
    i = int(np.argmax(np.where(keep, lines, 0.0)))
    return float(freqs[i]), float(lines[i] / mean)


def summing(a, b, both):
    """How two outputs add, from what each delivers alone and both together (the same measure for all three):
    ('amplitude' | 'power' | 'less' | 'cancel' | 'unclear', both over the power sum). 'amplitude': the levels add
    (in step); 'power': their powers add (unrelated vibrations: what the load sharing assumes); 'less': under the
    power sum; 'cancel': under the stronger one alone; 'unclear': the weaker is under a quarter of the stronger, where
    the laws are within 3 % of each other. (None, None) where one is missing."""
    if not (a and b and both) or a <= 0.0 or b <= 0.0:
        return None, None
    power, top = math.hypot(a, b), max(a, b)
    ratio = both / power
    if min(a, b) < 0.25 * top:
        return 'unclear', ratio
    if both < 0.9 * top:
        return 'cancel', ratio
    if both >= 0.5 * (a + b + power):
        return 'amplitude', ratio
    return ('power' if ratio >= 0.85 else 'less'), ratio


# The two kinds of vibration actuator in controllers, and what is known of the devices that carry them. The
# measuring (check, interaction, calibration) goes by the KIND, the device is data:
#   'erm': eccentric rotating mass. Speed and strength are one thing (the magnitude sets both), it spins up and down
#          (tens of ms), and it is played through the kernel's FF_RUMBLE: two motors, strong and weak.
#   'lra': linear resonant actuator / voice coil. Frequency and amplitude are apart, it answers within a period, and
#          it needs a protocol of its own (here: the Switch's HD rumble, over hidraw through the daemon's relay).
# 'imu': the motion sensor's (accelerometer counts per g, gyro counts per deg/s) where the kernel's node does not
# say; 'verified': how it was measured on hardware (None: never).
DEVICES = {
    (0x054c, 0x05c4): {'name': 'DualShock 4', 'kind': 'erm', 'protocol': 'ff_rumble', 'imu': (8192, 1024), 'verified': 'USB'},
    (0x054c, 0x09cc): {'name': 'DualShock 4 (v2)', 'kind': 'erm', 'protocol': 'ff_rumble', 'imu': (8192, 1024), 'verified': None},
    # (voice coils the kernel plays as FF_RUMBLE: measured and played as a pad, but there is no rotor)
    (0x054c, 0x0ce6): {'name': 'DualSense', 'kind': 'lra', 'protocol': 'ff_rumble', 'imu': (8192, 1024), 'verified': None},
    (0x054c, 0x0df2): {'name': 'DualSense Edge', 'kind': 'lra', 'protocol': 'ff_rumble', 'imu': (8192, 1024), 'verified': None},
    (0x057e, 0x2009): {'name': 'Switch Pro Controller', 'kind': 'lra', 'protocol': 'switch_hd', 'imu': (4096, 14247), 'verified': 'USB'},
}
UNKNOWN_IMU = (8192, 1024)       # (only where the node gives no resolution; the gravity scale then corrects the size)


def device_info(vendor, product, kind='erm'):
    """What is known of a controller (DEVICES); an unknown one is taken by what it offers: FF_RUMBLE is an 'erm' pad
    whatever its make, and is measured the same way where it has a motion sensor."""
    known = DEVICES.get((vendor, product))
    if known is not None:
        return known
    return {'name': None, 'kind': kind, 'protocol': 'ff_rumble' if kind == 'erm' else None, 'imu': UNKNOWN_IMU, 'verified': None}


def imu_resolution(vendor, product=None):
    """The fallback (accelerometer, gyro) resolution of a controller's motion sensor: its own entry, else another
    device's of that maker, else UNKNOWN_IMU."""
    if (vendor, product) in DEVICES:
        return DEVICES[(vendor, product)]['imu']
    return next((d['imu'] for (v, _p), d in sorted(DEVICES.items()) if v == vendor), UNKNOWN_IMU)


EXPONENT = {'amplitude': 1.0, 'power': 2.0}
DELAY_MAX = 0.06                 # s: the most an output is held back to start with the other
DELAY_MIN = 0.02                 # s: under one packet period a difference is not worth a delay


def interaction_use(entry):
    """What the synth takes from a stored interaction pass (seat_shaker_calrun.interact; None: nothing measured):
    {'motors': the exponent the pad's two motors add by (2: powers, 1: amplitudes), 'pair': the same between the
    pad and the other controller, 'delay': s the other controller's start is held back when the pad's motor starts
    from off (measured only; the process no longer holds the Switch back): the measured gap from rest, at most DELAY_MAX; 0 where that is under
    DELAY_MIN, where the pad is not the slower one, or where a motor that already turns answers within DELAY_MIN
    ('running': then the two are together most of the time and a hold would part them more often than join), 'fill': whether the pad's weak motor adds under the
    other controller's tone without taking it over, 'kick': per motor ((target magnitude, s of full magnitude) ... ascending: seat_shaker_process.Kick) at a start from off,
    or None (kick_verdict)}. A law that was not clearly measured ('less', 'cancel',
    'unclear': what one place of the chair saw) stays the power sum of unrelated vibrations."""
    use = {'motors': 2.0, 'pair': 2.0, 'delay': 0.0, 'fill': False, 'kick': [None, None]}
    if not isinstance(entry, dict):
        return use
    try:
        laws = entry.get('sum') or {}
        for key in ('motors', 'pair'):
            law = list(laws.get(key) or ()) + [None] * 3
            # (amplitudes only where the pass saw it twice and clearly: 'confirmed'. Motors at unrelated speeds add
            # as powers, and one burst on one sensor is no evidence against that.)
            use[key] = EXPONENT.get(law[0], 2.0) if law[0] != 'amplitude' or law[2] is True else 2.0
        timing = entry.get('delay') or {}
        gap, running = timing.get('gap'), timing.get('running')
        number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        spread = lambda key: timing[key] if number(timing.get(key)) and timing[key] > 0.0 else 0.0
        if number(gap) and number(running) and gap - spread('gap_sd') >= DELAY_MIN and running - spread('running_sd') >= DELAY_MIN:
            use['delay'] = min(float(gap), DELAY_MAX)
        use['fill'] = (entry.get('fill') or {}).get('useful') is True
        for i, name in enumerate(MOTORS):
            kick = ((entry.get('kick') or {}).get(name) or {}).get('use')
            times = kick.get('times') if isinstance(kick, dict) else None
            if isinstance(times, dict):
                table = []
                for t, v in times.items():
                    try:                                         # (a key that is no number drops only itself)
                        if number(v) and 0.0 < float(t) <= 1.0 and 0.0 <= v <= KICK_MAX_S:
                            table.append((float(t), float(v)))
                    except (TypeError, ValueError):
                        pass
                if table:
                    use['kick'][i] = tuple(sorted(table))
    except (TypeError, AttributeError, IndexError):
        return {'motors': 2.0, 'pair': 2.0, 'delay': 0.0, 'fill': False, 'kick': [None, None]}
    return use


def delay_why(entry):
    """Why no start is held back although the pad starts DELAY_MIN or more behind from rest (a line for the log), or
    None where that is not the case (a start is held, or there is no such gap)."""
    timing = (entry or {}).get('delay') if isinstance(entry, dict) else None
    gap = (timing or {}).get('gap') if isinstance(timing, dict) else None
    if not isinstance(gap, (int, float)) or gap < DELAY_MIN or interaction_use(entry)['delay']:
        return None
    running = timing.get('running')
    return ("from rest the pad starts {:.0f} ms after the other controller, but {}: no start is held back".format(
        1000.0 * gap, "with its motor turning that was not measured" if not isinstance(running, (int, float))
        else "with its motor already turning only {:+.0f} ms (spreads {:.0f} and {:.0f} ms; both gaps have to be {:.0f} ms beyond theirs)".format(
            1000.0 * running, 1000.0 * (timing.get('gap_sd') or 0.0), 1000.0 * (timing.get('running_sd') or 0.0), 1000.0 * DELAY_MIN)))


def interaction_of(data, erm_key):
    """The stored interaction pass of a pad (store_interaction), or None."""
    entry = ((data or {}).get('interactions') or {}).get(erm_key)
    return entry if isinstance(entry, dict) else None


def store_interaction(erm_key, hd_key, found, now=None):
    """Write an interaction pass (seat_shaker_calrun.interact's result) under the pad it was measured with; `hd_key`
    the other controller's or None. Apart from the devices' and pairs' entries: a later calibration leaves it."""
    data = dict(load(fresh=True))
    data['interactions'] = dict(data.get('interactions') or {})
    data['interactions'][erm_key] = dict(found, hd=hd_key, date=time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(now)))
    save(data)
    return data


KICK_OVER = 1.15                 # a kick's peak may be this much over the level without it (settled, or the plain start's own peak)
KICK_GAIN = 0.02                 # s: a kick has to bring 63 % of the level this much sooner to be worth it
KICK_MAX_S = 0.2                 # s: the longest kick that is stored (the pass tests up to this)


def peak_level(stream, t0, t1, floor=0.0):
    """The highest running RMS of a stretch (the noise `floor` taken off), or None."""
    t, env = _envelope(stream, t0 - 0.1, t1 + 0.1, floor)
    if t is None:
        return None
    inside = env[(t >= t0) & (t <= t1)]
    return float(inside.max()) if len(inside) else None


def kick_verdict(rows, feel=None):
    """Whether one ERM motor gets a kick (full magnitude for a time at a start from off; the time depends on the
    magnitude commanded: seat_shaker_process.Kick), from the experiment's rows: each {'target', 'level' (0: no kick;
    1.0), 'seconds', 'overdrive' (the time was computed for this target), 'started' (it turned and held at the target),
    'settled', 'peak' (levels in the unit of `feel`; over several starts: the settled mean, the highest peak), 't63'
    (s from the command to 63 % of the PLAIN start's settled level, None: not reached), and from several starts 'ran'
    (how many ran; 'started': all of them), 'peak_mid' and 't63_sd'}.
    A candidate is a rule for the times: the overdrive times each target was given, or one fixed time. Judged
    target by target, a target gets the candidate's time only where the kick measurably helps and is not felt as
    something the telemetry did not ask for, and 0 (no kick there) everywhere else:
      helps: a target that does not start by itself starts and holds with it ('lowers'), or 63 % of a target's level
             comes KICK_GAIN sooner ('sooner': the most over the targets, s);
      not felt: the peak stays within KICK_OVER of the level without the kick (the PLAIN starts' settled level, or
             their own median peak where that is higher: the running RMS of a steady motor swings by itself; the
             kicked start's own settled level is no reference, a long kick raises it), or under `feel` (the 100 mg
             threshold) where the level is small;
      never worse: a target that runs every time by itself still runs every time with it.
    The candidate that helps the most targets (then the least time in all) is taken, as {target: seconds} over every
    target tested: the synth reads between the targets linearly, so a 0 is where the kick ends. Returns ({'times':
    {target: s}, 'level': 1.0, 'kind', 'lowers', 'sooner'} or None, why)."""
    plain = {r['target']: r for r in rows if not r['level']}
    kicked = [r for r in rows if r['level']]
    candidates = {}
    for r in kicked:
        candidates.setdefault(('fixed', r['seconds']), {})[r['target']] = r
        if r.get('overdrive'):
            candidates.setdefault(('overdrive', None), {})[r['target']] = r
    if not candidates or not plain:
        return None, "not measured"
    passed, felt, useless, stopped = [], 0, 0, 0
    for (kind, _s), group in candidates.items():
        times, lowers, sooner = {t: 0.0 for t in plain}, False, 0.0
        for target, r in group.items():
            base = plain.get(target)
            if base is None:
                continue
            by_itself = base['started']
            if by_itself and not r['started']:                  # (a kick that stops a target from running is a failure)
                stopped += 1
                continue
            if not r['started']:
                useless += 1
                continue
            allowed = KICK_OVER * max(base['settled'] or 0.0, (base.get('peak_mid', base['peak']) or 0.0) if by_itself else 0.0)
            if r['peak'] is not None and r['peak'] > allowed and not (feel and r['peak'] < feel):
                felt += 1
                continue
            gain = 0.0
            if not base.get('ran', 1 if by_itself else 0):      # (it never ran by itself, and runs every time with the kick)
                lowers_here = True
            else:
                lowers_here = False
                if by_itself and r['t63'] is not None and base['t63'] is not None:
                    # (sooner by more than the two means' spreads)
                    gain = base['t63'] - r['t63'] - (base.get('t63_sd') or 0.0) - (r.get('t63_sd') or 0.0)
            if lowers_here or gain >= KICK_GAIN:
                times[target] = r['seconds']
                lowers, sooner = lowers or lowers_here, max(sooner, gain)
            else:
                useless += 1
        helped = [t for t, v in times.items() if v > 0.0]
        if helped:
            passed.append(({'times': times, 'level': 1.0, 'kind': kind, 'lowers': lowers, 'sooner': sooner}, len(helped), sum(times.values())))
    if passed:
        best = min(passed, key=lambda c: (-c[1], c[2]))[0]
        return best, "{}{}{}".format("starts a level that does not start by itself" if best['lowers'] else "",
                                     "; " if best['lowers'] and best['sooner'] >= KICK_GAIN else "",
                                     "63 % comes {:.0f} ms sooner".format(1000.0 * best['sooner']) if best['sooner'] >= KICK_GAIN else "")
    return None, "no kick: {} overshoot (a bump nobody asked for), {} stop a target running, {} neither lower the start nor bring 63 % {:.0f} ms sooner".format(
        felt, stopped, useless, 1000.0 * KICK_GAIN)


TRUST_HZ = 100.0                 # Hz up to which a motion sensor's level is taken as absolute: over it the sensors' own low-pass
                                 # takes a vibration down (a Switch tone at 137-160 Hz read 17-23 mg on the pad's sensor and 1 mg on
                                 # its own, and was plain to feel), so a level there is relative only
# What a phone says of the Switch's tones against what each controller's own motion sensor reads (the tools' reading, the
# gravity scale applied): factor = the phone's mg / the sensor's mg at the frequency played, folded view and the sensor's
# own low-pass included. Over TRUST_HZ the sensors under-read (the pad's: 0.4 to 1.1, the Switch's own: 15 to 29), so
# their levels are relative only unless corrected by this table.
# PROVENANCE: one rig (the chair of 2026-12-08), one phone (phyphox, on the bare metal of the seat frame), one pass
# (interact-20261208-181444.npz, geometric means of the repeats; their spread 1 to 38 %, n 1 to 7), made by
# scripts/dev/phone-attenuation.py (its output is scripts/dev/phone-attenuation.txt). Another pad or Switch controller of
# the same model has the same sensor but another seat and mount: a good first figure, not a measurement.
IMU_PHONE = {
    '054c:05c4': ((80.0, 0.75), (99.0, 0.41), (137.0, 1.04), (160.0, 1.11)),      # DualShock 4's sensor
    '057e:2009': ((80.0, 15.41), (99.0, 18.88), (137.0, 17.86), (160.0, 28.96)),      # Switch Pro Controller's sensor
}
IMU_PHONE_SPAN = (64.0, 200.0)   # Hz the table is applied over: the measured 80 to 160 Hz held flat to its ends, no further


def model_key(vendor, product):
    return '{:04x}:{:04x}'.format(int(vendor), int(product))


def phone_factor(model, hz, live=None):
    """The factor phone / sensor for a sensor model ('vvvv:pppp', IMU_PHONE) at `hz` (straight in log frequency between
    the table's points, held at its ends), or None where the table does not cover it (another model, or `hz` outside
    IMU_PHONE_SPAN). `live`: {model: ((Hz, factor), ...)} measured by this run against its phone (phone_table): a point of it within
    1 Hz of `hz` is the factor; the shipped table is the fallback where the phone could not see (over its Nyquist, under its SNR)."""
    for f, v in ((live or {}).get(model) or ()):
        if v and hz is not None and abs(f - hz) <= 1.0:
            return v
    table = IMU_PHONE.get(model)
    if not table or hz is None or not IMU_PHONE_SPAN[0] <= hz <= IMU_PHONE_SPAN[1]:
        return None
    if hz <= table[0][0]:
        return table[0][1]
    for (f0, v0), (f1, v1) in zip(table, table[1:]):
        if hz <= f1:
            return math.exp(math.log(v0) + (math.log(v1) - math.log(v0)) * math.log(hz / f0) / math.log(f1 / f0))
    return table[-1][1]


def anchor_point(point, hz, models, scales, live=None):
    """`point` (hd_point) with 'true': {sensor: response per unit of amplitude in m/s2 at the seat, phone-true} for the
    sensors whose model the table covers at `hz` (gain x the gravity scale x phone_factor); the raw 'gain' is kept."""
    true = {}
    for sensor, gain in point['gain'].items():
        factor = phone_factor((models or {}).get(sensor), hz, live)
        if gain and factor:
            true[sensor] = gain * (scales or {}).get(sensor, 1.0) * factor
    point['true'] = true
    return point


CLEAR = 0.75                     # 'amplitude' counts from this far of the way from the power sum to the plain sum


def clearly_amplitude(a, b, both):
    """Whether two parts' levels plainly add as amplitudes in `both`: at least CLEAR of the way from their power sum
    to their plain sum (summing's own 'amplitude' starts halfway)."""
    if not (a and b and both):
        return False
    power = math.hypot(a, b)
    return both >= power + CLEAR * (a + b - power)


def step_time(stream, t_step, t_end, floor=0.0, mark=0.1, settle=0.3):
    """s from a step of an actuator that already plays (at `t_step`, to a higher level, held until `t_end`) until its
    running RMS has gone `mark` of the way from the level before to the level after (each the mean over `settle` s:
    before the step, and at the end). None where it does not rise or the stretch is too short. As envelope_times,
    with the command's way and half the RMS window in it."""
    import numpy as np
    t, env = _envelope(stream, t_step - settle - 0.1, t_end, floor)
    if t is None:
        return None
    before, after = env[(t >= t_step - settle) & (t < t_step - 0.02)], env[(t >= t_end - settle) & (t < t_end)]
    if not len(before) or not len(after):
        return None
    low, high = float(before.mean()), float(after.mean())
    if not high > low * 1.1:
        return None
    hit = np.nonzero((t >= t_step) & (env >= low + mark * (high - low)))[0]
    return float(t[hit[0]] - t_step) if len(hit) else None


def resolve_hz(views, low=5.0, high=400.0, tolerance=4.0):
    """A motor's real speed (Hz) from the lines the sensors saw: `views` is [(line Hz, the sensor's rate)]. Each line
    stands for the frequencies k x rate +/- line; with two sensors of different rates the lowest frequency both agree
    on (within `tolerance`) is the one. (Hz, sure): with one view the line itself and sure only as far as the motor
    is known to turn under that sensor's Nyquist frequency (not known: False). (None, False) with no view."""
    views = [(f, r) for f, r in views if f is not None and r]
    if not views:
        return None, False
    if len(views) == 1 or abs(views[0][1] - views[1][1]) < 1.0:
        return views[0][0], False

    def candidates(line, rate):
        out, k = [], 0
        while k * rate - line <= high:
            out += [c for c in (k * rate - line, k * rate + line) if low <= c <= high]
            k += 1
        return sorted(set(out))
    best = None
    for a in candidates(*views[0]):
        for b in candidates(*views[1]):
            if abs(a - b) <= tolerance and (best is None or 0.5 * (a + b) < best):
                best = 0.5 * (a + b)
    return (best, True) if best is not None else (views[0][0], False)


def noise_of(stream, pieces=6):
    """A sensor at rest: {'a', 'a_max', 'g', 'g_max', 'rate', 'n'}: the acceleration's and the gyro's RMS over the
    whole rest and the largest over `pieces` parts of it (what a real vibration must clear), and 'gravity', the mean
    acceleration in g on its three axes. None: too few samples. Nothing here or in rms/tone takes an axis for up: a
    vibration is the three axes' together, the mean (gravity, wherever it points) taken off each."""
    if stream is None or len(stream) < 16 * pieces:
        return None
    t0, t1 = float(stream.t[0]), float(stream.t[-1]) + 1e-6
    span = (t1 - t0) / pieces
    parts = [stream.cut(t0 + i * span, t0 + (i + 1) * span) for i in range(pieces)]
    return {'gravity': [round(float(v) / G, 4) for v in stream.a.mean(axis=0)],      # (how the controller sits: the mount check)
            'a': rms(stream, 'a'), 'a_max': max(rms(p, 'a') or 0.0 for p in parts),
            'g': rms(stream, 'g'), 'g_max': max(rms(p, 'g') or 0.0 for p in parts),
            'rate': sample_rate(stream), 'n': len(stream)}


def tone_noise(stream, hz, piece_s, search=None, tries=None):
    """The noise a fitted sine of `hz` must clear in a window of `piece_s`: the largest fit over the rest cut in
    pieces that long (a fit over the whole rest averages the noise down, by the root of how many times longer it is).
    None where no piece can be fitted."""
    if stream is None or len(stream) < 16:
        return None
    t0, t1 = float(stream.t[0]), float(stream.t[-1])
    pieces = max(int((t1 - t0 + 1e-6) / piece_s), 1)
    fits = [tone(stream.cut(t0 + i * piece_s, t0 + (i + 1) * piece_s + (1e-6 if i == pieces - 1 else 0.0)), hz, search=search, tries=tries)
            for i in range(pieces)]
    fits = [f for f in fits if f is not None]
    return max(fits) if fits else None


READ_SNR = None                  # the SNR a reading counts from where it is not SNR_MIN: a seated run sets SEATED_SNR_MIN (seated_units); None: SNR_MIN


def read_snr():
    return SNR_MIN if READ_SNR is None else READ_SNR


def snr(value, noise):
    """A reading over the noise it is read on (amplitudes); None where either is missing or the noise is 0."""
    if value is None or not noise or noise <= 0.0:
        return None
    return value / noise


def measurable(value, noise):
    """Whether a reading may be used as a number: SNR_MIN x the noise or more (READ_SNR where a seated run sets it)."""
    ratio = snr(value, noise)
    return ratio is not None and ratio >= read_snr()


def above(value, floor):
    """A measured RMS with the noise's power taken off (0 where it is under it)."""
    return math.sqrt(max(value * value - floor * floor, 0.0))


def _envelope(stream, t0, t1, floor=0.0):
    """(times, the running RMS over ENVELOPE_S with the noise `floor`'s power taken off) of a stretch, the trend taken
    out over the whole stretch (not per window: a slow motor turns less than once in one); (None, None): too short."""
    import numpy as np
    part = None if stream is None else stream.cut(t0, t1)
    x = None if part is None else _detrended(part, 'a')
    if x is None:
        return None, None
    n = max(int(round(ENVELOPE_S * (sample_rate(part) or 200.0))), 4)
    power = np.convolve((x * x).sum(axis=1), np.ones(n) / n, mode='same')
    return part.t, np.sqrt(np.maximum(power - floor * floor, 0.0))


def envelope_times(stream, t_on, t_off, steady, floor=0.0, marks=(0.1, 0.63, 0.9), fall=0.37):
    """({mark: s from t_on until the running RMS first reaches that share of `steady`}, s from t_off until it is back
    under `fall` of it); `steady` and the RMS both with the noise `floor` taken off. None for a mark never reached.
    The times include the command's way to the motor and half the RMS window. The vibration goes with the square of a
    rotor's speed: 63 % of it is later than 63 % of the speed."""
    import numpy as np
    t, env = _envelope(stream, t_on - 0.2, t_off + 1.0, floor)
    if t is None or not steady or steady <= 0.0:
        return {m: None for m in marks}, None
    rise = {}
    for mark in marks:
        hit = np.nonzero((t >= t_on) & (t < t_off) & (env >= mark * steady))[0]
        rise[mark] = float(t[hit[0]] - t_on) if len(hit) else None
    after = np.nonzero((t >= t_off) & (env <= fall * steady))[0]
    return rise, (float(t[after[0]] - t_off) if len(after) else None)


def envelope_at(stream, t_on, after, steady, floor=0.0):
    """The share of `steady` the vibration has reached `after` s from t_on: the running RMS of the ENVELOPE_S that end
    there (0..1; None: no samples there)."""
    import numpy as np
    t, env = _envelope(stream, t_on - 0.2, t_on + after + 0.5, floor)
    if t is None or not steady or steady <= 0.0:
        return None
    return float(min(env[int(np.argmin(np.abs(t - (t_on + after - ENVELOPE_S / 2.0))))] / steady, 1.0))


def clunk_window():
    """(s the gear change's clunk keeps a motor on, the amplitude it starts at): the fixed clunk
    (_Shifts.CLUNK_FIXED x ENGINE_PEAK) decaying with its 0.11 s until the mapper switches the motor off
    (ERM_FLOOR x HYSTERESIS)."""
    start = ss._Shifts.CLUNK_FIXED * ss.ENGINE_PEAK
    off = ss.ERM_FLOOR * ss.ErmMapper.HYSTERESIS
    return (0.11 * math.log(start / off) if start > off else 0.0), start


def clunk_view(share, rise, fall):
    """Whether an ERM motor plays the gear change's clunk, from its measured spin-up: {'window_s', 'share', 'rise_63',
    'fall_37', 'on_erm', 'why'}. `share`: the part of its settled vibration the motor (from rest, at its start
    magnitude, where the clunk plays) has reached when the clunk is over. Under CLUNK_SHARE the motor is still
    spinning up when it is told to stop: what is felt is late, weaker than asked and as long as the spin-down, not a
    0.1 s knock; the clunk then belongs on the Switch controller where one plays. None (not measured): left as it is."""
    window, _amp = clunk_window()
    on = None if share is None else share >= CLUNK_SHARE
    why = ("not measured" if on is None else
           "the motor reaches {:.0%} of its vibration within the clunk's {:.0f} ms".format(share, window * 1000.0))
    return {'window_s': round(window, 3), 'share': share, 'rise_63': rise, 'fall_37': fall, 'on_erm': on, 'why': why}


def ratio(a, b, band=None):
    """How many times `a` is `b`, each {sensor: response or None} as the same sensors saw them: the geometric mean of
    the per-sensor ratios over the sensors that saw both. A sensor's own gain cancels in its ratio, and with a sensor
    on each controller so does where they sit (each is the near one for one output and the far one for the other).
    (ratio, flags): 'folded' where a sensor used does not have both in its band (`band`: the sensors that do; None:
    all), 'one-sided' where only one sensor saw both (it favours the output it sits on). (None, []) where none did."""
    common = [s for s in sorted(a) if a.get(s) and b.get(s)]
    if not common:
        return None, []
    log = sum(math.log(a[s] / b[s]) for s in common) / len(common)
    flags = (['folded'] if band is not None and any(s not in band for s in common) else []) \
        + (['one-sided'] if len(common) == 1 else [])
    return math.exp(log), flags


def scale_of(noise):
    """What a sensor's readings are multiplied by to be on the common scale: 1 / the size of gravity as it read it
    at rest (noise_of's 'gravity', in g). 1 where it has none or the reading is outside SCALE_RANGE."""
    try:
        size = math.sqrt(sum(float(v) ** 2 for v in (noise or {}).get('gravity') or ()))
    except (TypeError, ValueError):
        return 1.0
    return 1.0 / size if SCALE_RANGE[0] <= size <= SCALE_RANGE[1] else 1.0


def seat(views, scales=None):
    """The seat's level in mg from {sensor: a response in m/s2}: the geometric mean over the sensors, each on the
    common scale (`scales`: {sensor: scale_of}). None where a sensor has nothing (None or 0) or there is none."""
    if not views or not all(v and v > 0.0 for v in views.values()):
        return None
    values = [v * (scales or {}).get(s, 1.0) for s, v in views.items()]
    return math.exp(sum(math.log(v) for v in values) / len(values)) / G * 1000.0


def feel_reference(scales):
    """FEEL_MG as each sensor would read it ({sensor: m/s2}), for `ratio` against what an actuator delivers."""
    return {s: ss.FEEL_MG / 1000.0 * G / scale for s, scale in scales.items() if scale}


def erm_motor(steps, noise, repeat=None):
    """One ERM motor from its steps, each {'m', 'own', 'own_g', 'far', 'hz', 'sure', 'rise', 'fall', 'clunk'} (RMS
    values as measured; None where that sensor is missing), and the sensors' noise ({'own': noise_of, 'far': ...}).
    Returns the motor's entry: 'turns' (the smallest step from which every larger one is measurable: SNR_MIN x the
    sensor's noise at rest; None: it never was), 'start' (the magnitude that delivers FEEL_MG at the seat, between two steps; 'turns' where it is
    over that already or it never gets there, the latter with no curve: 'flags'), 'reached' (the first step at or over
    FEEL_MG), 'curve' ((magnitude, mg at the seat) from the start up), 'steps' (each with 'seat'), 'sensors' (those
    the seat's level is from: the ones the motor is measurable on at its top step) and 'full'. A reading under
    SNR_MIN x its sensor's noise is no number: its 'own_net' / 'far_net' is None ('own_snr', 'far_snr' say how far
    it was), and a step where one of those sensors has none has no seat level and is not on the curve."""
    own, far, phone = noise.get('own'), noise.get('far'), noise.get('phone')
    scales = {k: scale_of(n) for k, n in (('own', own), ('far', far)) if n}
    if phone:
        scales['phone'] = scale_of(phone)
    rows = []
    for step in sorted(steps, key=lambda s: s['m']):
        seen = False
        if own and step.get('own') is not None:
            seen = measurable(step['own'], own['a'])
        elif far and step.get('far') is not None:
            seen = measurable(step['far'], far['a'])
        clear = {k: bool(n) and step.get(k) is not None and measurable(step[k], n['a']) for k, n in (('own', own), ('far', far))}
        rows.append(dict(step, seen=bool(seen),
                         own_snr=snr(step.get('own'), own['a']) if own else None,
                         far_snr=snr(step.get('far'), far['a']) if far else None,
                         own_net=above(step['own'], own['a']) if clear['own'] else None,
                         far_net=above(step['far'], far['a']) if clear['far'] else None,
                         phone_net=above(step['phone'], phone['a']) if phone and step.get('phone') is not None
                         and measurable(step['phone'], phone['a']) else None))
    turns = None
    for row in reversed(rows):                          # the smallest step from which every larger one shows too
        if not row['seen']:
            break
        turns = row['m']
    top = rows[-1] if rows else {}
    sensors = [k for k in ('own', 'far') if top.get(k + '_net')]
    if phone and top.get('phone_net'):
        sensors = ['phone']                              # (the phone on the seat is the absolute level: the controllers' sensors are relative)
    for row in rows:
        row['seat'] = seat({k: row[k + '_net'] for k in sensors}, scales) if sensors else None
    valid = [r for r in rows if turns is not None and r['m'] >= turns and r['seat']]
    start = reached = None
    flags = []
    for row in reversed(valid):                         # the smallest step from which every larger one is felt
        if row['seat'] < ss.FEEL_MG:
            break
        reached = row['m']
    if valid and reached is None:
        # (it cannot deliver the threshold: held at its most it would run at full for any level. It plays from its
        # first turn in equal steps of magnitude, as an uncalibrated motor does, under what the others deliver.)
        start = turns
        flags.append('under the feel threshold at its most: plays from its first turn, without the response curve')
    elif valid:
        below = [r for r in valid if r['m'] < reached]
        at = next(r for r in valid if r['m'] == reached)
        if below and at['seat'] > below[-1]['seat']:
            start = round(below[-1]['m'] + (reached - below[-1]['m']) * (ss.FEEL_MG - below[-1]['seat'])
                          / (at['seat'] - below[-1]['seat']), 3)
        else:
            start = reached
            if at['seat'] > ss.FEEL_MG:
                flags.append('over the feel threshold from its first turn')
    points = []
    if start is not None and reached is not None:
        points = ([(start, ss.FEEL_MG)] if start < reached else []) + [(r['m'], r['seat']) for r in valid if r['m'] >= reached]
    curve = ss.clean_curve(points)
    if len(sensors) == 1 and len(scales) > 1 and sensors != ['phone']:
        flags.append("seen by one sensor only: the seat's level is that sensor's")
    out = {'start': start, 'turns': turns, 'reached': reached, 'curve': [list(p) for p in curve] if curve else None,
           'steps': rows, 'sensor': 'seat', 'sensors': sensors, 'scales': {k: round(v, 4) for k, v in scales.items()},
           'flags': flags,
           'full': {'own': top.get('own_net'), 'far': top.get('far_net'), 'hz': top.get('hz'), 'seat': top.get('seat')}}
    if sensors == ['phone']:
        out['full']['phone'] = top.get('phone_net')
    if repeat:
        out['repeat'] = repeat
    return out


def hd_point(ladder, noise_tone):
    """One frequency of the Switch's ladder: `ladder` is [(amplitude, {sensor: fitted RMS or None})], `noise_tone`
    {sensor: the same fit on the rest}. Returns {'gain': {sensor: response per unit of amplitude, a line through 0
    over the steps that are measurable (SNR_MIN x the tone's noise); None where fewer than two are}, 'seen_from': the
    smallest amplitude from which every step is measurable on some sensor, 'detect': {sensor: the amplitude at which
    the line clears SNR_MIN x the noise}, 'snr': {sensor: the top step's fit over the noise}}."""
    sensors = sorted({s for _a, views in ladder for s in views})
    gain, detect = {}, {}
    for s in sensors:
        floor = (noise_tone or {}).get(s) or 0.0
        seen = [(a, v[s]) for a, v in ladder if v.get(s) is not None and v[s] >= read_snr() * floor and v[s] > 0.0]
        if len(seen) >= 2:
            gain[s] = sum(a * r for a, r in seen) / sum(a * a for a, _r in seen)
            detect[s] = read_snr() * floor / gain[s] if gain[s] > 0.0 else None
        else:
            gain[s], detect[s] = None, None
    seen_from = None
    for a, views in sorted(ladder, reverse=True):
        if not any(v is not None and v > 0.0 and v >= read_snr() * ((noise_tone or {}).get(s) or 0.0) for s, v in views.items()):
            break
        seen_from = a
    top = max(ladder, key=lambda row: row[0])[1] if ladder else {}
    return {'gain': gain, 'seen_from': seen_from, 'detect': detect,
            'snr': {s: snr(top.get(s), (noise_tone or {}).get(s)) for s in sensors}}


NONLINEAR = 0.1                  # a response this far under the line through the steps before it: no longer linear
BESIDE = 0.3                     # or this much more beside the sine, as a share of it, than at the steps before (a tenth of
                                 # the power: a difference of two powers, so a fit 4 % low looks like it)
LINEAR_STEPS = 3                 # steps that show before the line through them is trusted


def hd_onset(rows, floor_tone, floor_rms, spread=None):
    """The amplitude from which the actuators' response is no longer linear at one frequency, or None while it is.
    `rows`: [(amplitude, fitted sine RMS, whole RMS)] of one sensor, rising; `floor_tone`, `floor_rms`: the rest's.
    A step counts only where its sine is measurable (SNR_MIN x `floor_tone`).
    Linear: the sine grows with the amplitude (within NONLINEAR, or 3 x `spread`, the controller's repeat spread, where
    that is more, of the line through the steps before it) and what
    there is beside the sine (harmonics and knocks: they fold, but their power stays in the whole RMS) stays the
    share of it that it was at the steps before (within BESIDE of the sine). Either failing is the sign of the
    moving mass reaching the end of its travel, or of the drive saturating. Judged from LINEAR_STEPS steps that show
    on."""
    seen = []
    floor_tone, floor_rms = floor_tone or 0.0, floor_rms or 0.0
    under = max(NONLINEAR, 3.0 * (spread or 0.0))    # (a controller that repeats badly is not judged by its own scatter)
    for amp, sine, whole in rows:
        sine = sine or 0.0
        rest = above(whole or 0.0, sine)             # what there is beside the sine, the noise with it
        beside = above(rest, floor_rms) / sine if sine > 0.0 else 0.0
        if len(seen) >= LINEAR_STEPS:
            line = amp * sum(a * r for a, r, _d in seen) / sum(a * a for a, _r, _d in seen)
            usual = sorted(d for _a, _r, d in seen)[len(seen) // 2]
            # (each by its share AND clear of the noise: a small response is not judged by the noise on it)
            if line - sine > max(under * line, TONE_DETECT * floor_tone) \
                    or (rest > DETECT * floor_rms and beside > usual + BESIDE):
                return amp
        if sine >= read_snr() * floor_tone and sine > 0.0:        # (a step is on the line only as a number: measurable)
            seen.append((amp, sine, beside))
    return None


def in_band(hz, rates):
    """The sensors ({name: rate}) that have `hz` under their Nyquist frequency (None hz: unknown, none)."""
    return {s for s, r in rates.items() if hz is not None and r and hz < r / 2.0 - BAD_ALIAS_HZ}


def hd_floors_from(points, reference, rates, erm_hz=None, feel=None):
    """The Switch's floors: {band: [[Hz, floor, flags]]}. `points`: {band: [(Hz, hd_point)]}; `reference`: {sensor:
    what the floor must deliver as that sensor reads it} (feel_reference: FEEL_MG at the seat) or None. Per
    frequency the floor is the amplitude at which the Switch delivers the reference (ratio: same sensors, in-band
    ones first; its response is a line through 0); never under the amplitude that clears the noise, never over
    FLOOR_MAX (flag 'weak': it does not deliver the reference by then). Over TRUST_HZ the sensors' levels are
    relative only (flag 'unanchored', never 'weak'): the figure can only lower the shipped floor. A figure from a folded view, or from one
    sensor only, can only lower the shipped floor (flag 'aliased'). With no reference: the amplitude that clears the
    noise (flag 'detect'). A frequency nothing showed at keeps the shipped floor (flag 'unseen'). `erm_hz`: unused
    with a reference that is not a motor's (kept for a caller that compares with one). `feel`: Hz -> the threshold in mg
    at that frequency (None: the flat seat_shaker.FEEL_MG); the reference is scaled by it. A point with 'true' (anchor_point: the phone
    table covers its sensors there) is compared in true levels whatever TRUST_HZ: flag 'anchored', never 'unanchored'."""
    from .seat_shaker_hd import FLOOR_MAX, feel_floor
    out = {}
    for band, rows in points.items():
        table = []
        for hz, point in sorted(rows):
            shipped = feel_floor(hz, band=band)
            detects = [d for d in point['detect'].values() if d]
            clear = min(detects) if detects else None
            gains = {s: g for s, g in point['gain'].items() if g}
            flags = []
            if not gains:
                table.append([hz, shipped, ['unseen']])
                continue
            true = {s: g for s, g in (point.get('true') or {}).items() if g}
            value = None
            if reference and true:
                # (phone-true levels: the threshold at this frequency in m/s2 at the seat)
                level = (feel(hz) if feel else ss.FEEL_MG) / 1000.0 * G
                value, _how = ratio({s: level for s in true}, true)
                flags.append('anchored')
            elif reference:
                scaled = {s: r * (feel(hz) / ss.FEEL_MG if feel else 1.0) for s, r in reference.items() if r}
                value, how = ratio(scaled, gains, in_band(hz, rates) & (in_band(erm_hz, rates) if erm_hz else set(rates)))
                if value is not None and how:                    # (not a clean comparison: it may only lower the floor)
                    flags += ['aliased'] + [f for f in how if f != 'folded']
            if value is None:
                value, flags = clear, flags + ['detect']
                if not in_band(hz, rates):
                    flags.append('aliased')
            if value is None:
                table.append([hz, shipped, ['unseen']])
                continue
            value = max(value, clear or 0.0)
            if 'anchored' in flags:
                if value > FLOOR_MAX:
                    value, flags = FLOOR_MAX, flags + ['weak']
            elif hz > TRUST_HZ:
                # (over the sensors' own band their level is relative: the floor is not anchored to the reference by
                # it, and it is not the actuator that is weak there. It may only lower the shipped floor.)
                value, flags = min(value, FLOOR_MAX, shipped), flags + ['unanchored']
            elif value > FLOOR_MAX:
                value, flags = FLOOR_MAX, flags + ['weak']
            if 'aliased' in flags:
                value = min(value, shipped)
            table.append([hz, round(value, 3), flags])
        out[band] = table
    return out


def crossing(rows, low=40.0, high=200.0):
    """Where a rising ratio passes 1, from [(Hz, ratio)] by straight lines in log-log: the first crossing from below;
    `low` where it is over 1 from the start, `high` where it never gets there. (Hz, 'measured' / 'low' / 'high');
    (None, 'none') with no rows."""
    rows = sorted((f, r) for f, r in rows if r and r > 0.0)
    if not rows:
        return None, 'none'
    if rows[0][1] >= 1.0:
        return low, 'low'
    for (f0, r0), (f1, r1) in zip(rows, rows[1:]):
        if r0 < 1.0 <= r1:
            hz = math.exp(math.log(f0) + (math.log(f1) - math.log(f0)) * (0.0 - math.log(r0)) / (math.log(r1) - math.log(r0)))
            return min(max(hz, low), high), 'measured'
    return high, 'high'


SEEN_AT = 0.5                    # the Switch counts as measurable at a frequency where every step from this amplitude up clears the SNR


def pair_result(erm_full, erm_hz, hd_low, rates, scales=None, feel=None, pad_true=None):
    """A pad with a Switch controller: `erm_full` {sensor: the strong motor at 1.0}, `erm_hz` its speed there,
    `hd_low` [(Hz, hd_point)] of the low band, `scales` the sensors' gravity scales, `feel` Hz -> threshold mg (None: flat), `pad_true` the strong motor's level at full in m/s2 at the seat from the phone (compared with the Switch's phone-true points where there is one).
    Returns {'crossover', 'crossover_how', 'why', 'ratios': [[Hz, Switch at full over the pad at full, whether from a
    folded view]], 'full_mg': [[Hz, the Switch at full amplitude, mg at the seat, phone-true]] (where anchored),
    'strengths': {'erm': 100, 'hd': 100, 'ratio'}, 'flags'}.
    Each controller plays its own band: the strengths are never set from one against the other (a controller is never
    turned down to the other's ceiling; the balance of the two is the response curve's, per unit of the commanded
    strength, and where the Switch cannot reach what the telemetry asks it plays at its limit, which is said in
    'flags'). The crossover is the lowest frequency of the Switch's ladder over the strong motor's speed (the pad's
    range ends there) where the Switch is measurable (every step from SEEN_AT of its amplitude up clears the SNR); the
    ladder's top where it never is. 'ratio' is the Switch over the pad, from the crossover up, for the report only."""
    from .seat_shaker_process import CROSSOVER_RANGE
    rows, flags, full_mg = [], [], []
    for hz, point in sorted(hd_low):
        true = {s: g for s, g in (point.get('true') or {}).items() if g}
        pad = {s: v * (scales or {}).get(s, 1.0) for s, v in (erm_full or {}).items() if v}
        if pad_true:
            pad = {s: pad_true for s in true}
        if true and pad and any(s in pad for s in true):
            value, how = ratio(true, pad)                          # (phone-true Switch against the pad's motor at 42 Hz, where the sensor is true)
            folded = False
            amp_mg = math.exp(sum(math.log(g) for g in true.values()) / len(true)) / G * 1000.0
            full_mg.append([hz, amp_mg])
        else:
            gains = {s: g for s, g in point['gain'].items() if g}
            value, how = ratio(gains, erm_full, in_band(hz, rates) & (in_band(erm_hz, rates) if erm_hz else set(rates)))
            folded = 'folded' in how
        if value is not None:
            rows.append([hz, value, folded])
            if 'one-sided' in how and 'one sensor only: it favours the controller it sits on' not in flags:
                flags.append('one sensor only: it favours the controller it sits on')
    top = None if erm_hz is None else float(erm_hz)
    seen = [hz for hz, point in sorted(hd_low) if (top is None or hz > top) and point.get('seen_from') is not None and point['seen_from'] <= SEEN_AT]
    if seen:
        hz, how = min(max(seen[0], CROSSOVER_RANGE[0]), CROSSOVER_RANGE[1]), 'measured'
        why = "the lowest frequency over the strong motor's speed ({} Hz) where the Switch is measurable (every step from {:.0f} % of its amplitude up clears SNR {:.0f})".format(
            _hz(top), 100.0 * SEEN_AT, SNR_MIN)
    elif hd_low:
        hz, how = CROSSOVER_RANGE[1], 'high'
        why = "the Switch is not measurable from {:.0f} % of its amplitude at any frequency over the strong motor's speed ({} Hz)".format(100.0 * SEEN_AT, _hz(top))
    else:
        hz, how, why = None, 'none', "no Switch ladder"
    if feel and full_mg:
        for f, mg in full_mg:
            if hz is not None and f >= hz and mg < feel(f):
                flags.append("the Switch reaches {:.0f} mg at full at {:.0f} Hz, under the {:.0f} mg threshold there: it plays at its limit there (the pad is not turned down)".format(mg, f, feel(f)))
                break
    above_it = [r for f, r, _fold in rows if hz is not None and f >= hz] or [r for _f, r, _fold in rows]
    strengths = {'erm': 100, 'hd': 100}
    if above_it:
        strengths['ratio'] = round(math.exp(sum(math.log(r) for r in above_it) / len(above_it)), 3)      # (the Switch over the pad: said, not set)
    # The outputs' usable bands, one entry per output ({output: [[low Hz, high Hz], ...]}; nothing here assumes two outputs or
    # exclusive bands). TODO: the routing (seat_shaker_process, the Linkwitz-Riley split at the crossover) still splits two ways;
    # sharing overlapping bands by each output's response and the powers-add law is a later round, and a full-band output
    # (a tactile transducer) then joins as one more entry that overlaps the others.
    top_hz = max((f for f, _p in hd_low), default=None)
    bands = {}
    if hz is not None:
        bands['erm'] = [[0.0, float(hz)]]
        bands['hd'] = [[float(hz), float(top_hz or hz)]]
    return {'crossover': None if hz is None else int(round(hz)), 'crossover_how': how, 'why': why, 'ratios': rows, 'bands': bands,
            'full_mg': [[f, round(mg, 1)] for f, mg in full_mg], 'strengths': strengths, 'flags': flags}


def _hz(value):
    return '-' if value is None else '{:.0f}'.format(value)


def coupling(own, far):
    """The share of an output's vibration that reaches the other controller's sensor (far / own; None where either is
    missing or nothing showed)."""
    return round(far / own, 4) if own and far else None


def tilt(a, b):
    """The angle (degrees) between two gravity vectors; None where either is missing or no vector."""
    try:
        na, nb = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in b))
        if len(a) != 3 or len(b) != 3 or not na > 0.0 or not nb > 0.0:
            return None
        return math.degrees(math.acos(min(max(sum(x * y for x, y in zip(a, b)) / (na * nb), -1.0), 1.0)))
    except (TypeError, ValueError):
        return None


def summary(item):
    """One run's figures for a controller's history: its date, each motor's start and full response, the Switch's
    gains."""
    out = {'date': item.get('date')}
    if (item.get('imu') or {}).get('gravity'):
        out['gravity'] = item['imu']['gravity']
    for name in MOTORS:
        motor = (item.get('motors') or {}).get(name) or {}
        if motor:
            out[name] = {'start': motor.get('start'), 'full': (motor.get('full') or {}).get('own'),
                         'spread': _spread(motor.get('repeat'))}
    if item.get('response'):
        out['response'] = item['response']
    if item.get('limits'):
        out['limits'] = [row[:2] for row in item['limits']]
    return out


def _spread(repeat):
    """The relative spread of a motor's repeated full-magnitude bursts (None with fewer than two)."""
    values = [v for v in repeat or () if v]
    return (max(values) - min(values)) / (sum(values) / len(values)) if len(values) >= 2 else None


def drift(before, now):
    """Early warnings from two runs' summaries of one controller (the one before, this one): a list of sentences, empty
    where nothing moved. A motor's start that moved by START_DRIFT or more; its full response changed by more than
    RESPONSE_DRIFT times the two runs' own repeat spread (and at least RESPONSE_DRIFT_MIN); the Switch's response at a
    frequency changed by more than RESPONSE_DRIFT_MIN x 2."""
    out = []
    moved = tilt((before or {}).get('gravity'), (now or {}).get('gravity'))
    if moved is not None and moved > MOUNT_DEG:
        # (it sits differently: what changed against that run is the mount's, not the motors')
        return ["the controller sits {:.0f} degrees differently than on {}: its mount moved. This run is its calibration "
                "now; the changes against the earlier one say nothing about wear".format(moved, before.get('date'))]
    for name in MOTORS:
        a, b = (before or {}).get(name) or {}, (now or {}).get(name) or {}
        if a.get('start') is not None and b.get('start') is not None and abs(b['start'] - a['start']) >= START_DRIFT - 1e-9:
            out.append("the {} motor now starts at {:.3f} (was {:.3f} on {}): {}".format(
                name, b['start'], a['start'], before.get('date'),
                "it needs more to turn, a sign of wear or of a tighter mount" if b['start'] > a['start'] else "it turns more easily"))
        if a.get('start') is not None and b.get('start') is None:
            out.append("the {} motor no longer shows on the sensor at any magnitude (it started at {:.3f} on {})".format(
                name, a['start'], before.get('date')))
        if a.get('full') and b.get('full'):
            change = b['full'] / a['full'] - 1.0
            limit = max(RESPONSE_DRIFT * max(a.get('spread') or 0.0, b.get('spread') or 0.0), RESPONSE_DRIFT_MIN)
            if abs(change) > limit:
                out.append("the {} motor's vibration at full is {:+.0%} against {} (the runs repeat within {:.0%})".format(
                    name, change, before.get('date'), limit / RESPONSE_DRIFT))
    old, new = dict(map(tuple, (before or {}).get('response') or ())), dict(map(tuple, (now or {}).get('response') or ()))
    for hz in sorted(set(old) & set(new)):
        if old[hz] and new[hz] and abs(new[hz] / old[hz] - 1.0) > 2.0 * RESPONSE_DRIFT_MIN:
            out.append("the actuators' vibration at {:.0f} Hz is {:+.0%} against {}".format(hz, new[hz] / old[hz] - 1.0, before.get('date')))
    # (a limit one step of the sweep lower is the sweep's own grain, not wear; no limit counts as one step over the top)
    from .seat_shaker_hd import LIMIT_MARGIN
    from .seat_shaker_calrun import HD_AMPS
    top = LIMIT_MARGIN * (HD_AMPS[-1] + LIMIT_STEP)
    old, new = dict(map(tuple, (before or {}).get('limits') or ())), dict(map(tuple, (now or {}).get('limits') or ()))
    for hz in sorted(set(old) & set(new)):
        if (new[hz] or top) < (old[hz] or top) - LIMIT_MARGIN * LIMIT_STEP - 1e-9:
            out.append("the actuators' response at {:.0f} Hz now stops being linear from a lower amplitude (limit {:.2f}, was {:.2f} on {})".format(
                hz, new[hz] or 1.0, old[hz] or 1.0, before.get('date')))
    return out


def store(results, pair=None, now=None):
    """Write a run: `results` {controller key: entry} (each gets its date, its history with this run added and its
    drift warnings against the run before), `pair` ((key of the pad, key of the Switch), pair_result) or None.
    Returns the stored data. The app's settings to set once are left under 'pending' (take_pending)."""
    data = dict(load(fresh=True))
    data['devices'] = dict(data.get('devices') or {})
    data['pairs'] = dict(data.get('pairs') or {})
    date = time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(now))
    pending = {'date': date, 'crossover': None, 'strengths': {}}
    if not data.get('levelled'):
        # the first run whose curves level the actuators: strengths an older calibration set would stack on them,
        # so the app puts the calibrated outputs' back to 100 %, this once
        pending['reset'] = sorted(results)
        data['levelled'] = True
    for key, item in results.items():
        item = dict(item, date=date)
        before = data['devices'].get(key) or {}
        history = list(before.get('history') or ())
        if bool((item.get('conditions') or {}).get('seated')) != bool((before.get('conditions') or {}).get('seated')):
            history = []                   # (a seated run's levels are not the empty chair's: no wear is read between the two, the history starts again)
        this = summary(item)
        item['wear'] = drift(history[-1], this) if history else []
        item['history'] = (history + [this])[-HISTORY:]
        data['devices'][key] = item
    if pair is not None:
        (erm_key, hd_key), result = pair
        data['pairs']['{}|{}'.format(erm_key, hd_key)] = dict(result, date=date)
        pending['crossover'] = result.get('crossover') if result.get('crossover_how') != 'none' else None
        # (the strengths are not set any more: every calibrated actuator delivers the same vibration for the same
        # amplitude through the shared response curve, and a strength on top would take one of them under the other.
        # The pair's 'strengths' stay in the file as what was measured.)
    data['pending'] = pending
    save(data)
    return data


# -- the phone's accelerometer over its Nyquist frequency and a motor's pitch (docs/dev/sensor-phone.md) --

NYQUIST_BAND = 12.0              # Hz: a tone this near half the phone's rate is refused (its alias lies on the tone's own line)
RATE_BAND = 20.0                 # Hz: and this near the rate (the alias lands near 0 Hz, in the gravity and the drift)
SWEEP_SEARCH, SWEEP_TRIES = 0.03, 121    # the sweep's fit scans the played frequency x 0.97 .. 1.03 (the Switch plays about 1.4 % low) in 0.05 % steps (61 left 6 % of scalloping at 340 Hz)
SPIN_RANGE = (15.0, 120.0)        # Hz: where a motor's spin frequency is looked for
SPIN_PEAK = 0.2                   # a spin line is a candidate from this share of the strongest line, and its harmonics from SPIN_HARMONIC of it
SPIN_HARMONIC = 0.1
PITCH_BAND = 0.1                 # the pitch has settled where it stays within this share of its final value
PITCH_FRAME_S, PITCH_WINDOW_S = 0.05, 0.25      # (27 Hz needs a quarter of a second to be a line)


def acc_table(points, amp_ref, rate):
    """The Switch's response table of one way of playing: [[Hz, mg at amplitude `amp_ref`, source]] rising. `points`: [{'hz', 'amp', 'acc' (mg
    RMS on the phone or None), 'why' ('nyquist' where the reading is refused near half the rate or the rate, 'noise' where it is under SNR_MIN x
    the phone's noise)}]; the response is taken as linear in amplitude (each is scaled from its own, which a measured limit may lower). Source 'acc' (under half the rate),
    'acc_alias' (over it: fitted at the true frequency with the real sample times, continuous across Nyquist), 'nyquist' (refused), 'unseen'."""
    table = []
    for p in sorted(points, key=lambda p: p['hz']):
        scale = amp_ref / p['amp'] if p['amp'] else 0.0
        if p.get('acc'):
            table.append([p['hz'], p['acc'] * scale, 'acc' if p['hz'] < rate / 2.0 else 'acc_alias'])
        else:
            table.append([p['hz'], None, 'nyquist' if p.get('why') == 'nyquist' else 'unseen'])
    return table


def acc_floors(table, amp_ref, limit_hz):
    """The floors over half the phone's rate ([[Hz, floor, flags]]) from the rows of source 'acc_alias' at `limit_hz` or over: the amplitude that
    delivers FEEL_MG (a line through 0), at most FLOOR_MAX: where `amp_ref`'s response is not enough the floor is FLOOR_MAX and the flags have 'unfeelable'."""
    from .seat_shaker_hd import FLOOR_MAX
    out = []
    for hz, mg, source in table:
        if source != 'acc_alias' or hz < limit_hz or not mg:
            continue
        need = amp_ref * ss.FEEL_MG / mg
        out.append([hz, round(min(need, FLOOR_MAX), 3), ['phone'] if need <= FLOOR_MAX else ['phone', 'unfeelable']])
    return out


# -- the seated pass (docs/seat-shaker.md, "Seated"): the same readings with a driver on the seat, stored beside the empty chair's --

SEATED_HP_HZ = 10.0              # Hz: a person's own movements (breathing, shifting, the pulse) are under this; what is read is over it
SEATED_NOISE_X = 3.0             # x the empty chair's phone noise: a rest noisier than this is "sit still", its readings are refused


SEATED_SNR_MIN = 3.0             # x the phone's noise a seated reading counts from (SNR_MIN is 10: seated, the phone reads a DualShock's motors at 6 to 60 mg against 1.5 mg of noise,
#                                  and the noise's power is taken off, so a reading at 3 x is good to a few percent)
SEATED_FEEL_MG = 10.0            # mg: the seated feel level, an ABSOLUTE level at the body (the order of the whole-body perception threshold, about 0.1 m/s2). With the driver on it the phone lies
#                                  between body and seat, so its reading is close to what is transferred into the body: equal phone mg is equal felt, across actuators and frequencies.
#                                  It does not depend on the phone's noise (that only decides whether a reading is valid: SEATED_SNR_MIN)
SEATED_NOISE_MAX_MG = 4.0        # mg: the phone's noise at rest (high-passed) above this is a driver who is not still or a phone that is loose: the run refuses to store
FEEL_UNIT = ss.FEEL_MG           # the shipped feel threshold in mg: what the shaker's curves are in (seat_shaker_process: units of FEEL_MG)


def seated_feel_mg(noise_hp=None):
    """The seated feel level in mg: SEATED_FEEL_MG, whatever the noise (`noise_hp` is accepted for the callers that had it). The empty chair's 100 mg is the bare seat
    surface's; seated, the pad's strong motor reads 6 to 57 mg and the driver clearly feels it, so the level is a body's, not a seat's."""
    return SEATED_FEEL_MG


def seated_weak(rows, floor=0.75):
    """(curve [[m, mg]] or None, start, why or None) of the pad's weak motor seated: it is used from `floor` (0.75) to 1.0 by the shaker's own rule whatever the seat
    shows, so its start is the floor and its curve the measured shape of its steps from there (their seated levels, which may all be under the feel level: the
    driver feels it), never confined to the steps over the feel level. None curve where fewer than two steps from the floor were read or they do not rise."""
    points = [(float(r['m']), float(r['seat'])) for r in sorted(rows, key=lambda r: r['m']) if r['m'] >= floor - 1e-9 and r.get('seat')]
    curve = ss.clean_curve(points) if len(points) >= 2 else None
    if not curve:
        return None, floor, "the weak motor's steps from {:.2f} were not read or do not rise: it plays from {:.2f} without a response curve".format(floor, floor)
    return [list(p) for p in curve], floor, None


def seated_units(feel_mg):
    """A context manager: for the analysis of a seated run the feel threshold is `feel_mg` (seat_shaker.FEEL_MG, which every floor, start and curve here is
    judged against) and a reading counts from SEATED_SNR_MIN; both are put back on exit."""
    import contextlib

    @contextlib.contextmanager
    def units():
        global READ_SNR
        before = (ss.FEEL_MG, READ_SNR)
        ss.FEEL_MG, READ_SNR = float(feel_mg), SEATED_SNR_MIN
        try:
            yield
        finally:
            ss.FEEL_MG, READ_SNR = before
    return units()


def scale_levels(motor, gain):
    """A motor entry (erm_motor's) with every level in mg at the seat times `gain`: a seated run is analysed against the seated feel level and stored in the
    shaker's units (the feel level there is FEEL_UNIT: gain = FEEL_UNIT / the seated feel level), so that its curve starts at FEEL_UNIT as the empty chair's does."""
    out = dict(motor)
    if out.get('curve'):
        out['curve'] = [[m, mg * gain] for m, mg in out['curve']]
    out['steps'] = [dict(r, **({'seat': r['seat'] * gain} if r.get('seat') else {})) for r in out.get('steps') or ()]
    if isinstance(out.get('full'), dict) and out['full'].get('seat'):
        out['full'] = dict(out['full'], seat=out['full']['seat'] * gain)
    return out


def highpass(stream, cutoff=SEATED_HP_HZ):
    """`stream` with what is under `cutoff` Hz taken off (a FFT ramp from half the cutoff to the cutoff; the samples taken as even in time,
    the phone's are within 0.01 ms). Read a window with margin around it and cut it again: the ends of a short piece ring."""
    import numpy as np
    rate = sample_rate(stream)
    if rate is None or len(stream) < 16:
        return stream

    def cleaned(x):
        x = np.asarray(x, float)
        spectrum = np.fft.rfft(x - x.mean(axis=0), axis=0)
        freq = np.fft.rfftfreq(len(x), 1.0 / rate)
        gain = np.clip((freq - cutoff / 2.0) / (cutoff / 2.0), 0.0, 1.0)
        return np.fft.irfft(spectrum * gain[:, None], n=len(x), axis=0)
    return Stream(stream.t, cleaned(stream.a), cleaned(stream.g))


def seated_curve(rows):
    """A motor's seated response curve from its steps [{'m', 'seat' (mg at the seat or None)}]: as erm_motor builds the empty chair's from the
    smallest step from which every larger one is felt (at least FEEL_MG), the start between two steps. (curve points [[m, mg]] or None, the start
    or None, why not or None): None where no step is felt or the steps over it are not measured."""
    rows = [dict(r) for r in sorted(rows, key=lambda r: r['m']) if r['m'] > 0.0]
    for i, row in enumerate(rows):                       # (a step that was not read, between two that were, is interpolated: one refused step does not end the curve)
        if not row.get('seat'):
            low = next((r for r in reversed(rows[:i]) if r.get('seat')), None)
            high = next((r for r in rows[i + 1:] if r.get('seat') and not r.get('filled')), None)
            if low and high:
                row['seat'] = low['seat'] + (high['seat'] - low['seat']) * (row['m'] - low['m']) / (high['m'] - low['m'])
                row['filled'] = True
    reached = None
    for row in reversed(rows):
        if not row.get('seat') or row['seat'] < ss.FEEL_MG:
            break
        reached = row['m']
    if reached is None:
        return None, None, "no step from a magnitude up to the top reaches {:.0f} mg at the seat".format(ss.FEEL_MG)
    at = next(r for r in rows if r['m'] == reached)
    below = [r for r in rows if r['m'] < reached and r.get('seat')]
    start = reached
    if below and at['seat'] > below[-1]['seat'] and below[-1]['seat'] < ss.FEEL_MG:
        start = round(below[-1]['m'] + (reached - below[-1]['m']) * (ss.FEEL_MG - below[-1]['seat']) / (at['seat'] - below[-1]['seat']), 3)
    points = ([(start, ss.FEEL_MG)] if start < reached else []) + [(r['m'], r['seat']) for r in rows if r['m'] >= reached and r.get('seat')]
    curve = ss.clean_curve(points)
    return ([list(p) for p in curve] if curve else None), start, (None if curve else "the steps do not rise")


def seated_floors(empty, ratios, grid):
    """The Switch's seated floors: the empty chair's low-band floors ([[Hz, floor]]) shifted by the SHAPE of the seated response, not its level: the seated /
    empty response `ratios` ([[Hz, ratio]] of the both-actuators sweep, phone against phone) over their median (a driver's seat moves about a tenth of the
    bare seat's at every frequency, which is no reason for the floors to be ten times higher: that was the empty chair's 100 mg rule applied to a seat that
    never shows 100 mg). The floor at a frequency is the empty chair's divided by its ratio over the median, interpolated on log frequency between the two
    neighbouring tones of `grid` that were both read; a frequency without that keeps the empty chair's floor (so refused and unseen frequencies, and the
    ladder's shape, stay). The shape may only LOWER a floor or keep it (a frequency the seat shows less than usual keeps the empty chair's floor: a few mg read there do not raise it), so
    'unfeelable' is only the empty chair's own. At most FLOOR_MAX.
    [[Hz, floor, flags, ratio over the median]]."""
    from .seat_shaker_hd import FLOOR_MAX
    have = dict((float(h), float(r)) for h, r in ratios or () if r)
    middle = sorted(have.values())[len(have) // 2] if have else None
    grid = sorted(float(g) for g in grid or ())
    out = []
    for hz, floor in sorted((float(h), float(f)) for h, f in empty or ()):
        ratio = None
        for g0, g1 in zip(grid, grid[1:]):
            if g0 <= hz <= g1 and g0 in have and g1 in have:
                x = math.log(hz / g0) / math.log(g1 / g0)
                ratio = math.exp(math.log(have[g0]) + x * (math.log(have[g1]) - math.log(have[g0]))) / middle
                break
        need = min(floor / ratio, floor) if ratio else floor                 # (the seated shape lowers a floor or keeps it: where the seat shows a frequency less than usual the floor stays the empty chair's, it is not raised on a few mg)
        out.append([hz, round(min(need, FLOOR_MAX), 3), [] if need <= FLOOR_MAX else ['unfeelable'], round(ratio, 3) if ratio else None])
    return out


def store_seated(seated, now=None):
    """Add a seated pass to the stored calibration: `seated` {controller key: its 'seated' entry}. The stored entry of each controller is kept
    as it is (its history, wear, date, every empty-chair key) with 'seated' set; returns the data. A controller without a stored calibration
    is a ValueError (the pass refuses before that)."""
    data = dict(load(fresh=True))
    data['devices'] = dict(data.get('devices') or {})
    date = time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(now))
    for key, item in seated.items():
        if not isinstance(data['devices'].get(key), dict):
            raise ValueError("no empty-chair calibration of {}".format(key))
        data['devices'][key] = dict(data['devices'][key], seated=dict(item, date=date))
    save(data)
    return data


def pitch_of(x, rate, low=SPIN_RANGE[0], high=SPIN_RANGE[1]):
    """(the spin frequency in Hz, the line's height over the spectrum's median) in a window of samples (n, or n x axes: the axes' spectra added in
    power), or (None, None): the lowest strong line of `low`..`high` with its 2x or 3x also there (a motor's vibration is rich in harmonics), else the
    strongest line; the line from a zero-padded spectrum, refined by a parabola and by the harmonics' (each is as sharp relatively)."""
    import numpy as np
    x = None if x is None else np.asarray(x, float)
    if x is None or len(x) < 24 or not rate:
        return None, None
    x = x.reshape(len(x), -1)
    x = x - x.mean(axis=0)
    w = np.hanning(len(x))
    size = 1 << int(math.ceil(math.log2(len(x) * 8)))
    amp = np.sqrt((np.abs(np.fft.rfft(x * w[:, None], size, axis=0)) ** 2).sum(axis=1)) * 2.0 / w.sum()
    freqs = np.fft.rfftfreq(size, 1.0 / rate)
    keep = (freqs >= low) & (freqs <= min(400.0, rate / 2.0))
    if not keep.any():
        return None, None
    top, floor = float(amp[keep].max()), float(np.median(amp[keep]))
    if top <= 0.0 or floor <= 0.0:
        return None, None
    peaks = [k for k in np.nonzero(keep)[0] if 0 < k < len(amp) - 1 and amp[k] >= amp[k - 1] and amp[k] > amp[k + 1]]

    def near(g):
        pick = (freqs >= 0.92 * g) & (freqs <= 1.08 * g) & (freqs <= rate / 2.0)
        return float(amp[pick].max()) if pick.any() else 0.0
    candidates = [k for k in peaks if low <= freqs[k] <= high and amp[k] >= SPIN_PEAK * top]
    pick = None
    for k in candidates:
        if max(near(2.0 * freqs[k]), near(3.0 * freqs[k])) >= SPIN_HARMONIC * top:
            pick = k
            break
    if pick is None and candidates:
        pick = max(candidates, key=lambda k: amp[k])
        if amp[pick] < 0.5 * top:
            return None, None
    if pick is None:
        return None, None

    def refined(k):
        a, b, c = (math.log(max(float(amp[k + d]), 1e-30)) for d in (-1, 0, 1))
        shift = 0.5 * (a - c) / (a - 2.0 * b + c) if a - 2.0 * b + c else 0.0
        return float((k + max(-1.0, min(1.0, shift))) * rate / size)
    base, height = refined(pick), float(amp[pick]) / floor
    parts = [(float(amp[pick]), base)]
    for n in (2, 3):
        around = np.nonzero((freqs >= 0.92 * n * base) & (freqs <= 1.08 * n * base) & (freqs <= rate / 2.0))[0]
        inner = [k for k in around if 0 < k < len(amp) - 1 and amp[k] >= amp[k - 1] and amp[k] > amp[k + 1]]
        if inner:
            k = max(inner, key=lambda k: amp[k])
            if amp[k] >= SPIN_HARMONIC * top:
                parts.append((float(amp[k]), refined(k) / n))
    return sum(w * f for w, f in parts) / sum(w for w, _f in parts), height


def spin_hz(stream):
    """(a motor's spin frequency, its height over the spectrum) in a Stream's window (the three axes together), or (None, None) where there is none
    clear (SNR_MIN x the spectrum's median)."""
    if stream is None or len(stream) < 24:
        return None, None
    hz, ratio = pitch_of(stream.a, sample_rate(stream))
    return (hz, ratio) if hz is not None and ratio >= SNR_MIN else (None, None)


def pitch_track(stream, t0, t1, frame=PITCH_FRAME_S, window=PITCH_WINDOW_S):
    """[(time, Hz)] rising: the spin frequency (spin_hz) in frames of `window` s every `frame` s of the Stream between t0 and t1."""
    out, t = [], t0
    while t + window <= t1 + 1e-9:
        hz, _r = spin_hz(stream.cut(t, t + window))
        if hz is not None:
            out.append((t + window / 2.0, hz))
        t += frame
    return out


def pitch_settle(track, t_step, t_end=None):
    """Seconds from `t_step` until the pitch of `track` ([(time, Hz)]) stays within PITCH_BAND of its final value (the median of
    the last three frames before `t_end`, the next step): 0 where it moved by less than that; None with too few frames, or where it
    had not settled by the end."""
    after = [(t, h) for t, h in track if t >= t_step and (t_end is None or t < t_end)]
    before = [h for t, h in track if t < t_step][-3:]
    if len(after) < 4 or not before:
        return None
    final = sorted(h for _t, h in after[-3:])[1]
    if abs(final - sorted(before)[len(before) // 2]) <= PITCH_BAND * final:
        return 0.0
    late = [i for i, (_t, h) in enumerate(after) if abs(h - final) > PITCH_BAND * final]
    if not late:
        return 0.0
    if late[-1] >= len(after) - 3:
        return None
    return float(after[late[-1] + 1][0] - t_step)


# -- a mouse as a vibration sensor (a developer's aid: scripts/dev-sensor-mouse.sh, docs/dev/sensor-mouse.md) --

MOUSE_RATE = 1000.0              # Hz a full-speed USB mouse with a 1 ms interval reports at: nothing folds under 500 Hz
MOUSE_CPI = 800                  # counts per inch assumed where the mouse does not say and none is given
INCH = 0.0254


def mouse_stream(times, xs, ys, cpi, t0, t1):
    """A mouse's reports as a Stream on an even MOUSE_RATE grid from t0 to t1: `a` its position in metres (x, y, 0:
    the counts summed, each 1 / cpi inch; held between reports, a mouse that does not move sends none), `g` the
    counts that came in each cell (x, y, 0). `times`, `xs`, `ys`: each report's time and counts. So rms() of it is
    a displacement and tone() the sine of a frequency in it, as for a motion sensor's acceleration."""
    import numpy as np
    n = max(int((t1 - t0) * MOUSE_RATE), 0)
    grid = t0 + np.arange(n) / MOUSE_RATE
    times = np.asarray(times, float)
    moved = np.stack([np.asarray(xs, float), np.asarray(ys, float)], axis=1).reshape(-1, 2)
    total = np.concatenate([np.zeros((1, 2)), np.cumsum(moved, axis=0)])
    position = total[np.searchsorted(times, grid, side='right')]
    counts = np.diff(np.concatenate([total[np.searchsorted(times, grid[:1] if n else [], side='left')], position]), axis=0) if n else np.zeros((0, 2))
    zero = np.zeros((n, 1))
    return Stream(grid, np.concatenate([position * INCH / cpi, zero], axis=1), np.concatenate([counts, zero], axis=1))


def accel_of(displacement, hz):
    """The acceleration (the unit of `displacement` per s2) of a sine of `hz` with that displacement: (2 pi f)^2 d."""
    return (2.0 * math.pi * hz) ** 2 * displacement


def mouse_figures(cut, hz=None):
    """What a mouse saw in a window (a mouse_stream's cut): {'counts': counts per second (both axes, either way),
    'um': the RMS of its displacement in micrometres about a straight line, 'tone_um': the RMS of the sine of `hz`
    fitted to the displacement, 'accel': that sine's acceleration in m/s2 RMS, (2 pi f)^2 x its displacement}; None
    for what cannot be said (too few samples, no `hz`)."""
    import numpy as np
    out = {'counts': None, 'um': None, 'tone_um': None, 'accel': None}
    if cut is None or len(cut) < 16:
        return out
    span = max(float(cut.t[-1] - cut.t[0]) + 1.0 / MOUSE_RATE, 1e-9)
    out['counts'] = float(np.abs(cut.g).sum()) / span
    level = rms(cut)
    out['um'] = None if level is None else level * 1e6
    if hz:
        fitted = tone(cut, hz)
        if fitted is not None:
            out['tone_um'], out['accel'] = fitted * 1e6, accel_of(fitted, hz)
    return out


def attenuation(hz, imu_tone, mouse_accel):
    """How much of a vibration of `hz` a motion sensor reads against the mouse, the reference above TRUST_HZ: the
    sensor's fitted sine over the mouse's acceleration (a = (2 pi f)^2 d from its fitted sine), both RMS in m/s2.
    1.0: it reads it as it is; 0.1: it reads a tenth. None where either has none. Both have to be measurable
    (SNR_MIN) by the caller: this does the division only."""
    if not hz or not imu_tone or not mouse_accel or mouse_accel <= 0.0:
        return None
    return imu_tone / mouse_accel


def attenuation_curve(points):
    """The per-sensor curve from [(hz, sensor, ratio)]: {sensor: [(hz, median ratio, n)]} by rising frequency (a
    frequency measured more than once gives its median), the table a per-IMU-model correction would ship as."""
    import statistics
    grouped = {}
    for hz, sensor, ratio in points:
        if ratio is not None:
            grouped.setdefault(sensor, {}).setdefault(round(hz, 1), []).append(ratio)
    return {s: [(hz, statistics.median(v), len(v)) for hz, v in sorted(by.items())] for s, by in grouped.items()}


def mouse_cross(mouse_tone_m, imu_tone, hz, cpi):
    """A mouse's scale from a vibration both it and a motion sensor saw as a sine of `hz` (under TRUST_HZ, where the
    sensor's level is absolute): the sensor's acceleration RMS `imu_tone` is a displacement of a / (2 pi f)^2, the
    mouse's fitted sine `mouse_tone_m` (metres at `cpi`) so many counts. Returns {'um_per_count', 'cpi'} that would
    make the two agree, or None where either saw nothing. It holds only as far as both sit on the same moving part."""
    if not mouse_tone_m or not imu_tone or not hz or not cpi:
        return None
    counts = mouse_tone_m * cpi / INCH
    metres = imu_tone / (2.0 * math.pi * hz) ** 2
    return {'um_per_count': metres / counts * 1e6, 'cpi': INCH / (metres / counts)}


# -- a drive played back through the shaker's own process (seat_shaker_calrun.replay) --

EVENT_LEVEL = 0.05               # a part of the synth at this level or more is there
EVENT_QUIET = 0.4                # s a part was under that before, for its coming to be an event
EVENT_BEFORE = (0.35, 0.05)      # s before an event: what the seat did without it
EVENT_AFTER = 0.5                # s after it its peak is looked for in
EVENT_RISE = 1.5                 # x the level before: the seat shows it
EVENT_PARTS = ('thump', 'spin', 'lock', 'abs', 'slide')


def replay_events(rows, marks=()):
    """The events of a played stretch, in order: [(t, name)]. From the trace's rows ({'t', 'parts'}): each coming of
    a part of EVENT_PARTS (at EVENT_LEVEL or more after EVENT_QUIET under it; 'thump' is the gear change's clunk),
    and `marks` ((t, name): what the telemetry itself said, the gear changes) as they are."""
    events, last_on = list(marks), {}
    for row in rows:
        for part in EVENT_PARTS:
            level = (row.get('parts') or {}).get(part) or 0.0
            if level >= EVENT_LEVEL:
                if row['t'] - last_on.get(part, -1e9) >= EVENT_QUIET:
                    events.append((row['t'], part))
                last_on[part] = row['t']
    return sorted(events)


def event_seen(stream, t, floor):
    """What a sensor saw of an event at `t`: {'before': the RMS of EVENT_BEFORE, 'peak': the largest running RMS
    (ENVELOPE_S) within EVENT_AFTER, 'delay': s from `t` to it, 'snr': the peak over the sensor's noise at rest
    `floor`, 'shows': the peak is measurable (SNR_MIN) and EVENT_RISE x the level before}; None: too few samples.
    All with the noise's power taken off."""
    import numpy as np
    times, envelope = _envelope(stream, t - EVENT_BEFORE[0], t + EVENT_AFTER, floor or 0.0)
    if times is None:
        return None
    after, before = (times >= t), (times < t - EVENT_BEFORE[1])
    if not after.any() or not before.any():
        return None
    k = int(np.argmax(np.where(after, envelope, -1.0)))
    level, peak = float(np.sqrt(np.mean(envelope[before] ** 2))), float(envelope[k])
    ratio = snr(peak, floor)
    return {'before': level, 'peak': peak, 'delay': float(times[k] - t), 'snr': ratio,
            'shows': bool(ratio is not None and ratio >= SNR_MIN and peak >= EVENT_RISE * level)}


def replay_seconds(rows, t0, t1):
    """What the shaker's process commanded in each whole second from t0 to t1, from its trace's rows: [{'t': s from
    t0, 'pads': {output: [mean strong, mean weak, the largest of either]}, 'hd': [mean low amplitude, mean high, the
    largest] or None, 'parts': {part: mean level}, 'hz': the engine's mean frequency, 'n': passes}]."""
    out = []
    for k in range(int(t1 - t0)):
        mine = [r for r in rows if t0 + k <= r['t'] < t0 + k + 1]
        n = max(len(mine), 1)
        pads = {}
        for row in mine:
            for pid, (strong, weak) in (row.get('pads') or {}).items():
                acc = pads.setdefault(pid, [0.0, 0.0, 0.0])
                acc[0] += strong / n
                acc[1] += weak / n
                acc[2] = max(acc[2], strong, weak)
        sides = [r['hd'] for r in mine if r.get('hd')]
        hd = [sum(s[1] for s in sides) / n, sum(s[3] for s in sides) / n, max(max(s[1], s[3]) for s in sides)] if sides else None
        names = sorted({p for r in mine for p in (r.get('parts') or {}) if p != 'hz'})
        out.append({'t': k, 'pads': pads, 'hd': hd, 'n': len(mine),
                    'parts': {p: sum((r.get('parts') or {}).get(p) or 0.0 for r in mine) / n for p in names},
                    'hz': sum((r.get('parts') or {}).get('hz') or 0.0 for r in mine) / n})
    return out
