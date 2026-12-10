"""The peak torque (Nm at the rim) of the wheels Countersteer FFB may play on, keyed by USB id (wheel_ids), for the
physical target in ffb_engine.RackForce: the driver's torque at the rim of a real car, played 1:1 in Nm up to a knee at
REAL_KNEE (82 %) of the wheel's usable limit and eased into that limit above it, the same for every car (real_share);
the older mapping (rim_share: 1:1 to the KNEE share of the peak, a per-car log compression above it) stays as 'knee'.

Only a wheel on the new-lg4ff driver takes ext_force, so only those are `usable`; the rest are listed for later.
A wheel not here (or not usable) gets None, and the target then assumes the 3.08 Nm class (DEFAULT_PEAK_NM: the
G29 and its kin, the wheels Countersteer FFB is built and tested on). The figures are the makers' peak torque, rounded; the Logitech belt and gear
wheels peak lower than their sheets for long (the thermal limit is the driver's own)."""
import math

from . import wheel_ids as wid

DEFAULT_PEAK_NM = 3.08                   # an unknown wheel is taken to peak like a G29
G29_CLASS_MAX_NM = 4.0                   # a wheel peaking at most this is the G29 class (frozen column scale; the makers' 2.5 Nm G27 too)
STEER_BUDGET = 0.75                      # share of full scale the steering torque may reach; the other 25 % stay free
                                         # for texture and impacts (ffb_texture fits in FULL - |steering force|)
P99_TARGET = 0.70                        # share of full scale the car's p99 driver torque was scaled to land at (impedance_scale)
KNEE = 0.50                              # share of the wheel's peak played 1:1 in Nm ("1:1 up to"; valid KNEE_RANGE)
KNEE_RANGE = (0.30, 0.60)
TOP = 0.92                               # share the compression lands the car's top torque at (knee mapping): 1 - the
                                         # texture's 0.08 cap, so texture never clips; JND steps above the knee 7.9 against 5.3
                                         # at 0.75, no derating on marth's captures (~/.cache/ffb-compress); STEER_BUDGET is
                                         # the classic mapping's clamp only
REAL_KNEE = 0.82                         # share of the wheel's usable limit played exactly 1:1 (real_share)
LIMIT_FLOOR = 0.70                       # the usable limit (share of the peak) a stored calibration may lower TOP to, no further
C_U0 = 0.25                              # the compression's early-bend width in the log domain, as a share of ln(TOP / knee)


def __getattr__(name):
    """HYD_TOP_NM: the top of an assisted car's driver torque (Nm), the active assist class's asymptote
    (ffb_carprops.hyd_top(): 5.0 rally, 2.0 street)."""
    if name == 'HYD_TOP_NM':
        from . import ffb_carprops
        return ffb_carprops.hyd_top()
    raise AttributeError(name)

# usb id: (peak torque Nm, usable). The G29, G920 and G923 share the motors: 3.08 Nm. Measured on marth's G29 (2026-11-05) with
# water hanging from the outside of the 0.1395 m rim: 2 litres lifted at 0.92 of full force, so the limit lies between 2 litres
# and what the last 8 % adds; 2.25 litres x 9.80665 x 0.1395 m = 3.08 Nm, motor minus friction. A single figure is an
# approximation of a nonlinear top end (wheel_calibration measures the shape, not the Nm).
PEAK_NM = {
    wid.LG_G29: (3.08, True),
    wid.LG_G920: (3.08, True),
    wid.LG_G923P: (3.08, True),
    wid.LG_G923X: (3.08, True),
    wid.LG_G27: (2.5, True),
    wid.LG_G25: (2.5, True),
    wid.LG_DFGT: (2.0, True),
    wid.LG_DFP: (2.0, True),
    wid.FT_CSL_DD: (5.0, False),         # 8 Nm with the boost kit
    wid.CM_C5: (5.0, False),
}

# usb id: how the motor drives the wheel: 'gear' (Logitech's gear and helical-gear wheels: backlash to keep loaded, ffb_gear),
# 'belt' or 'direct' (no backlash). An unknown wheel is taken for a gear drive (drive_type).
DRIVE = {
    wid.LG_G29: 'gear',
    wid.LG_G920: 'gear',
    wid.LG_G923P: 'gear',
    wid.LG_G923X: 'gear',
    wid.LG_G27: 'gear',
    wid.LG_G25: 'gear',
    wid.LG_DFGT: 'gear',
    wid.LG_DFP: 'gear',
    wid.FT_CSL_DD: 'direct',
    wid.CM_C5: 'direct',
}
DRIVE_TYPES = ('gear', 'belt', 'direct')


def drive_type(usb_id):
    """'gear', 'belt' or 'direct' from the table; 'gear' for a wheel not in it."""
    return DRIVE.get(str(usb_id).lower(), 'gear') if usb_id else 'gear'


# usb id: the wheel's rim diameter in mm. The hand feels force = torque / rim radius, so a car's torque at its own steering
# wheel is scaled by rho = rim / car wheel diameter (RackForce.rho) before rim_share: "1:1" is in hand force. None: unknown
# (the G29's is taken). Logitech's published figures: G29/G920/G923 11 in (279 mm), G25/G27/DFGT about 270 mm.
RIM_MM = {
    wid.LG_G29: 279.0,
    wid.LG_G920: 279.0,
    wid.LG_G923P: 279.0,
    wid.LG_G923X: 279.0,
    wid.LG_G27: 270.0,
    wid.LG_G25: 270.0,
    wid.LG_DFGT: 270.0,
    wid.LG_DFP: None,
    wid.FT_CSL_DD: None,
    wid.CM_C5: None,
}
DEFAULT_RIM_MM = 279.0                   # an unknown wheel is taken to have a G29's rim
CAR_WHEEL_MM = 350.0                     # a rally car's steering wheel (profile key countersteer_car_wheel_mm)
ROAD_WHEEL_MM = 370.0                    # a road car's steering wheel (the street and unassisted classes)
CAR_WHEEL_RANGE = (280, 420)
PEAK_RANGE = (1.0, 30.0)                 # Nm: the peak torque setting (the range covers direct-drive wheels)
RIM_RANGE = (200, 400)                   # mm: the rim diameter setting

# Direct drives by name, for later: their USB ids are not in wheel_ids and are NOT FOUND in the repo (not guessed)
DIRECT_DRIVE_NM = {'moza r5': 5.5, 'moza r9': 9.0, 'moza r12': 12.0, 'moza r16': 16.0, 'moza r21': 21.0,
                   'fanatec csl dd 8': 8.0, 'simucube 2 sport': 17.0}


def car_wheel_for_class(power_class):
    """The car's steering wheel diameter (mm) for a power steering class (ffb_carprops.POWER_CLASSES): a rally car's CAR_WHEEL_MM, a road
    car's ROAD_WHEEL_MM."""
    return CAR_WHEEL_MM if power_class == 'rally' else ROAD_WHEEL_MM


def peak_nm(usb_id):
    """The wheel's peak rim torque in Nm if it is known and usable, else None."""
    entry = PEAK_NM.get(str(usb_id).lower()) if usb_id else None
    return entry[0] if entry is not None and entry[1] else None


def rim_mm(usb_id):
    """The wheel's rim diameter in mm, None if unknown."""
    return RIM_MM.get(str(usb_id).lower()) if usb_id else None


def impedance_scale(p99_nm, peak_nm=None):
    """The uniform impedance scale s of a car on a wheel: the factor that brings the car's p99 driver torque (Nm at
    the rim) to P99_TARGET of the wheel's full scale, at most 1 (a strong wheel plays the car 1:1). The torque no
    longer uses it (rim_share plays 1:1 up to the knee); it is kept as a diagnostic."""
    if not p99_nm or not p99_nm > 0.0:
        return 1.0
    return min(1.0, P99_TARGET * (peak_nm or DEFAULT_PEAK_NM) / p99_nm)


_GAMMA = {}


def _v(u, gamma, u0):
    return gamma * u + (1.0 - gamma) * u0 * (1.0 - math.exp(-u / u0))


def _gamma(knee, x_top, peak):
    """The compression's share gamma (1: none) that brings a driver torque x_top (Nm) to TOP: v(u_top) = ln(TOP / knee),
    by bisection; 1 when x_top is within TOP * peak (plain 1:1 clamped at TOP). Cached per (knee, x_top, peak)."""
    if x_top is None or not x_top > TOP * peak:
        return 1.0
    key = (knee, x_top, peak)
    gamma = _GAMMA.get(key)
    if gamma is None:
        u0 = C_U0 * math.log(TOP / knee)
        u_top = math.log(x_top / (knee * peak))
        goal = math.log(TOP / knee)
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if _v(u_top, mid, u0) < goal:
                lo = mid
            else:
                hi = mid
        gamma = 0.5 * (lo + hi)
        if len(_GAMMA) > 64:
            _GAMMA.clear()
        _GAMMA[key] = gamma
    return gamma


def rim_share(torque_nm, peak_nm=None, strength=1.0, x_top=None, knee=KNEE):
    """The driver's rim torque (Nm, signed) as a share of the wheel's full scale (signed). With a = strength * |T| /
    peak: a straight line (1:1 in Nm) up to the knee share, above it k e^v with v = gamma u + (1 - gamma) u0 (1 -
    e^(-u/u0)), u = ln(a / k): the log-domain compression that lands a driver torque of `x_top` Nm (the car's top:
    HYD_TOP_NM assisted, else its p99) at TOP, the slope continuous at the knee. Never past TOP, so the reserve for
    texture and impacts stays free. An unknown wheel (None) is taken as DEFAULT_PEAK_NM."""
    peak = peak_nm or DEFAULT_PEAK_NM
    a = strength * abs(torque_nm) / peak
    if a <= knee:
        share = a
    else:
        u0 = C_U0 * math.log(TOP / knee)
        u = math.log(a / knee)
        share = min(knee * math.exp(_v(u, _gamma(knee, x_top, peak), u0)), TOP)
    return math.copysign(share, torque_nm)


def rim_share_slope(torque_nm, peak_nm=None, strength=1.0, x_top=None, knee=KNEE):
    """d share / d a at this torque (a = strength * |T| / peak, as in rim_share): 1 up to the knee, v'(u) share / a
    above it, 0 once clamped at TOP."""
    peak = peak_nm or DEFAULT_PEAK_NM
    a = strength * abs(torque_nm) / peak
    if a <= knee:
        return 1.0
    u0 = C_U0 * math.log(TOP / knee)
    u = math.log(a / knee)
    gamma = _gamma(knee, x_top, peak)
    share = knee * math.exp(_v(u, gamma, u0))
    if share >= TOP:
        return 0.0
    return (gamma + (1.0 - gamma) * math.exp(-u / u0)) * share / a


def usable_limit(limit=None):
    """The wheel's usable limit as a share of its peak: `limit` (from the stored calibration, or the user's override)
    clamped to LIMIT_FLOOR..TOP, TOP (the hanging-weight measure on the G29, 0.92) without one."""
    if limit is None or isinstance(limit, bool) or not isinstance(limit, (int, float)) or not math.isfinite(limit):
        return TOP
    return min(max(float(limit), LIMIT_FLOOR), TOP)


def real_knee_nm(peak_nm=None, limit=None):
    """The torque (Nm at the hands' rim) up to which real_share plays 1:1: REAL_KNEE of the usable limit."""
    return REAL_KNEE * usable_limit(limit) * (peak_nm or DEFAULT_PEAK_NM)


def real_share(torque_nm, peak_nm=None, strength=1.0, limit=None):
    """The torque at the hands (Nm, signed) as a share of the wheel's full scale (signed), "1:1 mode": exactly
    strength x T / peak up to the knee k = REAL_KNEE x usable limit, above it k + span tanh((a - k) / span) with
    span = limit - k, so the slope is continuous (1) at the knee and the share approaches the limit and never reaches
    it. Independent of the car: no p99, no hydraulic top end, no hard clip anywhere."""
    peak = peak_nm or DEFAULT_PEAK_NM
    top = usable_limit(limit)
    k = REAL_KNEE * top
    span = top - k
    a = strength * abs(torque_nm) / peak
    share = a if a <= k else k + span * math.tanh((a - k) / span)
    return math.copysign(share, torque_nm)


def real_share_slope(torque_nm, peak_nm=None, strength=1.0, limit=None):
    """d share / d a of real_share at this torque: 1 up to the knee, 1 / cosh^2 above it."""
    peak = peak_nm or DEFAULT_PEAK_NM
    top = usable_limit(limit)
    k = REAL_KNEE * top
    span = top - k
    a = strength * abs(torque_nm) / peak
    return 1.0 if a <= k else 1.0 / math.cosh((a - k) / span) ** 2


SLOPE_FALL = 0.70                        # the usable limit is where the torque curve's local slope falls under this share of its mid-range median


def _saturation(result):
    """(knots, curve, at) of a stored result's torque curve: `at` the command where the local slope, read at the midpoints of the knot
    segments, falls under SLOPE_FALL of its median over the 0.3..0.8 command range (linear between midpoints), None when it never does
    (the curve does not saturate). None without a usable curve."""
    try:
        knots = [float(k) for k in result['knots']]
        curve = [float(v) for v in result['curve']]
    except (KeyError, TypeError, ValueError):
        return None
    if len(knots) != len(curve) or len(knots) < 5 or not all(math.isfinite(v) for v in knots + curve) or knots != sorted(knots):
        return None
    mids, slopes = [], []
    for i in range(len(knots) - 1):
        dk = knots[i + 1] - knots[i]
        if dk > 0.0:
            mids.append(0.5 * (knots[i] + knots[i + 1]))
            slopes.append((curve[i + 1] - curve[i]) / dk)
    mid = sorted(v for m, v in zip(mids, slopes) if 0.3 <= m <= 0.8)
    if not mid or mid[len(mid) // 2] <= 0.0:
        return None
    limit = SLOPE_FALL * mid[len(mid) // 2]
    for i in range(len(mids)):
        if mids[i] > 0.8 and slopes[i] < limit:
            if i == 0 or slopes[i - 1] <= slopes[i]:
                return knots, curve, mids[i]
            frac = (slopes[i - 1] - limit) / (slopes[i - 1] - slopes[i])
            return knots, curve, mids[i - 1] + frac * (mids[i] - mids[i - 1])
    return knots, curve, None


def limit_from_result(result, linearised=None):
    """The wheel's usable limit (share of its peak) from a stored calibration result's torque curve (`knots`: the command, `curve`: the
    relative torque, 1 at full command): where the local slope falls under SLOPE_FALL of its median (_saturation), then as the relative
    torque the curve has there (the share the engine's force must reach once the wheel's correction LUT has linearised command to torque:
    x = torque / full-scale torque), clamped by usable_limit. None without a usable curve."""
    found = _saturation(result)
    if found is None:
        return None
    knots, curve, at = found
    if at is None:
        return TOP
    full = curve[-1]
    if linearised is None:
        linearised = result.get('correction', True) if isinstance(result, dict) else True      # (the GUI says when the LUT is off)
    return usable_limit(_interp(at, knots, curve) / full if linearised and full > 0.0 else at)


SOFT_CLIP_RANGE = (50, 100)              # the auto soft clip's clamp, % of full scale


def soft_clip_from_result(result, linearised=True):
    """The driver's soft clip knee (% of full scale) from a stored result's torque curve. The driver runs soft clip, then the derate, then the
    correction LUT (hid-lg4ff.c lg4ff_shape_force), so the soft clip acts on the linearised request: with the correction on (`linearised`) the
    knee is the relative torque the curve has where it saturates (the slope falls under SLOPE_FALL of its mid-range median), interp(at) / curve[-1],
    as limit_from_result reads it; with the correction off the command itself, `at`. 0 (off): the curve does not saturate or is unusable."""
    found = _saturation(result)
    if found is None or found[2] is None:
        return 0
    knots, curve, at = found
    full = curve[-1]
    share = _interp(at, knots, curve) / full if linearised and full > 0.0 else at
    return int(min(max(round(share * 100.0), SOFT_CLIP_RANGE[0]), SOFT_CLIP_RANGE[1]))


def _interp(x, xs, ys):
    """Linear interpolation of ys at x over increasing xs (the ends held)."""
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            span = xs[i] - xs[i - 1]
            return ys[i - 1] + (ys[i] - ys[i - 1]) * ((x - xs[i - 1]) / span if span > 0.0 else 0.0)
    return ys[-1]


def pathway_of(result):
    """The measurement pathway of a stored calibration result ('gear', 'belt', 'direct'), None where there is none."""
    value = result.get('pathway') if isinstance(result, dict) else None
    return value if value in DRIVE_TYPES else None
