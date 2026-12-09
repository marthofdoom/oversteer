"""A phone as one more vibration sensor for the seat-shaker tools (developer's aid: docs/dev/sensor-phone.md).

The phyphox app serves its sensors over the LAN: GET /control?cmd=clear|start|stop, and GET
/get?acc_time=full&accX=full&accY=full&accZ=full answers {"buffer": {name: {"buffer": [...]}}} (m/s2, gravity
included, about 414 Hz, very low noise). The tools start it before a run and fetch it after: the phone's clock is its
own (on real data its scale is 1.000 +/- 0.0005 against the run's), so its record is aligned to the run's clock afterwards by cross-correlating the
envelope of the high-passed phone against the controller's motion sensor, fitting an offset and a scale. Only urllib;
every request has a timeout; a phone that stops answering is said once and the run goes on without it."""

import json
import math
import time
import urllib.request

from . import seat_shaker_cal as cal

ENV_DT = 0.01                    # s: the grid the envelopes are compared on
ENV_HIGHPASS_S = 0.2             # s: the mean taken off before the envelope (gravity and slow drift)
SCALE_RANGE = (0.97, 1.03)       # the phone's clock against the run's, searched
SCORE_MIN = 0.3                  # a correlation under this is not an alignment
TONE_SEARCH = 0.03               # the tone fit's frequency range on the phone (its clock, after the scale fit, is good to this)
QUIET_S = 2.0                    # s: the quietest stretch of the phone's record is its rest
NAMES = ('acc_time', 'accX', 'accY', 'accZ')


MAX_READ = 64 << 20                          # bytes of an answer read at most
ALLOWED = ('/control?cmd=clear', '/control?cmd=start', '/control?cmd=stop', '/config', '/get?')       # what is ever asked of the phone


def check_url(base):
    """`base` as 'http://HOST:PORT' (phyphox serves plain http) with HOST an address on this network: an IP literal that
    is private (10/8, 172.16/12, 192.168/16, fc00::/7), link-local or loopback, or 'localhost'; a name (it could point
    anywhere), a public address, another scheme or a path raise ValueError."""
    import ipaddress
    from urllib.parse import urlsplit
    if not isinstance(base, str):
        raise ValueError("the phone's address must be http://HOST:PORT")
    try:
        parts = urlsplit(base.strip())
        host, port = parts.hostname, parts.port
    except ValueError:
        raise ValueError("the phone's address must be http://HOST:PORT")
    if parts.scheme != 'http' or not host or parts.path.strip('/') or parts.query or parts.fragment or parts.username:
        raise ValueError("the phone's address must be http://HOST:PORT")
    if host != 'localhost':
        try:
            ip = ipaddress.ip_address(host.split('%')[0])
        except ValueError:
            raise ValueError("the phone's address must be an IP address on this network (like http://192.168.1.20:8080)")
        local6 = ip.version == 6 and (ip.is_loopback or ip.is_link_local or ip in ipaddress.ip_network('fc00::/7'))
        if not (local6 if ip.version == 6 else (ip.is_private or ip.is_loopback or ip.is_link_local)) or ip.is_global or ip.is_multicast or ip.is_unspecified:
            raise ValueError("the phone must be on this network: {} is not a private, link-local or loopback address".format(host))
    return base.strip()


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None                                  # (an answer that redirects is an error, not a place to go)


def _open(url, timeout=None):
    """urlopen without proxies (the phone is on this network: an environment's proxy is never asked) and without redirects."""
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect)
    return opener.open(url, timeout=timeout)


class Phone:
    """A phyphox phone at `base` ('http://HOST:PORT'). start(), then finish() -> {'t', 'a' (n x 3)} or None.
    `opener(url, timeout=)` is urllib's urlopen (the tests': a fake)."""

    def __init__(self, base, timeout=3.0, opener=None, out=print):
        base = check_url(base)
        self.base = base.rstrip('/')
        self.timeout, self.out = timeout, out
        self.opener = opener or _open
        self.warned = False
        self.last = None                                   # the newest record finish() fetched
        self.started = None                                # (before, after) of the last start() on time.monotonic (the run's clock): the phone's own t = 0 lies between

    def _get(self, path, timeout=None):
        if not path.startswith(ALLOWED):
            raise ValueError("not an endpoint this tool uses: {}".format(path))
        with self.opener(self.base + path, timeout=timeout or self.timeout) as reply:
            body = reply.read(MAX_READ + 1)
        if len(body) > MAX_READ:
            raise ValueError("the phone's answer is over {} MiB".format(MAX_READ >> 20))
        return body

    def _warn(self, text):
        if not self.warned:
            self.warned = True
            self.out("  phone: {}: going on without it".format(text))

    def start(self):
        """Clear and start the recording; False (said) where the phone does not answer."""
        before = time.monotonic()
        try:
            self._get('/control?cmd=clear')
            self._get('/control?cmd=start')
        except Exception as e:                          # (http.client's IncompleteRead and BadStatusLine are no OSError)
            self._warn("did not answer ({})".format(e))
            return False
        self.started = (before, time.monotonic())
        self.out("  phone recording: {}".format(self.base))
        return True

    def ping(self):
        """Whether it still answers (said once where not): called between the sections of a long run."""
        try:
            self._get('/config', timeout=1.0)
            return True
        except Exception as e:
            self._warn("stopped answering ({})".format(e))
            return False

    def measured_rate(self):
        """The accelerometer's sample rate as it records now (the median step of its newest times, Hz), or None (not said): asked before the sweep
        so that no tone is played at a frequency the phone cannot read (tone_line)."""
        import numpy as np
        try:
            body = json.loads(self._get('/get?acc_time=full', timeout=max(self.timeout, 15.0)))
            t = np.asarray([float(v) for v in body['buffer']['acc_time']['buffer'] if v is not None], float)
            step = float(np.median(np.diff(t[-2000:]))) if len(t) >= 100 else 0.0
            return 1.0 / step if step > 0.0 else None
        except Exception:
            return None

    def finish(self):
        """Stop and fetch the record: {'t': phone seconds, 'a': n x 3 m/s2}, or None (said)."""
        import numpy as np
        try:
            try:
                self._get('/control?cmd=stop')
            except Exception:
                pass                                   # (a stop that is lost still leaves a record to fetch)
            body = json.loads(self._get('/get?' + '&'.join('{}=full'.format(n) for n in NAMES), timeout=max(self.timeout, 15.0)))
            columns = [np.asarray([float('nan') if v is None else float(v) for v in body['buffer'][n]['buffer']], float) for n in NAMES]
        except Exception as e:
            self._warn("its record could not be fetched ({})".format(e))
            return None
        n = min(len(c) for c in columns)
        if n < 100:
            self._warn("its record is empty")
            return None
        whole = np.stack([c[:n] for c in columns], axis=1)
        whole = whole[np.isfinite(whole).all(axis=1)]          # (one mask for the four columns: a row is whole or gone)
        if len(whole) < 100:
            self._warn("its record is empty")
            return None
        self.last = {'t': whole[:, 0], 'a': whole[:, 1:]}            # (kept: a record that could not be aligned is still the user's seat time)
        return self.last


def _power(t, a):
    """The squared high-passed acceleration (three axes) per sample."""
    import numpy as np
    rate = max((len(t) - 1) / max(float(t[-1] - t[0]), 1e-9), 1.0)
    width = max(int(round(ENV_HIGHPASS_S * rate)), 3)
    kernel = np.ones(width) / width
    high = a - np.stack([np.convolve(a[:, i], kernel, mode='same') for i in range(3)], axis=1)
    return (high ** 2).sum(axis=1)


def _envelope(t, power, n, scale=1.0):
    """The RMS of `power` in bins of ENV_DT from time 0 (`t` taken times `scale`), n bins."""
    import numpy as np
    index = np.floor(t * scale / ENV_DT).astype(int)
    keep = (index >= 0) & (index < n)
    total = np.bincount(index[keep], weights=power[keep], minlength=n)[:n]
    count = np.bincount(index[keep], minlength=n)[:n]
    return np.sqrt(total / np.maximum(count, 1))


def _cross(x, y):
    """(lags in bins, the normalised correlation at each): x[i + lag] ~ y[i]."""
    import numpy as np
    x, y = x - x.mean(), y - y.mean()
    size = 1 << int(math.ceil(math.log2(len(x) + len(y))))
    cross = np.fft.irfft(np.fft.rfft(x, size) * np.conj(np.fft.rfft(y, size)), size)
    lags = np.concatenate([cross[:len(x)], cross[size - len(y) + 1:]])
    where = np.concatenate([np.arange(len(x)), np.arange(-len(y) + 1, 0)])
    norm = math.sqrt(float((x ** 2).sum() * (y ** 2).sum())) or 1.0
    return where, lags / norm


def _correlate(x, y, within=None):
    """(best lag in bins of y against x, the normalised correlation there): x[i + lag] ~ y[i]; `within` (low, high): only lags in that range of bins."""
    import numpy as np
    where, lags = _cross(x, y)
    if within is not None:
        lags = np.where((where >= within[0]) & (where <= within[1]), lags, -np.inf)
    k = int(np.argmax(lags))
    return int(where[k]), float(lags[k])


def align(data, reference):
    """Where the phone's record lies on the run's clock: {'offset', 'scale', 'score'} so that run time = offset +
    scale x phone time, found by correlating the envelope of the phone's high-passed record with `reference`'s (a
    cal.Stream of a controller's motion sensor over the whole run), the scale searched over SCALE_RANGE (the phone's
    clock runs about a percent slow); None where the two cannot be compared."""
    import numpy as np
    if reference is None or len(reference) < 100 or data is None:
        return None
    r0 = float(reference.t[0])
    n = int((float(reference.t[-1]) - r0) / ENV_DT) + 1
    ref = _envelope(reference.t - r0, _power(reference.t, reference.a), n)
    power = _power(data['t'], data['a'])
    best = None

    def trial(scale):
        nonlocal best
        span = int(float(data['t'][-1]) * scale / ENV_DT) + 1
        env = _envelope(data['t'], power, span, scale)
        lag, score = _correlate(ref, env)
        if best is None or score > best[0]:
            best = (score, scale, lag)
    for scale in np.linspace(SCALE_RANGE[0], SCALE_RANGE[1], 61):
        trial(float(scale))
    centre = best[1]
    for scale in np.linspace(centre - 0.001, centre + 0.001, 21):
        trial(float(scale))
    score, scale, lag = best
    return {'offset': r0 + lag * ENV_DT, 'scale': scale, 'score': score}


SCHEDULE_SCALE = (0.999, 1.001)  # the phone's clock against the run's when the schedule aligns it (measured 1.000 +/- 0.0005: a wider search fits noise)
START_BEFORE_S, START_AFTER_S = 0.3, 0.7   # s: the phone's own t = 0 lies within [asked - 0.3, answered + 0.7] of the run's clock; the whole window is under half the shortest period of any schedule (the check's 2.0 s)
WIDE_S = 1.0                     # s beyond either edge of the start window the runner-up is looked for in (a repeating pattern's next period lies about 2 s off)
RUNNER_GAP = 0.05                # the best alignment must beat the best one half a second or more away by this much (correlation), else the schedule does not say where the record lies
CONTRAST_MIN = 1.5               # and the phone's high-passed level in the drives must be this many times its level between them
SCHEDULE_EDGE_S = 6.0            # s of the model either side of the first and last step


SCHEDULE_TAUS = {'erm': (0.13, 0.2), 'lra': (0.005, 0.005)}   # s (rise, fall) of the vibration's envelope after a drive starts / stops, per actuator kind: ERM's spin-up and its fall as the phone sees it (0.2 s: validated against the engine-check records' LRA-anchored offset; the motor's own coast-down is longer)


def expected_envelope(windows, r0, n, default_kind=None, taus=None, delay=0.0):
    """The envelope the drives should make, on the grid of n steps of ENV_DT from r0: each window (t0, t1[, kind]) is 1 while driven and the vibration follows it by a
    first-order rise and fall of its kind's (SCHEDULE_TAUS, or `taus`: {kind: (rise, fall)}); windows without a kind take `default_kind`, and where that is None too the
    window is plain on/off (no lag). `delay` (s) is the ERM pad's latency, where it is known (its own sensor's): the ERM windows are shifted by it. Each kind is filtered on its own, then they are summed (at most 1). The motor's coast-down otherwise skews the fit early."""
    import numpy as np
    taus = SCHEDULE_TAUS if taus is None else taus      # ({} makes every window plain; a dict of some kinds: those kinds only)
    drive = {}
    for w in windows:
        kind = w[2] if len(w) > 2 else default_kind
        d = drive.setdefault(kind, np.zeros(n))
        late = delay if kind == 'erm' else 0.0
        d[max(int((w[0] + late - r0) / ENV_DT), 0):max(int((w[1] + late - r0) / ENV_DT), 0)] = 1.0
    total = np.zeros(n)
    for kind, d in drive.items():
        if kind not in taus:
            total += d
            continue
        up, down = taus[kind]
        y, out = 0.0, np.empty(n)
        for i in range(n):
            y += (d[i] - y) * (1.0 - math.exp(-ENV_DT / (up if d[i] > y else down)))
            out[i] = y
        total += out
    return np.minimum(total, 1.0)


def align_schedule(data, windows, started, scale_range=SCHEDULE_SCALE, why=None, default_kind=None, taus=None, delay=0.0):
    """Where the phone's record lies on the run's clock, found from what the run played: `windows` [(t0, t1)] are the stretches of the run clock
    that something was driven, and the offset (and a scale within `scale_range`) is the one at which the envelope of the phone's high-passed record
    follows that on/off pattern best, the offset within [asked - START_BEFORE_S, answered + START_AFTER_S] of `started` (the run's clock when the phone was
    told to start: (before, after) or one time). {'offset', 'scale', 'score', 'gap'} as align's, or None where the schedule does not say: the best fit does not
    beat the best one over half a second away by RUNNER_GAP (a repeating pattern, or a block of it that nothing answered: the neighbouring period fits as
    well), or the drives are not clearly over the rests (CONTRAST_MIN). `why` (a list) gets the reason. The seated body damps the controllers' own sensors,
    so the reference of align is weak there; the schedule is exact (the drive times are the run's own clock), and the phone's clock is good to 0.05 %."""
    import numpy as np
    windows = sorted((float(w[0]), float(w[1])) + tuple(w[2:3]) for w in windows or () if w[1] > w[0])
    if not windows or data is None or len(data['t']) < 200 or started is None:
        return None
    first, last = (started, started) if isinstance(started, (int, float)) else started
    r0 = windows[0][0] - SCHEDULE_EDGE_S
    n = int((windows[-1][1] + SCHEDULE_EDGE_S - r0) / ENV_DT) + 1
    plain = np.zeros(n)
    for w in windows:
        plain[max(int((w[0] - r0) / ENV_DT), 0):max(int((w[1] - r0) / ENV_DT), 0)] = 1.0
    model = expected_envelope(windows, r0, n, default_kind, taus, delay)         # (what the drives should look like on the phone: the plain windows are for the contrast below)
    power = _power(data['t'], data['a'])
    low, high = int((first - START_BEFORE_S - r0) / ENV_DT), int((last + START_AFTER_S - r0) / ENV_DT)
    best = None

    def trial(scale):
        nonlocal best
        span = int(float(data['t'][-1]) * scale / ENV_DT) + 1
        env = np.sqrt(_envelope(data['t'], power, span, scale))
        lag, score = _correlate(model, env, (low, high))
        if best is None or score > best[0]:
            best = (score, scale, lag, env)
    for scale in np.linspace(scale_range[0], scale_range[1], 9):
        trial(float(scale))
    centre = best[1]
    for scale in np.linspace(centre - 0.0003, centre + 0.0003, 7):
        trial(float(scale))
    score, scale, lag, env = best

    def refuse(text):
        if why is not None:
            why.append(text)
        return None
    where, scores = _cross(model, env)
    wide = (where >= low - int(WIDE_S / ENV_DT)) & (where <= high + int(WIDE_S / ENV_DT)) & (np.abs(where - lag) >= int(0.5 / ENV_DT))
    other = float(scores[wide].max()) if wide.any() else -1.0
    if score - other < RUNNER_GAP:
        return refuse("the schedule does not say where the record lies: the best fit {:.2f} is only {:.2f} over one half a second or more away".format(score, score - other))
    i = np.arange(len(env))
    inside = (i + lag >= 0) & (i + lag < n)
    on = plain[(i + lag)[inside]] > 0.5
    level = env[inside]
    if on.sum() < 10 or (~on).sum() < 10 or float(level[on].mean()) < CONTRAST_MIN * float(level[~on].mean()):
        return refuse("the phone's level in the drives is not clearly over its level between them: the steps were not seen")
    return {'offset': r0 + lag * ENV_DT, 'scale': scale, 'score': score, 'gap': score - other}


def to_stream(data, fit):
    """The phone's record as a cal.Stream on the run's clock (no gyro)."""
    import numpy as np
    return cal.Stream(fit['offset'] + fit['scale'] * data['t'], data['a'], np.zeros((len(data['t']), 3)))


def quiet_window(stream, seconds=QUIET_S):
    """The quietest `seconds` of a record (the sensor at rest, whatever the clock): a cal.Stream, or None."""
    import numpy as np
    if stream is None or len(stream) < 200:
        return None
    t0, t1 = float(stream.t[0]), float(stream.t[-1])
    best = None
    for start in np.arange(t0, t1 - seconds, 0.5):
        cut = stream.cut(start, start + seconds)
        level = cal.rms(cut) if len(cut) >= 96 else None
        if level is not None and (best is None or level < best[0]):
            best = (level, cut)
    return None if best is None else best[1]


def tone_line(hz, rate):
    """(the frequency to fit a tone of `hz` at, whether the phone's reading of it is refused): the fit uses the true frequency and the real
    sample times, so a tone over half the rate reads as well as one under it (the level is continuous across Nyquist); refused within
    cal.NYQUIST_BAND of half the rate and cal.RATE_BAND of the rate (the alias lands on the tone's own line or on 0 Hz)."""
    return hz, bool(rate) and (abs(hz - rate / 2.0) < cal.NYQUIST_BAND or abs(hz - rate) < cal.RATE_BAND)


def prepare(data, reference, drives, started, out=print, strict=False, default_kind=None, taus=None, delay=0.0):
    """A fetched record `data` aligned to the run's clock and read for its noise: {'stream', 'noise' (at its quietest stretch), 'scale', 'rate', 'fit':
    {'offset', 'scale', 'score'}, 'raw': data, 'drives', 'how'} or None (said). The offset and scale come from what the run played (`drives` [(start, end)],
    `started` the run's clock when the phone was told to start: align_schedule) where there is a schedule; from the correlation with `reference` (a
    cal.Stream of a controller's motion sensor) where there is none or it does not fit; `strict` (seated): never from the controller's sensor, the body damps it:
    a schedule that does not say where the record lies is refused, said with its reason."""
    try:
        fit, how = None, 'the controllers\' sensor'
        if drives and started is not None:
            # (what the run played is exact on the run's clock and needs no controller sensor: the seated body damps those, and a free scale fitted to
            # their envelope found +0.46 % on a clock that is good to 0.05 %, and an offset half a second out)
            reasons = []
            fit = align_schedule(data, drives, started, why=reasons, default_kind=default_kind, taus=taus, delay=delay)
            how = 'the schedule'
            if fit is None and strict:
                out("  phone: its record could not be aligned with the run: {}: refused (a controller's sensor is not asked seated)".format(reasons[0] if reasons else "no schedule fit"))
                return None
        elif strict:
            out("  phone: no schedule to align its record by: refused")
            return None
        if fit is None:
            fit, how = align(data, reference), 'the controllers\' sensor'
        if fit is None or (how != 'the schedule' and fit['score'] < SCORE_MIN):
            out("  phone: its record could not be aligned with the run (correlation {}): going on without it".format(
                'none' if fit is None else '{:.2f}'.format(fit['score'])))
            return None
        stream = to_stream(data, fit)
        n = cal.noise_of(quiet_window(stream))
        if not n:
            out("  phone: no quiet stretch in its record: going on without it")
            return None
    except Exception as e:
        out("  phone: its record could not be used ({}): going on without it".format(e))
        return None
    out("  phone: {:.0f} Hz, its clock {:+.2f} % against the run's (correlation {:.2f}, aligned by {}), noise {:.2f} mg at rest".format(
        n['rate'] or 0.0, 100.0 * (fit['scale'] - 1.0), fit['score'], how, 1000.0 * n['a'] / cal.G))
    return {'stream': stream, 'noise': n, 'scale': cal.scale_of(n), 'rate': n['rate'], 'fit': fit, 'raw': data, 'drives': drives, 'how': how}


def attach(rig, reference, out=print, taus=None, delay=0.0):
    """The phone's record, fetched and aligned to the run's clock (prepare) by the run's drive log (rig.drive_log since the phone was started) where
    the rig keeps one, else by `reference` ({sensor: cal.Stream}). Returns prepare's dict or None (said): nothing here may stop a pass, whatever the
    phone or the record is. The phone is a report, never an input of a decision."""
    phone = getattr(rig, 'phone', None)
    if phone is None:
        return None
    try:
        data = phone.finish()
        if data is None:
            return None
        ref = reference.get('erm') or next((s for s in reference.values() if s is not None), None)
        started = getattr(phone, 'started', None)
        drives = [w for w in (getattr(rig, 'drive_log', None) or ()) if started is not None and w[0] >= started[0]]
    except Exception as e:
        out("  phone: its record could not be used ({}): going on without it".format(e))
        return None
    return prepare(data, ref, drives, started, out, strict=bool(getattr(rig, 'weak_min', 0.0)), taus=taus, delay=delay)
