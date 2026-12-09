"""A phone as one more vibration sensor for the seat-shaker tools (developer's aid: docs/dev/sensor-phone.md).

The phyphox app serves its sensors over the LAN: GET /control?cmd=clear|start|stop, and GET
/get?acc_time=full&accX=full&accY=full&accZ=full answers {"buffer": {name: {"buffer": [...]}}} (m/s2, gravity
included, about 414 Hz, very low noise). The tools start it before a run and fetch it after: the phone's clock is its
own (on real data its scale is 1.000 +/- 0.0005 against the run's), so its record is aligned to the run's clock afterwards by cross-correlating the
envelope of the high-passed phone against the controller's motion sensor, fitting an offset and a scale. Only urllib;
every request has a timeout; a phone that stops answering is said once and the run goes on without it. Where its experiment
(data/phyphox/countersteer-seat-shaker.phyphox) also records the microphone, /get?mic=full&mic_rate=full answers the last
MIC_SIZE samples (mic_snapshot): what the accelerometer's 414 Hz cannot see (over ~0.45 x its rate)."""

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
MIC_NAMES = ('mic', 'mic_rate')  # the experiment's buffers of the microphone (the rolling last MIC_SIZE samples, and its sample rate)
MIC_SIZE = 16384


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
        try:
            self._get('/control?cmd=clear')
            self._get('/control?cmd=start')
        except Exception as e:                          # (http.client's IncompleteRead and BadStatusLine are no OSError)
            self._warn("did not answer ({})".format(e))
            return False
        self.out("  phone recording: {}".format(self.base))
        return True

    def has_mic(self):
        """Whether the phone's experiment has the microphone's buffers (/config lists them); False (said once) where it does not
        answer."""
        try:
            config = json.loads(self._get('/config'))
            listed = config.get('buffers') if isinstance(config, dict) else None
            names = {b.get('name') if isinstance(b, dict) else b for b in listed or ()}
            if not names and isinstance(config, dict) and isinstance(config.get('buffer'), dict):
                names = set(config['buffer'])
            return all(n in names for n in MIC_NAMES)
        except Exception as e:
            self._warn("its configuration could not be read ({})".format(e))
            return False

    def mic_snapshot(self):
        """(host time on time.monotonic() at the request's end, the microphone's sample rate, its last samples as float32) or
        None (said once): the newest sample is a little older than the time (the request's own latency)."""
        import numpy as np
        try:
            body = json.loads(self._get('/get?' + '&'.join('{}=full'.format(n) for n in MIC_NAMES), timeout=max(self.timeout, 10.0)))
            now = time.monotonic()
            samples = np.asarray([float('nan') if v is None else float(v) for v in body['buffer']['mic']['buffer']], np.float32)
            rates = [float(v) for v in body['buffer']['mic_rate']['buffer'] if v is not None]
            rate = rates[-1] if rates else 0.0
            if len(samples) < 256 or not rate > 0.0 or not np.isfinite(samples).all():
                return None
        except Exception as e:
            if not getattr(self, 'mic_warned', False):
                self.mic_warned = True
                self.out("  phone: its microphone could not be read ({}): going on without it".format(e))
            return None
        return now, rate, samples

    def ping(self):
        """Whether it still answers (said once where not): called between the sections of a long run."""
        try:
            self._get('/config', timeout=1.0)
            return True
        except Exception as e:
            self._warn("stopped answering ({})".format(e))
            return False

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
        return {'t': whole[:, 0], 'a': whole[:, 1:]}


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


def _correlate(x, y):
    """(best lag in bins of y against x, the normalised correlation there): x[i + lag] ~ y[i]."""
    import numpy as np
    x, y = x - x.mean(), y - y.mean()
    size = 1 << int(math.ceil(math.log2(len(x) + len(y))))
    cross = np.fft.irfft(np.fft.rfft(x, size) * np.conj(np.fft.rfft(y, size)), size)
    lags = np.concatenate([cross[:len(x)], cross[size - len(y) + 1:]])
    where = np.concatenate([np.arange(len(x)), np.arange(-len(y) + 1, 0)])
    norm = math.sqrt(float((x ** 2).sum() * (y ** 2).sum())) or 1.0
    k = int(np.argmax(lags))
    return int(where[k]), float(lags[k]) / norm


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
    """(where a tone of `hz` shows at the phone's sampling `rate`, whether it is refused): from cal.NYQUIST_USE x the rate up
    the phone's reading is not used (its own filter, and over half the rate the fold)."""
    shown = cal.fold(hz, rate) if rate else hz
    return shown, bool(rate) and hz >= cal.NYQUIST_USE * rate


def attach(rig, reference, out=print):
    """The phone's record, fetched and aligned to the run's clock by `reference` ({sensor: cal.Stream}). Returns
    {'stream', 'noise' (at its quietest stretch), 'scale', 'rate', 'fit': {'offset', 'scale', 'score'}, 'raw'} or None
    (said): nothing here may stop a pass, whatever the phone or the record is. The phone is a report, never an input
    of a decision."""
    phone = getattr(rig, 'phone', None)
    if phone is None:
        return None
    try:
        data = phone.finish()
        if data is None:
            return None
        ref = reference.get('erm') or next((s for s in reference.values() if s is not None), None)
        fit = align(data, ref)
        if fit is None or fit['score'] < SCORE_MIN:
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
    out("  phone: {:.0f} Hz, its clock {:+.2f} % against the run's (correlation {:.2f}), noise {:.2f} mg at rest".format(
        n['rate'] or 0.0, 100.0 * (fit['scale'] - 1.0), fit['score'], 1000.0 * n['a'] / cal.G))
    return {'stream': stream, 'noise': n, 'scale': cal.scale_of(n), 'rate': n['rate'], 'fit': fit, 'raw': data}
