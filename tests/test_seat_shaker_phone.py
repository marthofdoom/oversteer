"""The developer's phone as one more sensor (seat_shaker_phone, docs/dev/sensor-phone.md): the phyphox requests with
a fake opener, the alignment of its clock to the run's (offset and scale), a phone that stops answering, and the
interaction pass with a phone attached. No network, no device."""
import io
import json
import math

import numpy as np
import pytest

from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_phone as ph
from tests.test_seat_shaker_cal import FakeRig

OFFSET, SCALE, RATE = 3.7, 1.013, 414.0          # the run's time at the phone's t = 0, and the phone's clock running 1.3 % slow


def phone_record(stream, offset=OFFSET, scale=SCALE):
    """What the phone would have recorded of `stream`'s vibration: its own clock, 414 Hz, the three axes."""
    t_run0, t_run1 = float(stream.t[0]), float(stream.t[-1])
    t_p = np.arange(0.0, (t_run1 - offset) / scale, 1.0 / RATE)
    run_t = offset + scale * t_p
    keep = (run_t >= t_run0) & (run_t <= t_run1)
    t_p, run_t = t_p[keep], run_t[keep]
    a = np.stack([np.interp(run_t, stream.t, stream.a[:, i]) for i in range(3)], axis=1)
    return t_p, a


class Reply(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return False


class FakePhone:
    """urlopen's stand-in: records the requests; /get answers phyphox's JSON from `record` (t_p, a)."""

    def __init__(self, record=None, fail_after=None):
        self.record, self.requests, self.fail_after = record, [], fail_after

    def __call__(self, url, timeout=None):
        assert timeout and timeout > 0.0                       # (every request has a timeout)
        self.requests.append(url)
        if self.fail_after is not None and len(self.requests) > self.fail_after:
            raise OSError("unreachable")
        if '/get?' in url:
            t_p, a = self.record()
            names = dict(acc_time=t_p, accX=a[:, 0], accY=a[:, 1], accZ=a[:, 2])
            return Reply(json.dumps({'buffer': {n: {'buffer': list(map(float, v)), 'updating': False} for n, v in names.items()}}).encode())
        return Reply(b'{"result": true}')


def test_the_phone_is_started_and_its_record_fetched_with_timeouts():
    said = []
    fake = FakePhone(lambda: (np.arange(0.0, 2.0, 1.0 / RATE), np.zeros((len(np.arange(0.0, 2.0, 1.0 / RATE)), 3)) + [0.0, 0.0, 9.8]))
    phone = ph.Phone('http://192.168.1.5:8080/', opener=fake, out=said.append)
    assert phone.start() and phone.ping()
    data = phone.finish()
    assert [u.split(':8080')[1] for u in fake.requests][:2] == ['/control?cmd=clear', '/control?cmd=start']
    assert any('/control?cmd=stop' in u for u in fake.requests) and any('/get?acc_time=full&accX=full&accY=full&accZ=full' in u for u in fake.requests)
    assert data['a'].shape == (len(data['t']), 3) and data['a'][0, 2] == pytest.approx(9.8)


def test_a_phone_that_stops_answering_is_said_once_and_the_run_goes_on():
    said = []
    phone = ph.Phone('http://10.0.0.9:1', opener=FakePhone(lambda: None, fail_after=2), out=said.append)
    assert phone.start() and not phone.ping() and not phone.ping() and phone.finish() is None
    assert len([l for l in said if 'phone' in l]) == 2 and sum('stopped answering' in l for l in said) == 1      # (said once, apart from the start's line)
    dead = []
    assert not ph.Phone('http://10.0.0.9:1', opener=FakePhone(lambda: None, fail_after=0), out=dead.append).start() and len(dead) == 1


def bursts(seconds, rate, schedule, seed=1):
    """A sensor stream with a 40 Hz vibration on in the bursts of `schedule` [(start, end)] (s)."""
    rng = np.random.RandomState(seed)
    t = 50.0 + np.arange(int(seconds * rate)) / rate
    a = rng.normal(0.0, 0.003, (len(t), 3))
    a[:, 2] += 9.81
    for start, end in schedule:
        on = (t >= 50.0 + start) & (t < 50.0 + end)
        a[on, 0] += 1.5 * np.sin(2.0 * math.pi * 40.0 * t[on])
    return cal.Stream(t, a, np.zeros((len(t), 3)))


def test_the_phones_clock_is_fitted_by_offset_and_scale():
    schedule = [(5 + 11 * i + 0.7 * (i % 3), 6.5 + 11 * i + 0.7 * (i % 3)) for i in range(20)]
    reference = bursts(240.0, 250.0, schedule)
    t_p, a = phone_record(reference)
    fit = ph.align({'t': t_p, 'a': a}, reference)
    assert fit['scale'] == pytest.approx(SCALE, abs=0.001) and fit['offset'] == pytest.approx(OFFSET, abs=0.1) and fit['score'] > 0.8
    stream = ph.to_stream({'t': t_p, 'a': a}, fit)
    # the aligned burst edges sit where the run's do (within a few envelope bins, over the whole 240 s)
    env = lambda s, t0, t1: cal.rms(s.cut(t0, t1))
    for start, end in schedule[::4]:
        assert env(stream, 50.0 + start + 0.3, 50.0 + end - 0.3) > 10.0 * env(stream, 50.0 + start - 1.2, 50.0 + start - 0.4)
    assert ph.align(None, reference) is None and ph.align({'t': t_p, 'a': a}, None) is None


def test_a_tone_over_half_the_phones_rate_shows_at_its_fold_and_is_a_lower_bound():
    assert ph.tone_line(160.0, 414.0) == (160.0, False)
    shown, lower = ph.tone_line(250.0, 414.0)
    assert shown == pytest.approx(164.0) and lower
    assert ph.tone_line(40.0, None) == (40.0, False)


def test_the_quietest_stretch_is_the_phones_rest():
    t = np.arange(0.0, 20.0, 1.0 / RATE)
    a = np.zeros((len(t), 3)) + [0.0, 0.0, 9.81]
    a[:, 0] += 0.5 * np.sin(2.0 * math.pi * 30.0 * t) * ((t < 8.0) | (t > 12.0))
    quiet = ph.quiet_window(cal.Stream(t, a, np.zeros((len(t), 3))))
    assert 8.0 <= quiet.t[0] and quiet.t[-1] <= 12.0 and cal.rms(quiet) < 1e-6


def test_the_interaction_pass_reads_the_phone_as_a_sensor_and_saves_its_raw_record(tmp_path):
    rig = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))

    def record():
        return phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(record), out=lambda line: None)
    lines = []
    found = run.interact(rig, lines.append, record=str(tmp_path / 'raw.npz'), seed=7)
    text = '\n'.join(lines)
    assert "  phone: 409 Hz, its clock +1.30 % against the run's" in text
    assert any(l.startswith("  strong full:") and 'phone SNR' in l for l in lines)           # the readings list carries the phone
    assert any(l.startswith("Phone (developer's sensor, absolute; the pass decides nothing from it): ") and 'away' in l for l in lines)
    assert any(l.startswith("Phone (developer's sensor, absolute) on the LRA sweep") for l in lines)
    raw = np.load(str(tmp_path / 'raw.npz'))
    meta = json.loads(str(raw['meta']))
    assert 'phone_raw_t' in raw and 'phone_t' in raw and meta['phone']['scale'] == pytest.approx(SCALE, abs=0.003)
    assert found['sum']['motors'][0] == 'power'                                    # (the pass's laws are read as before)
    # without an answer: the pass goes on without it
    quiet = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
    quiet.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(None, fail_after=0), out=lambda line: None)
    again = run.interact(quiet, lambda line: None, repeats=1, seed=7)
    assert again['sum']['motors'][0] == 'power'


def test_the_check_says_each_steps_reading_on_the_phone_and_a_tone_over_half_its_rate_as_a_fold():
    rig = FakeRig(top_hz=(40.0, 170.0))
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)),
                         out=lambda line: None)
    lines = []
    items = run.check(rig, lines.append)
    assert all(ok for _name, ok, _text in items)                       # (the phone is no item of the check)
    steps = [l for l in lines if l.startswith('  phone  ')]
    assert len(steps) >= 7 and any('SNR' in l for l in steps)
    assert any("(the fold of" in l and "a lower bound" in l for l in steps) or not any(hz > 207.0 for hz in run.CHECK_HD)


def test_the_phone_decides_nothing_the_pass_stores_is_the_same_with_or_without_it():
    def alone(phone):
        rig = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
        if phone:
            rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)),
                                 out=lambda line: None)
        return run.interact(rig, lambda line: None, repeats=2, seed=11)
    without, with_phone = alone(False), alone(True)
    for key in ('sum', 'fill', 'delay', 'kick'):
        assert json.dumps(without[key], sort_keys=True, default=str) == json.dumps(with_phone[key], sort_keys=True, default=str)


class Truncated(FakePhone):
    """A reply that breaks off in the middle (http.client.IncompleteRead is no OSError)."""

    def __call__(self, url, timeout=None):
        if '/get?' in url:
            import http.client
            raise http.client.IncompleteRead(b'{"buffer": ', 100)
        return FakePhone.__call__(self, url, timeout)


def test_a_phone_raising_incompleteread_or_a_bad_record_only_warns_and_the_pass_is_still_recorded(tmp_path, monkeypatch):
    said = []
    phone = ph.Phone('http://192.168.1.20:8080', opener=Truncated(lambda: None), out=said.append)
    assert phone.start() and phone.finish() is None and any('could not be fetched' in l for l in said)
    rig = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=Truncated(lambda: None), out=lambda line: None)
    found = run.interact(rig, lambda line: None, record=str(tmp_path / 'a.npz'), repeats=1, seed=5)
    assert found['sum'] and (tmp_path / 'a.npz').exists() and 'phone_t' not in np.load(str(tmp_path / 'a.npz'))
    # a record that cannot be aligned (the alignment itself raises): the same
    other = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
    other.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(other.stream('erm'))), out=lambda line: None)
    monkeypatch.setattr(ph, 'align', lambda *_a: 1 / 0)
    lines = []
    again = run.interact(other, lines.append, record=str(tmp_path / 'b.npz'), repeats=1, seed=5)
    assert again['sum'] and (tmp_path / 'b.npz').exists() and any('could not be used' in l for l in lines)


def test_one_mask_keeps_the_phones_rows_whole_and_only_http_addresses_are_opened():
    t = np.arange(0.0, 2.0, 1.0 / RATE)
    body = {'buffer': {n: {'buffer': list(map(float, v))} for n, v in dict(acc_time=t, accX=t * 0, accY=t * 0, accZ=t * 0 + 9.8).items()}}
    body['buffer']['accX']['buffer'][10] = None                 # (one column has a hole: that row goes from all four)
    phone = ph.Phone('http://10.0.0.9:1', opener=lambda url, timeout=None: Reply(json.dumps(body).encode()), out=lambda line: None)
    data = phone.finish()
    assert len(data['t']) == len(t) - 1 and data['t'][10] == pytest.approx(t[11]) and data['a'][10, 2] == 9.8
    for bad in ('file:///etc/passwd', 'ftp://x', 'https://x:1', '192.168.1.5:8080', ''):
        with pytest.raises(ValueError):
            ph.Phone(bad)
    with pytest.raises(SystemExit):
        run.main(['--phone', 'file:///etc/passwd', '--list'])


def test_the_address_must_be_on_this_network_and_only_the_known_endpoints_are_asked():
    for good in ('http://192.168.1.20:8080', 'http://10.1.2.3:8080/', 'http://172.16.0.5:80', 'http://169.254.1.1:8080', 'http://127.0.0.1:8080',
                 'http://localhost:8080', 'http://[fe80::1]:8080', 'http://[::1]:8080'):
        assert ph.check_url(good)
    for bad in ('http://8.8.8.8:8080', 'http://phone.example.com:8080', 'http://example.com', 'http://0.0.0.0:80', 'http://192.168.1.2:8080/x',
                'http://user@192.168.1.2:8080', 'http://[2001:db8::1]:8080', 'https://192.168.1.2', 'http://224.0.0.1:80', None, 5):
        with pytest.raises(ValueError):
            ph.check_url(bad)
    seen = []
    phone = ph.Phone('http://192.168.1.20:8080', opener=lambda url, timeout=None: seen.append(url) or (_ for _ in ()).throw(OSError('x')),
                     out=lambda line: None)
    phone.start()
    with pytest.raises(ValueError):
        phone._get('/export?format=0')
    assert seen and all(u.split(':8080')[1].startswith(ph.ALLOWED) for u in seen)


def test_the_stored_phone_address_is_read_and_calibration_refuses_without_a_phone(tmp_path):
    from oversteer.model import Model
    store = tmp_path / 'seat_shaker.ini'
    Model.load_shaker_store(str(store))
    model = Model()
    model.set_seat_shaker_phone('http://192.168.1.20:8080')
    assert model.get_seat_shaker_phone() == 'http://192.168.1.20:8080'
    with pytest.raises(ValueError):
        model.set_seat_shaker_phone('http://8.8.8.8')
    Model.load_shaker_store(str(store))
    assert Model().get_seat_shaker_phone() == 'http://192.168.1.20:8080'
    assert run.shaker_settings(str(tmp_path))['phone'] == 'http://192.168.1.20:8080'
    model.set_seat_shaker_phone('')
    assert model.get_seat_shaker_phone() == ''
    Model.shaker_store, Model.shaker_global = None, {}


def test_the_calibration_run_reads_every_level_on_the_phone_and_measures_the_pulses(tmp_path):
    rig = FakeRig()
    rig.models = {'erm': '054c:05c4', 'hd': '057e:2009'}

    def record():
        t_p, a = phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)
        return t_p, a
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(record), out=lambda line: None)
    lines = []
    results, pair, _notes = run.run(rig, out=lines.append)
    text = '\n'.join(lines)
    assert 'Levels at the seat are the phone' in text and 'No phone reading' not in text
    assert any(l.startswith("  strong ") and 'phone ' in l and ' mg SNR ' in l for l in lines)            # a phone level per ERM step, beside the IMUs'
    assert any(l.startswith("  step low band") and 'phone ' in l for l in lines)                          # and per Switch step
    assert any(l.startswith("Switch single pulses for the phone: 99/160 Hz, 1/2/3 frames of 20 ms") for l in lines)
    assert results['erm']['motors']['strong']['sensors'] == ['phone'] and 'knee' in results['erm']
    ticks = results['hd']['ticks']
    assert ticks is None or {t['frames'] for t in ticks} <= {1, 2, 3}
    assert set(results['hd']['knee']) == {'low', 'high'}
    assert pair is None or pair['strengths']['erm'] == pair['strengths']['hd'] == 100
    # without a phone: said, and the rest goes on
    plain = FakeRig()
    again = []
    run.run(plain, out=again.append)
    assert any('No phone reading' in l for l in again)


def test_the_client_reads_at_most_the_cap_and_never_follows_a_redirect_or_a_proxy(monkeypatch):
    monkeypatch.setattr(ph, 'MAX_READ', 100)
    big = ph.Phone('http://192.168.1.20:8080', opener=lambda url, timeout=None: Reply(b'x' * 500), out=lambda line: None)
    with pytest.raises(ValueError):
        big._get('/config')
    assert ph.Phone('http://192.168.1.20:8080', opener=lambda url, timeout=None: Reply(b'x' * 50), out=lambda line: None)._get('/config') == b'x' * 50
    import urllib.request
    handlers = []
    real = urllib.request.build_opener
    monkeypatch.setattr(urllib.request, 'build_opener', lambda *h: handlers.extend(h) or real(*h))
    ph._open
    try:
        ph._open('http://127.0.0.1:9/', timeout=0.2)
    except Exception:
        pass
    assert any(isinstance(h, urllib.request.ProxyHandler) and not h.proxies for h in handlers)
    assert any(h is ph._NoRedirect for h in handlers) and ph._NoRedirect().redirect_request(None, None, 302, '', {}, 'http://x') is None


def test_the_calibration_stores_nothing_when_the_phone_gave_no_record():
    rig = FakeRig()
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(None, fail_after=0), out=lambda line: None)
    with pytest.raises(RuntimeError, match='nothing is stored'):
        run.run(rig, out=lambda line: None)


def mic_opener(config=None, mic=None, rate=(48000.0,), fail=False):
    def opener(url, timeout=None):
        assert timeout and timeout > 0.0
        if fail:
            raise OSError("unreachable")
        if '/config' in url:
            return Reply(json.dumps(config).encode())
        assert url.endswith('/get?mic=full&mic_rate=full')
        return Reply(json.dumps({'buffer': {'mic': {'size': 16384, 'buffer': mic}, 'mic_rate': {'size': 1, 'buffer': list(rate)}}, 'status': {}}).encode())
    return opener


def test_the_phone_says_whether_its_experiment_has_the_microphone():
    both = {'buffers': [{'name': n, 'size': 0} for n in ('acc_time', 'accX', 'mic', 'mic_rate')]}
    assert ph.Phone('http://10.0.0.9:1', opener=mic_opener(both), out=lambda line: None).has_mic()
    assert not ph.Phone('http://10.0.0.9:1', opener=mic_opener({'buffers': [{'name': 'accX'}, {'name': 'mic'}]}), out=lambda line: None).has_mic()
    said = []
    assert not ph.Phone('http://10.0.0.9:1', opener=mic_opener(fail=True), out=said.append).has_mic() and len(said) == 1
    assert not ph.Phone('http://10.0.0.9:1', opener=mic_opener({'result': True}), out=lambda line: None).has_mic()


def test_a_microphone_snapshot_is_the_host_time_the_rate_and_float32_samples_and_never_raises():
    import time
    samples = [0.01 * math.sin(i) for i in range(2000)]
    phone = ph.Phone('http://10.0.0.9:1', opener=mic_opener(mic=samples), out=lambda line: None)
    before = time.monotonic()
    t, rate, x = phone.mic_snapshot()
    assert before <= t <= time.monotonic() and rate == 48000.0 and x.dtype == np.float32 and len(x) == 2000 and x[10] == pytest.approx(samples[10], abs=1e-6)
    said = []
    for bad in (mic_opener(fail=True), mic_opener(mic=samples[:100]), mic_opener(mic=samples, rate=()), mic_opener(mic=[None] * 500), mic_opener(mic='x')):
        p = ph.Phone('http://10.0.0.9:1', opener=bad, out=said.append)
        assert p.mic_snapshot() is None and p.mic_snapshot() is None
    assert len([l for l in said if 'microphone' in l]) == 2          # (said once per phone, and only for the answers that were errors)
