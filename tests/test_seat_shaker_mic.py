"""The phone's microphone in the seat-shaker calibration (docs/dev/sensor-phone.md): the levels at the played frequency against a baseline, the
accelerometer's nyquist refusal, the mic-to-mg transfer, the floors over the accelerometer's range, a motor's spin frequency and the time its pitch
takes to settle, on a simulated seat and microphone. No network, no device."""
import math

import numpy as np
import pytest

from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_phone as ph

RATE_MIC, SIZE, RATE_ACC = 48000.0, 16384, 414.0
# the Switch's low band as the PC's microphone heard it at 0.9 (2026-12-08), relative to 180 Hz, with a sharp resonance near 176 Hz
SOUND = [(40, 0.003), (60, 0.01), (80, 0.02), (100, 0.03), (120, 0.04), (140, 0.11), (160, 0.19), (176, 1.0), (180, 1.0), (200, 0.35), (220, 0.22),
         (240, 0.19), (260, 0.18), (280, 0.17), (300, 0.10), (320, 0.08)]
MG_PER_UNIT = 600.0                                          # the seat's mg (3-axis RMS) per unit of the sound at amplitude 0.9
MIC_PER_UNIT = 0.05                                          # the microphone's amplitude (full scale 1) per unit of the sound at 0.9


def sound(hz):
    return float(np.exp(np.interp(math.log(hz), [math.log(f) for f, _g in SOUND], [math.log(g) for _f, g in SOUND])))


def fold_in(rate, seconds, tones, noise, seed=1):
    """`seconds` of a sensor at `rate`: noise and the sine tones [(hz, peak)] (what a fake world adds)."""
    rng = np.random.RandomState(seed)
    t = np.arange(int(seconds * rate)) / rate
    x = rng.normal(0.0, noise, len(t))
    for hz, peak in tones:
        x += peak * np.sin(2.0 * math.pi * hz * t)
    return t, x


class World:
    """The room: what the microphone and the phone's accelerometer hear of what the rig plays (tones of the Switch, the pad's motors)."""

    def __init__(self, seed=5, tau=0.3):
        self.rng = np.random.RandomState(seed)
        self.tones = []                                      # (t0, t1, hz, amplitude, microphone gain, seat gain) of what is played
        self.motors = []                                     # (t0, t1, motor, drive)
        self.grid = [0.0]                                    # the motors' phase on a 1 ms grid: [phase], f, drive state
        self.f, self.phase = [0.0], [0.0]
        self.tau = tau

    def target(self, motor, drive):
        if not drive:
            return 0.0
        return (27.0 + 15.0 * (drive - 0.4) / 0.6) if motor == 0 else (33.0 + 23.0 * (drive - 0.5) / 0.5)

    def extend(self, until, now_of):
        """The motors' frequency and phase on the 1 ms grid up to `until` (the drive at each time from self.motors)."""
        while len(self.f) * 0.001 < until:
            t = len(self.f) * 0.001
            drive = next(((m, d) for t0, t1, m, d in self.motors if t0 <= t < t1), (0, 0.0))
            f = self.f[-1] + (self.target(*drive) - self.f[-1]) * (0.001 / self.tau)
            self.f.append(f)
            self.phase.append(self.phase[-1] + 2.0 * math.pi * f * 0.001)

    def mic(self, t_end, weights=(1.0, 0.5, 0.3)):
        n = SIZE
        t = t_end - (n - 1 - np.arange(n)) / RATE_MIC
        x = self.rng.normal(0.0, 2e-5, n)
        for t0, t1, hz, amp, gm, _gs in self.tones:
            on = (t >= t0) & (t < t1)
            if on.any():
                x[on] += MIC_PER_UNIT * sound(hz) * (amp / 0.9) * gm * np.sin(2.0 * math.pi * hz * t[on])
        self.extend(t_end + 0.01, None)
        grid = np.arange(len(self.f)) * 0.001
        phase = np.interp(t, grid, self.phase)
        f = np.interp(t, grid, self.f)
        wave = sum(w * np.sin((k + 1) * phase) for k, w in enumerate(weights))
        x += 0.02 * np.minimum(f / 10.0, 1.0) * wave
        return x.astype(np.float32)


class MicRig:
    """hold() and hold_listening() in simulated time (a hold is instant; a snapshot is taken every 0.12 s of it)."""

    def __init__(self, world, weights=(1.0, 0.5, 0.3)):
        self.world, self.now, self.weights = world, 10.0, weights
        self.phone = type('P', (), {'mic_snapshot': self.snapshot})()
        self.holds = []

    def snapshot(self):
        return self.now, RATE_MIC, self.world.mic(self.now, self.weights)

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        if (strong or weak or side or pair) and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.now
        self.holds.append((seconds, strong, weak, side))
        if side:
            self.world.tones.append((start, start + seconds, side[0], side[1], 1.0, 1.0))
        if pair:                                             # (the microphone and the seat follow the two actuators differently)
            left, right = pair
            gains = {(True, False): (0.9, 0.5), (False, True): (0.7, 2.0), (True, True): (1.0, 1.0)}[(left is not None, right is not None)]
            self.world.tones.append((start, start + seconds, (left or right)[0], (left or right)[1], *gains))
        if strong:
            self.world.motors.append((start, start + seconds, 0, strong))
        if weak:
            self.world.motors.append((start, start + seconds, 1, weak))
        self.now = start + seconds
        return start

    def hold_listening(self, plan, snapshot):
        taken, starts = [], []
        for seconds, drive in plan:
            starts.append(self.now)
            done = 0.0
            while done < seconds - 1e-9:
                step = min(0.12, seconds - done)
                done += step
                self.hold(step, **drive)
                taken.append(snapshot())
        return starts[0], starts, taken


def phone_of(world, rig, t_rest):
    """The phone's accelerometer record of a world's Switch tones at 414 Hz, with its rest from `t_rest` (t0, t1): what _live_phone hands over."""
    t = 9.0 + np.arange(int((rig.now + 1.0 - 9.0) * RATE_ACC)) / RATE_ACC
    rng = np.random.RandomState(9)
    a = rng.normal(0.0, 0.002, (len(t), 3))
    a[:, 2] += 9.81
    for t0, t1, hz, amp, _gm, gs in world.tones:
        on = (t >= t0) & (t < t1)
        peak = MG_PER_UNIT * sound(hz) * (amp / 0.9) * gs * cal.G / 1000.0 * math.sqrt(2.0)
        a[on, 2] += peak * np.sin(2.0 * math.pi * hz * t[on])
    stream = cal.Stream(t, a, np.zeros((len(t), 3)))
    return {'rate': RATE_ACC, 'stream': stream, 'rest': stream.cut(*t_rest), 'noise': cal.noise_of(stream.cut(*t_rest))}


# -- the phone client --

def test_the_microphones_amplitude_is_the_narrow_band_level_at_the_played_frequency():
    t, x = fold_in(RATE_MIC, SIZE / RATE_MIC, [(176.0, 0.05), (180.0, 0.01)], 2e-5)
    assert cal.mic_amplitude(x, RATE_MIC, 176.0) == pytest.approx(0.05, rel=0.03)
    assert cal.mic_amplitude(x, RATE_MIC, 240.0) < 1e-4                      # (nothing at a frequency that is not there)
    assert cal.mic_amplitude(x[:100], RATE_MIC, 176.0) is None


def test_a_level_is_the_median_over_the_snapshots_minus_the_baseline_and_needs_ten_times_it():
    quiet = [(10.0 + i * 0.1, RATE_MIC, fold_in(RATE_MIC, SIZE / RATE_MIC, [], 2e-4, seed=i)[1].astype(np.float32)) for i in range(5)]
    base = cal.mic_baseline(quiet, 120.0)
    loud = [(20.0 + i * 0.1, RATE_MIC, fold_in(RATE_MIC, SIZE / RATE_MIC, [(120.0, 0.01)], 2e-4, seed=i)[1].astype(np.float32)) for i in range(3)]
    got = cal.mic_reading(loud, quiet, 120.0)
    assert got['level'] == pytest.approx(0.01, rel=0.05) and got['snr'] > cal.SNR_MIN and got['baseline'] == base and got['n'] == 3
    faint = [(20.0 + i * 0.1, RATE_MIC, fold_in(RATE_MIC, SIZE / RATE_MIC, [(120.0, 3.0 * base)], 2e-4, seed=i)[1].astype(np.float32)) for i in range(3)]
    assert cal.mic_reading(faint, quiet, 120.0)['level'] is None                 # (3 x the baseline: not a reading)
    assert cal.mic_reading(loud[:2], quiet, 120.0)['level'] is None              # (under cal.MIC_MIN snapshots)
    assert cal.mic_baseline(quiet[:2], 120.0) is None


def test_the_accelerometer_is_refused_from_045_of_its_rate():
    assert ph.tone_line(160.0, 414.0) == (160.0, False)
    assert ph.tone_line(185.0, 414.0)[1] is False and ph.tone_line(187.0, 414.0)[1] is True
    shown, refused = ph.tone_line(199.0, 414.0)
    assert refused and shown == pytest.approx(199.0)


def test_the_transfer_is_one_ratio_where_three_frequencies_agree_and_nothing_else():
    good = cal.mic_transfer([(m, m / 600.0 * (1.0 + e)) for m, e in ((30.0, 0.05), (60.0, -0.1), (90.0, 0.0), (120.0, 0.08))])
    assert good['ok'] and good['ratio'] == pytest.approx(600.0, rel=0.1) and good['spread'] < 0.1 and good['n'] == 4
    few = cal.mic_transfer([(30.0, 0.05), (60.0, 0.1)])
    assert not few['ok'] and few['ratio'] is None and few['n'] == 2
    wild = cal.mic_transfer([(30.0, 0.05), (60.0, 0.5), (90.0, 0.01)])
    assert not wild['ok'] and wild['ratio'] is None and wild['spread'] > cal.MIC_SPREAD_MAX
    assert cal.mic_transfer([]) == {'ratio': None, 'spread': None, 'n': 0, 'ok': False}


def test_the_table_takes_the_accelerometer_where_it_reads_the_microphone_beyond_and_flags_the_rest():
    transfer = {'ratio': 600.0, 'ok': True}
    points = [{'hz': 80.0, 'amp': 0.9, 'acc': 30.0, 'acc_why': None, 'mic': 0.05},
              {'hz': 160.0, 'amp': 0.45, 'acc': None, 'acc_why': 'nyquist', 'mic': 0.1},        # (played at half: scaled to 0.9 by linearity)
              {'hz': 300.0, 'amp': 0.9, 'acc': None, 'acc_why': 'nyquist', 'mic': None},
              {'hz': 50.0, 'amp': 0.9, 'acc': None, 'acc_why': 'noise', 'mic': None}]
    table = cal.mic_table(points, transfer, 0.9)
    assert [r[0] for r in table] == [50.0, 80.0, 160.0, 300.0]
    assert table[0][2] == 'unseen' and table[1] == [80.0, 30.0, 'acc'] and table[2][2] == 'mic' and table[2][1] == pytest.approx(0.1 * 600.0 * 2.0)
    assert table[3][2] == 'nyquist'
    relative = cal.mic_table(points, {'ratio': None, 'ok': False}, 0.9)
    assert relative[2] == [160.0, None, 'mic_relative']
    floors = cal.mic_floors([[200.0, 140.0, 'mic'], [300.0, 50.0, 'mic'], [100.0, 40.0, 'acc'], [250.0, None, 'mic_relative']], 0.9, 186.0)
    assert floors == [[200.0, 0.643, ['mic']], [300.0, 0.7, ['mic', 'unfeelable']]]        # (0.9 x 100 / 140; 0.9 x 100 / 50 = 1.8 > FLOOR_MAX)


# -- a motor's pitch --

def erm_wave(f0, seconds, rate=RATE_MIC, weights=(0.3, 1.0, 0.6), f1=None):
    """A harmonic-rich ERM-like sound: the fundamental weaker than its second harmonic, from f0 to f1 (linear) over the time."""
    t = np.arange(int(seconds * rate)) / rate
    f = f0 if f1 is None else f0 + (f1 - f0) * t / seconds
    phase = 2.0 * math.pi * np.cumsum(np.ones_like(t) * f) / rate
    rng = np.random.RandomState(3)
    return (0.02 * sum(w * np.sin((k + 1) * phase) for k, w in enumerate(weights)) + rng.normal(0.0, 2e-4, len(t))).astype(np.float32)


@pytest.mark.parametrize('hz', (27.0, 33.0, 42.0, 56.0))
def test_the_spin_frequency_is_the_fundamental_even_where_a_harmonic_is_the_strongest_line(hz):
    got, snr = cal.mic_pitch(erm_wave(hz, 0.34), RATE_MIC)
    assert got == pytest.approx(hz, rel=0.04) and snr > cal.SNR_MIN
    pure, _ = cal.mic_pitch(erm_wave(hz, 0.34, weights=(1.0,)), RATE_MIC)
    assert pure == pytest.approx(hz, rel=0.04)                                         # (a pure tone: the strongest line)


def test_a_sound_without_a_line_in_range_has_no_spin():
    t = np.arange(16384) / RATE_MIC
    assert cal.mic_pitch((0.02 * np.sin(2.0 * math.pi * 250.0 * t)).astype(np.float32), RATE_MIC)[0] is None


def test_the_pitch_settles_when_it_stays_within_ten_percent_of_its_end():
    track = [(t, 56.0 - 14.0 * math.exp(-(t - 1.0) / 0.3)) for t in np.arange(0.5, 1.0, 0.05)] + [(1.0 + k * 0.05, 42.0 + 14.0 * (1.0 - math.exp(-k * 0.05 / 0.3))) for k in range(0, 24)]
    settle = cal.pitch_settle(track, 1.0)
    assert settle == pytest.approx(0.3 * math.log(14.0 / 5.6), abs=0.1)                  # to within 10 % of 56 Hz: 0.27 s
    assert cal.pitch_settle([(t, 50.0) for t in np.arange(0.0, 2.0, 0.05)], 1.0) == 0.0     # (it did not move)
    assert cal.pitch_settle([(t, 30.0) for t in np.arange(0.5, 1.0, 0.05)] + [(1.0, 40.0), (1.05, 40.0), (1.1, 40.0), (1.15, 60.0), (1.2, 40.0), (1.25, 60.0), (1.3, 40.0)], 1.0) is None   # (not steady at the end)
    assert cal.pitch_settle(track[:12], 1.0) is None


# -- the run's parts, on the simulated seat --

import functools


@functools.lru_cache(maxsize=1)
def sweep_world():
    world = World()
    rig = MicRig(world)
    out = []
    quiet = run._mic_quiet(rig, rig.phone, out.append)
    t_rest = (rig.now - 1.9, rig.now - 0.1)
    sweep = run._mic_sweep(rig, rig.phone, quiet, [], out.append)
    return world, rig, quiet, sweep, out, t_rest


def test_the_sweep_plays_the_low_band_at_one_amplitude_in_sixth_octaves_and_reads_the_resonance():
    world, rig, quiet, sweep, out, _rest = sweep_world()
    assert len(quiet) >= cal.MIC_MIN
    assert {s['mode'] for s in sweep} == {'left', 'right', 'both'}
    both = [s for s in sweep if s['mode'] == 'both']
    sweep = both
    freqs = [s['hz'] for s in sweep]
    assert freqs == sorted(freqs) and freqs[0] == pytest.approx(40.0, rel=0.03) and freqs[-1] == pytest.approx(320.0, rel=0.03)
    assert all(b / a > run.MIC_NEAR for a, b in zip(freqs, freqs[1:])) and len(freqs) >= 19
    assert {s['amp'] for s in sweep} == {0.9}
    assert all(sec <= run.MAX_ON for sec, *_r in rig.holds) and sum(sec for sec, *_r in rig.holds) < 180.0       # (three plays of every frequency: under three minutes)
    levels = {round(s['hz']): s['mic']['level'] for s in sweep}
    peak = max(sweep, key=lambda s: s['mic']['level'] or 0.0)
    assert 170.0 <= peak['hz'] <= 185.0 and peak['mic']['level'] == pytest.approx(MIC_PER_UNIT * sound(peak['hz']), rel=0.1)
    near = lambda hz: min(sweep, key=lambda s: abs(s['hz'] - hz))
    assert near(200.0)['mic']['level'] / peak['mic']['level'] == pytest.approx(sound(near(200.0)['hz']) / sound(peak['hz']), rel=0.15)
    assert all(s['mic']['n'] >= cal.MIC_MIN for s in sweep) and all(s['mic']['level'] is not None for s in sweep)
    assert any(l.startswith('  sweep 176 Hz') or l.startswith('  sweep 17') for l in out)
    assert levels


def test_a_limit_lowers_the_sweeps_amplitude_near_its_frequency():
    assert run._mic_amp([[100.0, 0.6, 0.7], [250.0, None, None]], 110.0) == 0.6
    assert run._mic_amp([[100.0, 0.6, 0.7], [250.0, None, None]], 240.0) == run.MIC_AMP
    assert run._mic_amp([], 100.0) == run.MIC_AMP


def test_the_response_table_is_the_accelerometers_to_its_range_and_the_microphones_beyond_by_one_ratio():
    world, rig, quiet, sweep, out, t_rest = sweep_world()
    heard = run._mic_results(sweep, phone_of(world, rig, t_rest), out.append)
    table = {round(hz): (mg, source) for hz, mg, source in heard['table']}
    assert heard['amp'] == 0.9 and heard['transfer']['ok'] and heard['transfer']['ratio'] == pytest.approx(MG_PER_UNIT / MIC_PER_UNIT, rel=0.2)
    assert heard['limit_hz'] == pytest.approx(0.45 * RATE_ACC)
    for hz, (mg, source) in table.items():
        if hz >= 187:
            assert source == 'mic' and mg == pytest.approx(MG_PER_UNIT * sound(hz), rel=0.25), (hz, mg, source)         # (above the accelerometer's range)
        if source == 'acc':
            assert hz < heard['limit_hz'] and mg == pytest.approx(MG_PER_UNIT * sound(hz), rel=0.15)
    assert table[199 if 199 in table else min((h for h in table if h > 190), key=lambda h: abs(h - 199))][1] == 'mic'        # (the accelerometer's bogus 199 Hz point is gone)
    # over the range the floors are the amplitude that delivers 100 mg at 0.9, FLOOR_MAX where it cannot: marked unfeelable
    by_hz = {round(hz): (a, flags) for hz, a, flags in heard['floors']}
    assert by_hz and all('mic' in flags for _a, flags in by_hz.values())
    top = max(by_hz)
    assert 'unfeelable' in by_hz[top][1] and by_hz[top][0] == 0.7 and top in {round(h) for h in heard['unfeelable']}
    mid = min((h for h in by_hz if 'unfeelable' not in by_hz[h][1]), key=lambda h: abs(h - 220))
    assert by_hz[mid][0] == pytest.approx(0.9 * 100.0 / (MG_PER_UNIT * sound(mid)), rel=0.25)
    merged = run._merge_floors([[100.0, 0.3, []], [200.0, 0.5, ['aliased']], [320.0, 0.5, ['aliased']]], heard['floors'], heard['limit_hz'])
    assert [r[0] for r in merged] == sorted(r[0] for r in merged) and merged[0] == [100.0, 0.3, []]
    assert all(r[0] < heard['limit_hz'] or 'mic' in r[2] for r in merged)
    text = '\n'.join(out)
    assert 'Microphone to mg, both: x' in text and 'nyquist' in text and 'Not felt even' in text


def test_a_transfer_that_does_not_hold_leaves_the_microphones_points_relative():
    world, rig, quiet, sweep, out, t_rest = sweep_world()
    phone = phone_of(world, rig, t_rest)
    wild = dict(phone, stream=phone['stream'])
    # an accelerometer that reads each tone with a different gain: no one ratio fits
    a = phone['stream'].a.copy()
    t = phone['stream'].t
    for k, (t0, t1, hz, amp, _gm, _gs) in enumerate(world.tones):
        on = (t >= t0) & (t < t1)
        a[on, 2] = 9.81 + (a[on, 2] - 9.81) * (hz / 100.0) ** 1.5
    wild['stream'] = cal.Stream(t, a, np.zeros((len(t), 3)))
    heard = run._mic_results(sweep, wild, out.append)
    assert not heard['transfer']['ok'] and heard['transfer']['ratio'] is None
    assert any(source == 'mic_relative' and mg is None for _hz, mg, source in heard['table']) and heard['floors'] == []
    assert any('not trusted' in l for l in out)


def drive_motor(index, weights):
    world = World()
    rig = MicRig(world, weights)
    return world, rig


@pytest.mark.parametrize('index, weights', [(0, (1.0, 0.5, 0.3)), (1, (0.3, 1.0, 0.6))])
def test_a_motors_pitch_step_gives_its_settling_time(index, weights):
    world, rig = drive_motor(index, weights)
    lines = []
    got = run._pitch_step(rig, index, rig.phone, lines.append)
    low, high = run.PITCH_STEPS[index]
    # first order with tau 0.3: to within 10 % of the end takes 0.27 to 0.52 s on these steps
    assert got['pitch_settle']['up'] is not None and 0.1 <= got['pitch_settle']['up'] <= 0.7
    assert got['pitch_settle']['down'] is not None and 0.1 <= got['pitch_settle']['down'] <= 0.8
    assert got['pitch_settle_s'] == max(got['pitch_settle'].values())
    assert all(sec <= run.MAX_ON for sec, *_ in rig.holds) and [s for s, *_ in rig.holds[:3]] and lines
    # the segments played: low, high, low (one motor), and each under MAX_ON
    played = [(s, a, b) for s, a, b, _side in rig.holds if a or b]
    assert {(a if index == 0 else b) for _s, a, b in played} == {low, high}


def test_a_steps_spin_frequency_is_the_median_over_its_snapshots():
    world = World(tau=0.08)
    rig = MicRig(world, (0.3, 1.0, 0.6))
    t_on, _starts, taken = rig.hold_listening([(run.ERM_ON, {'strong': 0.0, 'weak': 1.0})], rig.phone.mic_snapshot)
    snaps = cal.mic_inside(taken, t_on + run.ERM_SETTLE_S, t_on + run.ERM_ON)
    hz, ratio = run._mic_spin(snaps)
    assert snaps and hz == pytest.approx(56.0, rel=0.1) and ratio > cal.SNR_MIN
    assert run._mic_spin([]) == (None, None)


def test_the_rigs_listening_hold_polls_the_phone_in_a_thread_and_keeps_to_the_segments():
    calls = []
    rig = run.Rig()
    start, starts, taken = rig.hold_listening([(0.15, {}), (0.15, {})], lambda: calls.append(1) or (1.0, RATE_MIC, None))
    assert len(starts) == 2 and starts[1] - starts[0] >= 0.14 and len(taken) == len(calls) >= 2 and start == starts[0]
    none = run.Rig().hold_listening([(0.1, {})], lambda: None)
    assert none[2] == []
    with pytest.raises(ValueError):
        run.Rig().hold_listening([(run.MAX_ON + 0.1, {'strong': 0.5})], lambda: None)


def test_a_run_with_a_phone_without_a_microphone_says_so_and_measures_as_before():
    from tests.test_seat_shaker_cal import FakeRig
    from tests.test_seat_shaker_phone import FakePhone, phone_record
    rig = FakeRig()
    rig.models = {'erm': '054c:05c4', 'hd': '057e:2009'}
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)),
                         out=lambda line: None)
    lines = []
    results, _pair, _notes = run.run(rig, out=lines.append)
    said = [l for l in lines if "has no microphone" in l]
    assert len(said) == 1 and 'countersteer-seat-shaker.phyphox' in said[0] and 'above ~184 Hz' in said[0]
    assert not any(k.startswith('mic_') for k in results['hd']) and 'response' in results['hd'] and 'floors' in results['hd']
    assert any(l.startswith('  step low band') and 'refused' in l and 'nyquist' in l for l in lines)         # (the 200 Hz step: over 0.45 of the phone's rate)


def test_each_actuator_is_swept_alone_and_both_and_stored_per_side_with_the_old_keys_meaning_both():
    world, rig, quiet, sweep, out, t_rest = sweep_world()
    n = len({s['hz'] for s in sweep})
    assert len(sweep) == 3 * n
    heard = run._mic_results(sweep, phone_of(world, rig, t_rest), out.append)
    assert set(heard['sides']) == {'left', 'right', 'both'}
    for key in ('table', 'transfer', 'rows', 'floors', 'unfeelable'):
        assert heard[key] == heard['sides']['both'][key]                      # (the old keys are 'both')
    ratios = {m: heard['sides'][m]['transfer']['ratio'] for m in run.MIC_MODES}
    assert all(r is not None for r in ratios.values())
    base = MG_PER_UNIT / MIC_PER_UNIT
    assert ratios['both'] == pytest.approx(base, rel=0.2) and ratios['left'] == pytest.approx(base * 0.5 / 0.9, rel=0.2) \
        and ratios['right'] == pytest.approx(base * 2.0 / 0.7, rel=0.2)             # (a ratio per side: the microphone does not follow the seat)
    # the right actuator is stronger at the seat: its table is higher, its floors lower
    left = {round(hz): mg for hz, mg, src in heard['sides']['left']['table'] if mg}
    right = {round(hz): mg for hz, mg, src in heard['sides']['right']['table'] if mg}
    assert all(right[h] > left[h] for h in left if h in right)
    assert 'Microphone to mg, left:' in '\n'.join(out) and 'Microphone to mg, right:' in '\n'.join(out)


def test_a_side_whose_transfer_is_refused_has_relative_points_and_no_floors_while_the_others_stay():
    world, rig, quiet, sweep, out, t_rest = sweep_world()
    phone = phone_of(world, rig, t_rest)
    a = phone['stream'].a.copy()
    t = phone['stream'].t
    for t0, t1, hz, amp, gm, gs in world.tones:
        if gs == 2.0:                                                         # (the right actuator's tones: a gain that runs with frequency)
            on = (t >= t0) & (t < t1)
            a[on, 2] = 9.81 + (a[on, 2] - 9.81) * (hz / 100.0) ** 1.5
    heard = run._mic_results(sweep, dict(phone, stream=cal.Stream(t, a, np.zeros((len(t), 3)))), out.append)
    assert not heard['sides']['right']['transfer']['ok'] and heard['sides']['right']['floors'] == []
    assert any(src == 'mic_relative' for _hz, _mg, src in heard['sides']['right']['table'])
    assert heard['sides']['left']['transfer']['ok'] and heard['sides']['both']['floors']
    assert any('not trusted' in l and 'give no floors' in l for l in out)
