"""Seat shaker, audio output: the synth's own waveform (seat_shaker.Synth rendered at 48 kHz: the engine's firing
frequency and its harmonic, wheelspin, lock-up, ABS, sliding, road) to a sound output, for a tactile transducer ("bass
shaker") on an amplifier. Used only inside the shaker's process (seat_shaker_process), never in the GUI or the FFB engine.

    Synth.render(n) --> soft limiter --> high-pass 15 Hz --> low-pass 200 Hz --> fade gain --> S16 stereo bytes
        --> AudioOutput: GStreamer appsrc ! audioconvert ! pulsesink (PipeWire's pulse server), small buffers

The waveform stays physical: the only processing is the transducer's band (15 to 200 Hz: no DC or infrasound, nothing the
transducer cannot move), a soft limiter BEFORE the filters (so the peaks never reach full scale and no clip harmonics get
to the amplifier) and a 40 ms fade in and out so a start or a stop never steps the cone. Each channel plays what it is set
to: a zone (seat, pedals: Synth.render_zones, each part where a real car puts it) or the mono mix ('both', the default:
both channels the same signal as before zones) or nothing, at its own strength (0 to 1, after the engine and traction
levels, before the soft limiter). start_test(channel) plays an identifiable signal on one channel alone (TEST_PULSES
pulses of 40 Hz: two on the left, three on the right, 1.5 s) at that channel's strength.

Pacing: the process tops the appsrc queue up to TARGET_QUEUE_MS every pass (it reads appsrc's current-level-bytes) and the
sink is not synced to a clock (sync=false: its ring buffer's backpressure is the clock), so the queue cannot grow whatever
the drift between clocks; timestamps are from the sample count.

Latency (synth to the sink's buffer), worst case: the appsrc queue TARGET_QUEUE_MS (14 ms) + pulsesink buffer-time
(12 ms) = 26 ms, plus the server's own quantum for the stream (latency-time asks for 4 ms; PipeWire may use more, and it
is not measured here: no sound is played in tests)."""
import array
import logging
import math

from . import seat_shaker as ss

AUDIO_RATE = 48000
CHANNELS = 2
LOW_PASS_HZ = 200.0
HIGH_PASS_HZ = 15.0
KNEE = 0.3                       # the soft limiter is linear below this, and tends to CEILING above it
CEILING = 0.5                    # (the worst case of every source at once peaks near twice this after the filters: under full scale)
FADE_S = 0.04
BUFFER_US = 12000                # pulsesink buffer-time
LATENCY_US = 4000                # pulsesink latency-time
TARGET_QUEUE_MS = 14.0           # what the process keeps in appsrc's queue
MAX_QUEUE_MS = 140.0             # appsrc's own limit: room for the closing fade on top of the queue (leaky: never grows past it)
MAX_BLOCK = AUDIO_RATE // 10     # most samples one pass renders (a stall is not caught up with)
QUIET = 1e-4                     # a peak below this is silence
QUIET_S = 1.0                    # s of silence after which zeros are sent without rendering
SILENCE_MS = 60.0               # zeros after the fade and before the end of stream: sync=false, so the stop lands in silence
EOS_WAIT_NS = 150 * 1000 * 1000
TEST_HZ = 40.0
TEST_LEVEL = 0.3                 # the test pulses' amplitude at 100 %: the soft limiter's knee, firm but moderate
TEST_S = 1.5
TEST_PULSE_S = 0.2
TEST_PULSES = ((0.1, 0.7), (0.1, 0.5, 0.9))      # left: two pulses, right: three, so the channels cannot be mistaken


def demand_curve(x, top=None):
    """The synth's waveform value over the device's range (the traction targets reach about 1.5, seat_shaker_cal.DEMAND_TOP_AMP) through the
    response curve (shipped defaults: its line to the knee, then logarithmic, ending at 1 at the top of the demand), before the soft
    limiter, so a loud event is compressed, not flat-topped."""
    from . import seat_shaker as ss
    from . import seat_shaker_cal as cal
    a = abs(x)
    if a <= 0.5:
        return x
    xm = top or cal.DEMAND_TOP_AMP['erm_strong']
    y = ss.feel_curve(a, 2.0, 1.0, None, xm) - 1.0           # (a line of slope 1 over a range of 1: the curve's shape alone)
    return y if x > 0 else -y


def soft_limit(x):
    """Linear to KNEE, then a smooth knee to CEILING: no value reaches full scale, no hard corner."""
    a = abs(x)
    if a <= KNEE:
        return x
    y = KNEE + (CEILING - KNEE) * math.tanh((a - KNEE) / (CEILING - KNEE))
    return y if x > 0 else -y


def test_signal(channel, t):
    """The test signal's value (before the channel's strength) `t` seconds in: 40 Hz pulses with a raised-cosine envelope;
    the left channel has two, the right three; 0 after TEST_S."""
    for start in TEST_PULSES[channel]:
        x = t - start
        if 0.0 <= x < TEST_PULSE_S:
            return TEST_LEVEL * math.sin(2.0 * math.pi * TEST_HZ * x) * math.sin(math.pi * x / TEST_PULSE_S) ** 2
    return 0.0


class AudioRenderer:
    """The Synth at AUDIO_RATE, band-limited, as 16-bit interleaved frames. Starts with a fade in."""

    def __init__(self, rate=AUDIO_RATE, low_pass=LOW_PASS_HZ, channels=CHANNELS, high_pass=HIGH_PASS_HZ):
        self.rate = int(rate)
        self.channels = channels
        self.synth = ss.Synth(self.rate)
        self._chains = [((ss._Biquad(high_pass, self.rate, True), ss._Biquad(high_pass, self.rate, True)),
                         (ss._Biquad(low_pass, self.rate, False), ss._Biquad(low_pass, self.rate, False)))
                        for _ in range(channels)]
        self.hp, self.lp = self._chains[0]                 # (the first channel's filters)
        self.quiet_for = 0.0
        self.gain, self.gain_target = 1.0, 1.0
        self.zones = [('both', 1.0)] * channels            # per channel: what it plays and how strongly
        self._test = None                                  # (channel, points played)
        self.fade_in()

    def update(self, frame):
        self.synth.update(frame)

    def set_levels(self, engine, traction):
        self.synth.set_levels(engine, traction)

    def set_channels(self, zones):
        """((zone, strength 0..1), ...) per channel; zone 'both', 'seat', 'pedals' or 'off'."""
        self.zones = [(z if z in ('both', 'seat', 'pedals', 'off') else 'both', min(max(float(k), 0.0), 1.0))
                      for z, k in list(zones)[:self.channels]] + [('both', 1.0)] * max(self.channels - len(zones), 0)

    def start_test(self, channel):
        """Play the test signal on `channel` (0 left, 1 right) and silence the other: the synth is muted meanwhile."""
        if 0 <= channel < self.channels and self._test is None:         # (a press during a test does not restart it)
            self._test = (channel, 0)

    @property
    def testing(self):
        return self._test is not None

    def fade_in(self):
        """From silence to full over FADE_S (when the output opens)."""
        self.gain, self.gain_target = 0.0, 1.0

    @property
    def idle(self):
        """Silent for QUIET_S and nothing pending: zeros can be sent without rendering."""
        t = self.synth.target
        return (self.quiet_for >= QUIET_S and not any(t.values()) and self.synth._thump <= 0.01
                and self.synth._surge <= 0.01 and self._test is None)

    def samples(self, n):
        """The next n points of the first channel (see channel_samples)."""
        return self.channel_samples(n)[0]

    def channel_samples(self, n):
        """The next n points of each channel (lists): per channel its zone's mix at its strength, limited, band-limited,
        faded, in -1..1."""
        mono, seat, pedals = self.synth.render_zones(n)
        step = 1.0 / (FADE_S * self.rate)
        source = {'both': mono, 'seat': seat, 'pedals': pedals}
        test, played = self._test if self._test is not None else (None, 0)
        cols = [[] for _ in range(self.channels)]
        peak = 0.0
        for i in range(n):
            if self.gain != self.gain_target:
                self.gain = min(self.gain + step, self.gain_target) if self.gain < self.gain_target \
                    else max(self.gain - step, self.gain_target)
            for c in range(self.channels):
                zone, strength = self.zones[c]
                if test is not None:
                    raw = test_signal(c, (played + i) / self.rate) * strength if c == test else 0.0
                else:
                    raw = source[zone][i] * strength if zone in source else 0.0
                (h1, h2), (l1, l2) = self._chains[c]
                y = l2(l1(h2(h1(soft_limit(demand_curve(raw))))))
                peak = max(peak, abs(y))
                cols[c].append(max(-1.0, min(1.0, y * self.gain)))
        if test is not None:
            played += n
            self._test = (test, played) if played < int(TEST_S * self.rate) else None
        if peak < QUIET:
            self.quiet_for += n / self.rate
        else:
            self.quiet_for = 0.0
        return cols

    def _pcm(self, cols):
        pcm = array.array('h')
        for frame in zip(*cols):
            pcm.extend([int(round(x * 32767.0)) for x in frame])
        return pcm.tobytes()

    def render(self, n):
        """n points as S16LE interleaved bytes (zeros without rendering while idle)."""
        if self.idle and self.gain == self.gain_target:
            return bytes(n * self.channels * 2)
        return self._pcm(self.channel_samples(n))

    def fade_out(self):
        """FADE_S of the waveform going to zero, as bytes: pushed before the output stops, so it never cuts mid-cycle."""
        self.gain_target = 0.0
        n = int(FADE_S * self.rate)
        data = self._pcm(self.channel_samples(n))
        self.gain = 0.0
        return data


# -- sinks --

def _gst():
    import gi
    gi.require_version('Gst', '1.0')
    from gi.repository import Gst
    Gst.init(None)
    return Gst


def list_sinks(gst=None):
    """[(pulse sink name, description)] of the sound outputs (Gst.DeviceMonitor, Audio/Sink): nothing is opened or played."""
    try:
        gst = gst or _gst()
        monitor = gst.DeviceMonitor.new()
        monitor.add_filter('Audio/Sink', None)
        monitor.start()
        try:
            devices = list(monitor.get_devices() or ())
        finally:
            monitor.stop()
    except Exception:
        logging.debug("seat shaker: listing the sound outputs", exc_info=True)
        return []
    out = []
    for dev in devices:
        props = dev.get_properties()
        name = None
        try:
            name = dev.get_property('internal-name')           # the sink's own name (what pulsesink's device takes)
        except (TypeError, AttributeError):
            pass
        if not name and props is not None:
            name = props.get_string('node.name')               # (the card's device.name is not a sink)
        if name:
            out.append((name, dev.get_display_name() or name))
    return sorted(out, key=lambda x: x[1].lower())


def pipeline_description(sink="pulsesink name=sink buffer-time={} latency-time={}".format(BUFFER_US, LATENCY_US),
                         rate=AUDIO_RATE, channels=CHANNELS):
    return ("appsrc name=src is-live=true format=time do-timestamp=false block=false max-bytes={mb} "
            "caps=audio/x-raw,format=S16LE,rate={r},channels={c},layout=interleaved ! audioconvert ! {sink}").format(
                mb=int(rate * channels * 2 * MAX_QUEUE_MS / 1000.0), r=rate, c=channels, sink=sink)


class AudioOutput:
    """appsrc ! audioconvert ! pulsesink on `device` (a sink name; None: the system default). push() takes S16 frames.
    Raises where the pipeline cannot start. failed() says whether it died later (a bus error, a refused push)."""

    def __init__(self, device=None, gst=None, rate=AUDIO_RATE, channels=CHANNELS, description=None):
        self.gst = gst or _gst()
        self.device = device or None
        self.rate, self.channels = rate, channels
        self.frame_bytes = channels * 2
        self.error = None
        self.frames = 0                                        # pushed: the timestamps come from this
        self.pipeline = self.gst.parse_launch(description or pipeline_description(rate=rate, channels=channels))
        self.src = self.pipeline.get_by_name('src')
        self.sink = self.pipeline.get_by_name('sink')
        self.closed = False
        if self.device:
            self.sink.set_property('device', self.device)
        for key, value in (('sync', False), ('leaky-type', 2)):    # (leaky 2: downstream, on the source below)
            try:
                (self.sink if key == 'sync' else self.src).set_property(key, value)
            except (TypeError, AttributeError):
                pass
        if self.pipeline.set_state(self.gst.State.PLAYING) == self.gst.StateChangeReturn.FAILURE:
            self.close()
            raise RuntimeError("the sound output would not start")

    @staticmethod
    def configured_latency_ms():
        """The most a sample is held from the synth to the sink's buffer: the queue plus the sink's buffer (ms); the
        server's quantum comes on top."""
        return TARGET_QUEUE_MS + BUFFER_US / 1000.0

    def wanted_frames(self):
        """How many frames to render now: what tops the queue up to TARGET_QUEUE_MS."""
        try:
            level = int(self.src.get_property('current-level-bytes'))
        except (TypeError, AttributeError, ValueError):
            level = 0
        return max(0, int(TARGET_QUEUE_MS / 1000.0 * self.rate) - level // self.frame_bytes)

    def push(self, data):
        if self.closed or not data:
            return False
        buf = self.gst.Buffer.new_wrapped(data)
        n = len(data) // self.frame_bytes
        buf.pts = int(self.frames * self.gst.SECOND / self.rate)
        buf.duration = int(n * self.gst.SECOND / self.rate)
        self.frames += n
        ret = self.src.emit('push-buffer', buf)
        if ret not in (self.gst.FlowReturn.OK, self.gst.FlowReturn.FLUSHING):
            self.error = "the sound output refused samples ({})".format(ret)
            return False
        return True

    def failed(self):
        """The reason it stopped working (a bus error or a refused push), or None. Polled each pass; never waits."""
        if self.error is None and not self.closed:
            try:
                msg = self.pipeline.get_bus().timed_pop_filtered(0, self.gst.MessageType.ERROR)
                if msg is not None:
                    err, _debug = msg.parse_error()
                    self.error = str(getattr(err, 'message', err))
            except Exception:
                logging.debug("seat shaker: polling the audio bus", exc_info=True)
        return self.error

    def close(self, tail=None):
        """Stop. `tail`: S16 frames that fade the waveform to zero, played out (end of stream) before the pipeline goes
        down, so the transducer is not cut mid-cycle. Without it (a dead output) it stops at once."""
        if self.closed:
            return
        try:
            if tail and not self.error:
                self.push(tail + bytes(int(SILENCE_MS / 1000.0 * self.rate) * self.frame_bytes))
                self.src.emit('end-of-stream')
                self.pipeline.get_bus().timed_pop_filtered(
                    EOS_WAIT_NS, self.gst.MessageType.EOS | self.gst.MessageType.ERROR)
        except Exception:
            logging.debug("seat shaker: ending the audio output", exc_info=True)
        self.closed = True
        try:
            self.pipeline.set_state(self.gst.State.NULL)
        except Exception:
            logging.debug("seat shaker: closing the audio output", exc_info=True)
