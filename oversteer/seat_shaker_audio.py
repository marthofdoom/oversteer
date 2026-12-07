"""Seat shaker, audio output: the synth's own waveform (seat_shaker.Synth rendered at 48 kHz: the engine's firing
frequency and its harmonic, wheelspin, lock-up, ABS, sliding) to a sound output, for a tactile transducer ("bass
shaker") on an amplifier. Used only inside the shaker's process (seat_shaker_process), never in the GUI or the FFB engine.

    Synth.render(n) --> AudioRenderer (low-pass LOW_PASS_HZ, the transducer's band) --> S16 stereo bytes
        --> AudioOutput: GStreamer appsrc ! audioconvert ! pulsesink (PipeWire's pulse server), small buffers

The waveform stays physical: the only processing is the band limit (the transducer moves nothing above ~200 Hz) and the
clip at full scale; no effects. Both channels carry the same signal.

Latency: the process renders every TICK (10 ms) what has elapsed, so a sample waits at most one block (10 ms) before it
is pushed; pulsesink then buffers BUFFER_US (16 ms) with the server asked for LATENCY_US (4 ms) steps: at most
BLOCK + BUFFER_US = about 26 ms from the synth to the transducer (the sink's own request may be larger; see
AudioOutput.configured_latency_ms)."""
import array
import logging

from . import seat_shaker as ss

AUDIO_RATE = 48000
CHANNELS = 2
LOW_PASS_HZ = 200.0
GAIN = 0.9                       # the synth's about -1..1 to 90 % of full scale: the clip is a safety only
BUFFER_US = 16000                # pulsesink buffer-time
LATENCY_US = 4000                # pulsesink latency-time
BLOCK_MS = 10.0                  # the process' pass (seat_shaker_process.TICK)
MAX_BLOCK = AUDIO_RATE // 10     # most samples one pass renders (a stall is not caught up with)
QUIET = 1e-4                     # a peak below this is silence
QUIET_S = 1.0                    # s of silence after which nothing more is pushed until a sound comes


class AudioRenderer:
    """The Synth at AUDIO_RATE, band-limited, as 16-bit interleaved frames."""

    def __init__(self, rate=AUDIO_RATE, low_pass=LOW_PASS_HZ, channels=CHANNELS):
        self.rate = int(rate)
        self.channels = channels
        self.synth = ss.Synth(self.rate)
        self.lp = (ss._Biquad(low_pass, self.rate, False), ss._Biquad(low_pass, self.rate, False))
        self.quiet_for = 0.0

    def update(self, frame):
        self.synth.update(frame)

    def set_levels(self, engine, traction):
        self.synth.set_levels(engine, traction)

    def samples(self, n):
        """The next n points, band-limited, clipped to -1..1."""
        a, b = self.lp
        return [max(-1.0, min(1.0, b(a(x)) * GAIN)) for x in self.synth.render(n)]

    def render(self, n):
        """(frames, audible): n points as S16LE interleaved bytes; audible False after QUIET_S of silence (push nothing)."""
        pts = self.samples(n)
        if max(map(abs, pts), default=0.0) < QUIET:
            self.quiet_for += n / self.rate
        else:
            self.quiet_for = 0.0
        pcm = array.array('h')
        for x in pts:
            v = int(round(x * 32767.0))
            pcm.extend([v] * self.channels)
        return pcm.tobytes(), self.quiet_for < QUIET_S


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
        if props is not None:
            for key in ('node.name', 'device.name'):
                name = props.get_string(key)
                if name:
                    break
        if name:
            out.append((name, dev.get_display_name() or name))
    return sorted(out, key=lambda x: x[1].lower())


class AudioOutput:
    """appsrc ! audioconvert ! pulsesink on `device` (a sink name; None: the system default). push() takes S16 frames."""

    def __init__(self, device=None, gst=None, rate=AUDIO_RATE, channels=CHANNELS):
        self.gst = gst or _gst()
        self.device = device or None
        self.rate, self.channels = rate, channels
        desc = ("appsrc name=src is-live=true format=time do-timestamp=true block=false max-bytes={mb} "
                "caps=audio/x-raw,format=S16LE,rate={r},channels={c},layout=interleaved ! audioconvert ! "
                "pulsesink name=sink buffer-time={b} latency-time={l}").format(
                    mb=rate * channels * 2 // 10, r=rate, c=channels, b=BUFFER_US, l=LATENCY_US)
        self.pipeline = self.gst.parse_launch(desc)
        self.src = self.pipeline.get_by_name('src')
        self.sink = self.pipeline.get_by_name('sink')
        if self.device:
            self.sink.set_property('device', self.device)
        try:
            self.src.set_property('leaky-type', 2)             # downstream: a late block is dropped, never queued
        except (TypeError, AttributeError):
            pass
        self.pipeline.set_state(self.gst.State.PLAYING)
        self.closed = False

    @staticmethod
    def configured_latency_ms():
        """The most a sample is held from the synth to the sink's buffer: one pass plus the sink's buffer (ms)."""
        return BLOCK_MS + BUFFER_US / 1000.0

    def push(self, data):
        if self.closed or not data:
            return False
        buf = self.gst.Buffer.new_wrapped(data)
        return self.src.emit('push-buffer', buf) == self.gst.FlowReturn.OK

    def close(self):
        """Stop the pipeline (the sink goes quiet at once: nothing is queued beyond BUFFER_US)."""
        if self.closed:
            return
        self.closed = True
        try:
            self.pipeline.set_state(self.gst.State.NULL)
        except Exception:
            logging.debug("seat shaker: closing the audio output", exc_info=True)
