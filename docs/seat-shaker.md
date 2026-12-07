# Seat shaker

A game controller with rumble (Linux FF_RUMBLE, any non-wheel pad) on or under the seat plays the engine and the tyres'
traction from telemetry. FFB tab, "Seat shaker" list (also the web page's Countersteer tab): switch (profile key
`seat_shaker`, off by default), controller (`seat_shaker_device`, name; empty: the first rumble device without
FF_CONSTANT/FF_SPRING), engine and traction level in % (`seat_shaker_engine`, `seat_shaker_traction`). It needs no wheel: the choice is also kept app-wide in `seat_shaker.ini` in the config folder, which a profile without the keys falls back to.
The pad list reads /sys/class/input/eventN/device/capabilities/ff (no device node is opened until a pad is chosen).

Outputs are a set, any number at once (`seat_shaker_outputs`, a JSON list of ids: `pad:NAME` a rumble controller by
name, `pad:` the first one, `audio`, `hd` the Switch Pro Controller's HD rumble; profile key with the app-wide fallback).
The window and the web page show one checkbox per output found on the machine (and per chosen one that is not connected).
Every chosen output gets the same synth through its own mapping and is opened, retried (every 2 s) and lost on its own:
one unplugged does not stop the others. No device node is opened twice (a pad another output plays is skipped; the Switch
controller is listed once, as HD). The older single choice still loads: a profile or `seat_shaker.ini` with only
`seat_shaker_output` / `seat_shaker_device` reads as that one output, and those two keys keep following the first
chosen output for an older version.

Older single output: `seat_shaker_output` is `controller` (default), `audio` or `hd`; `seat_shaker_audio_device` is a sound sink name (empty: the
system default; the window lists the sinks with Gst.DeviceMonitor, Audio/Sink). Both are profile keys with the app-wide
fallback. Nothing plays unless the switch is on and Audio is chosen.

Layers (the boundary is Synth -> waveform, so an audio shaker or the Switch Pro's HD rumble can be added as outputs):
1. `oversteer/seat_shaker.py`, pure: `Synth.update(sample)`, `Synth.render(n)` (1 kHz; any rate). Engine at
   rpm / 60 x cylinders / 2 (cylinders from the game, else 4) with its 2nd harmonic, amplitude from the torque (sent or
   throttle on a torque curve), idle lope, rev-limiter cut, gear-change thump. Traction in units of each tyre's peak:
   wheelspin (driven wheels: the game's own tyre_slip_ratio (ACR; wheel_rot x a radius learnt from free rolling only where it is not sent), Forza slip_ratio,
   RBR wheels_speed against speed), lock-up, ABS flag pulses, sliding (slip angle), Forza's surface rumble.
   `ErmMapper`: a Linkwitz-Riley split at 80 Hz, low -> the strong motor, high -> the weak, with hysteresis at the floor; ERM_START lifts values over the motor's stall.
2. `oversteer/seat_shaker_process.py`: the process ('countersteer-shaker', spawned only while on, parent-death safe),
   fed non-blocking by the listener (`Telemetry.shaker.offer`, drop on a full socket), one FF_RUMBLE effect updated in
   place at most every 10 ms and only when a magnitude changed; silence after 0.5 s without a sample.

`scripts/seat-shaker-check.py CAPTURE ...` runs the synth over recordings (no device): the engine's frequency range, how
much of the time each motor is on, and where traction fires (launch, braking, cruise). Log
`~/.cache/seat-shaker-check/latest.log`.

## Audio output and a dedicated seat shaker

`oversteer/seat_shaker_audio.py` renders the same Synth at 48 kHz (engine firing frequency and harmonic, wheelspin, lock-up,
ABS, sliding, road), soft-limits it (peaks never reach full scale, before the filters, so no clip harmonics), band-passes it
15 to 200 Hz (two cascaded Butterworth sections each, -6 dB at the corners: the transducer's band, no DC) and plays it with
GStreamer, `appsrc ! audioconvert ! pulsesink` (PipeWire's pulse server; the Flatpak has `--socket=pulseaudio`), both
channels the same, 16-bit. It runs in the shaker's own process, never in the window or the FFB engine. The output fades in
over 40 ms and fades out (then end of stream) on switch-off, a changed output or sink, EOF and SIGTERM; a dead output (bus
error, refused push) is logged once a minute at most and reopened after 2 s, doubling to 30 s. The process keeps the appsrc
queue at 14 ms (it reads `current-level-bytes`; the sink has `sync=false`, so clock drift cannot fill the queue) and
pulsesink holds 12 ms (latency-time 4 ms): at most about 26 ms from the synth to the transducer plus the server's quantum
for the stream (not measured here). After one second of silence zeros are sent without rendering. The sink list is read
when the dropdown opens (each sink's `internal-name`).

A controller's motors are small, slow to start and cannot play an engine's frequency (the pad mapping only follows the
power in two bands). Where the output is a controller, the window and the web page recommend a dedicated shaker: any tactile
transducer ("bass shaker", a Dayton Audio TT25 or BST-1 class one) with a small class-D amplifier, fed from a sound output.
A cheap USB sound card keeps game audio separate from the shaker. It needs no driver on Linux (it is just a sound
output), plays the engine's real frequency and delivers far more force than a controller. Mount it on the seat frame or
under the seat, choose Audio as the output and the sound card as the Sound output, and set the amplifier's volume so the
engine level at 100 % is firm but not clipping.

## Switch Pro Controller HD rumble

`oversteer/seat_shaker_hd.py` (its module text has the evidence, with the kernel functions by name). Output id `hd`, the
Pro Controller (057e:2009) on its USB cable with the kernel's `hid_nintendo` bound; nothing is unbound and no root or
setup is needed where udev gives the seat's user the hidraw node (the rules Steam and most distributions ship). Where it
does not, or on Bluetooth, the same controller plays through the generic FF_RUMBLE path and the line under the outputs
says why.

- The driver's FF_RUMBLE has fixed frequencies (160 and 320 Hz) and one amplitude, so the frequencies need the raw
  rumble report 0x10 on the hidraw node, beside the driver. The driver sends rumble only for an FF effect, so nothing
  overrides the packets while no game plays rumble on that controller (Steam Input with the controller enabled would).
- Each actuator plays two sines: a low band (41 to 626 Hz) and a high band (82 to 1253 Hz), each with its own amplitude
  (101 steps, 0 to 1.003), four bytes a side; the encoder is checked against the documented tables.
- Mapping (the same on both actuators): the low band plays the engine's firing frequency (41 to 300 Hz, above it the
  half order) at the engine's amplitude with the limiter's cuts and the gear thump. Traction plays as pulses at the
  actuators' resonance (160 and 320 Hz), silent between them: lock-up and ABS at 17 and 14 Hz, wheelspin and sliding
  irregular. An event of 0.3 or more takes both bands and mutes the engine; a weaker one plays on the high band over
  it. The carrier is the event's own frequency where one is believable (below), else the resonance. `ENGINE_BOOST` (0, off) adds the engine at the high band's resonance. No measured response curve of the actuators
  was found: resonance near 160 and 320 Hz is from the driver's defaults and from the test on the seat, where 100 Hz
  could not be felt.
- A packet every 12.5 to 15 ms while something plays; silence three times, then nothing.
- Silence whatever happens: on stop, exit, SIGTERM, the window's death and unplugging the output sends silence twice;
  and it holds an endless zero FF_RUMBLE effect on the controller's event node, which the kernel stops when the process
  ends in any way (kill -9 too), making the driver send silence itself. Without that node the raw path is not used.

Traction frequencies (`HdMapper`; the speeds are `Synth.motion`, from the same telemetry channels as the amplitudes):

| Event | Carrier | Pulse |
| --- | --- | --- |
| Lock-up, ABS | ground speed / tread spacing | the wheel's lock-and-release rate measured from the slip passing its peak (4 to 25 Hz, the last cycle); none measured: 17 Hz lock-up, 14 Hz ABS (the synth's) |
| Wheelspin | slip speed / tread spacing, slip speed = slip ratio x max(speed, 3 m/s) | irregular |
| Slide | sliding speed / tread spacing, sliding speed = speed x slip angle (rad) | irregular, softer |

Tread spacing is 30 mm (road tyres' tread blocks are about 25 to 40 mm apart). The formula is the tread-pattern (pitch)
frequency of tyre noise, speed over pitch length, as in the tyre/road noise literature (Sandberg and Ejsmont, Tyre/Road
Noise Reference Book; cited from memory, not checked against the book here). A game that sends slip already divided by
the tyre's peak (Forza) is turned back into a speed with the synth's nominal peaks (slip ratio 0.15, angle 0.12 rad), so
its carriers are approximate. The carrier is moved by octaves into 113 to 226 Hz on the low band (the octave around the
160 Hz resonance) and plays an octave higher on the high band; under 20 Hz (hardly any sliding speed) or with no speed
known, the resonance itself (160 and 320 Hz) plays.

Mounting: clamp each controller firmly to the chair's frame tube with a layer of rubber or cloth between, so nothing
rattles or buzzes loose. A controller that only lies on the seat loses most of its force.
