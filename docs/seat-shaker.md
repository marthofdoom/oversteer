# Seat shaker

A game controller with rumble (Linux FF_RUMBLE, any non-wheel pad) on or under the seat plays the engine and the tyres'
traction from telemetry. FFB tab, "Seat shaker" list (also the web page's Countersteer tab): switch (profile key
`seat_shaker`, off by default), controller (`seat_shaker_device`, name; empty: the first rumble device without
FF_CONSTANT/FF_SPRING), engine and traction level in % (`seat_shaker_engine`, `seat_shaker_traction`). It needs no wheel: the choice is also kept app-wide in `seat_shaker.ini` in the config folder, which a profile without the keys falls back to.
The pad list reads /sys/class/input/eventN/device/capabilities/ff (no device node is opened until a pad is chosen).

Output: `seat_shaker_output` is `controller` (default) or `audio`; `seat_shaker_audio_device` is a sound sink name (empty: the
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
