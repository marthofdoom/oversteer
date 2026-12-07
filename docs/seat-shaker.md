# Seat shaker

A game controller with rumble (Linux FF_RUMBLE, any non-wheel pad) on or under the seat plays the engine and the tyres'
traction from telemetry. FFB tab, "Seat shaker" list (also the web page's Countersteer tab): switch (profile key
`seat_shaker`, off by default), controller (`seat_shaker_device`, name; empty: the first rumble device without
FF_CONSTANT/FF_SPRING), engine and traction level in % (`seat_shaker_engine`, `seat_shaker_traction`). It needs no wheel: the choice is also kept app-wide in `seat_shaker.ini` in the config folder, which a profile without the keys falls back to.
The pad list reads /sys/class/input/eventN/device/capabilities/ff (no device node is opened until a pad is chosen).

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
