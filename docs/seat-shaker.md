# Seat shaker

A game controller with rumble (Linux FF_RUMBLE, any non-wheel pad) on or under the seat plays the engine and the tyres'
traction from telemetry. FFB tab, "Seat shaker" list (also the web page's Countersteer tab): switch (profile key
`seat_shaker`, off by default), controller (`seat_shaker_device`, name; empty: the first rumble device without
FF_CONSTANT/FF_SPRING), engine and traction level in % (`seat_shaker_engine`, `seat_shaker_traction`). It needs no wheel: the choice is also kept app-wide in `seat_shaker.ini` in the config folder, which a profile without the keys falls back to.
The pad list reads /sys/class/input/eventN/device/capabilities/ff (no device node is opened until a pad is chosen).

## The recommended setup: one ERM controller and one LRA controller, both under the seat, calibrated

Controllers carry two kinds of vibration actuator, and one of each covers what a seat shaker has to play:

- **ERM** (eccentric rotating mass, the classic rumble motor; two per pad, a heavy "strong" and a light "weak" one):
  strong and low, but speed and strength are one thing and it needs tens of ms to spin up. Played through the kernel's
  FF_RUMBLE, so any rumble pad is one.
- **LRA** (linear resonant actuator / voice coil, "HD rumble"): frequency and amplitude are set apart and it answers
  within a period, but it is weak at the bottom. It needs a protocol of its own; the one implemented is the Switch
  Pro Controller's, over USB.

How it works: the synth makes one signal from telemetry; a crossover gives the low part to the ERM pad and the part
above to the LRA controller (below, "Recommended controllers"); each controller's own motion sensor then measures
what its actuators really deliver on this chair, and the calibration turns that into one response curve for the whole
rig, so the same amplitude is the same vibration (mg at the seat) whichever actuator plays it. The measuring goes by
the KIND of actuator; the device is data (`seat_shaker_cal.DEVICES`: kind, protocol, the sensor's fallback
resolution, whether we measured that model).

The three steps, all from the window's Calibrate button (`scripts/seat-shaker-calibrate.py`), chair empty:

| Step | Time | What it measures | Stored |
| --- | --- | --- | --- |
| Check (`--check`) | 35 s | Both sensors' rate, noise and gravity; each ERM motor and the LRA's tones in steps up to what a drive plays, each reading with its SNR: an actuator passes with one step at 10 x its sensor's noise or more; that the LRA controller keeps reporting, no sensor overruns, silence after every step; hiding and lights | nothing (a time stamp: a calibration needs a pass within ten minutes) |
| Replay (`--replay`, the script only) | 80 s | A strength ladder up to what a drive plays, then 120 s of a recorded drive through the shaker's own process with the app's settings: per second what was commanded and what each sensor measured, and whether each gear change, lock, spin and slide shows at the seat | nothing (the raw samples and the commanded stream, npz) |
| Interaction (`--interact`) | about 3 min | How the rig's actuators add (amplitudes, powers, or cancel) and beat; each controller's delay from command to motion, from rest and with the motor already turning; whether the ERM's light motor fills in under an LRA tone; whether a kick-start helps each ERM motor. Every condition three times in a random order | the summing laws, the delay, the fill result, the kick per motor; the raw samples beside the log |
| Calibration | minutes | Each ERM motor's first turn, 100 mg start and response curve, its speeds; the LRA's response per frequency and its linear limit; the transfer between the two; a crossover | all of it, per unit |

What the synth takes from the interaction pass (`seat_shaker_cal.interaction_use`; without one, or where a result was
not clear, it plays as before):
- **The summing law.** Where a guard holds one ERM motor and the other makes it up (`share_load`), and where what is
  still missing goes to the LRA (`_missing`), the amounts are worked out by the measured law: exponent 2 (powers add,
  unrelated vibrations) or 1 (amplitudes add). Amplitudes are taken only where every repeat is at least three
  quarters of the way from the power sum to the plain sum (`clearly_amplitude`): motors at unrelated speeds add as
  powers, and it takes more than a burst on one sensor to say otherwise. 'Less', 'cancel' and 'unclear' are what one
  place on the chair saw, not a law: they leave the power sum.
- **No start held back.** The Switch is never delayed to match a pad's slower start (the old `OnsetHold` is gone): a start is within the
  perceptual window (about 25-50 ms) best effort, so the synth's attack is 4 ms (`ATTACK_S`), an event's first pulse is always on, RBR's
  segment window does not hold a rise back (`_Segments.FAST_CONFIRM`), and the pad keeps its kick. `--engine-check` ends with two pad-onset steps
  (from rest, and while turning at the engine's level) and prints ms to 10 % and 63 % of the step read on the phone.
  Engine law (2026-12-09): ONE engine order per car (`EngineLaw.order_for`, the cache kept across the Switch's closes and reopens), chosen only once the car's range is
  KNOWN (the game's `max_rpm`, latched: ACR sends it in about half its packets; or a learnt limiter), never from the highest rpm seen so far (that made two replays of one
  RBR drive choose 1.0 and 0.75 by where each started); until then order 1, then the pitch moves to it over about 1 s (only a car's very first update, when it already has its range, snaps; a range that becomes known later is reached by the move). The true
  firing order unless a lower real order (k / 2 per revolution) plays at least `ORDER_GAIN` (10 points) more of the rpm range 1:1 across pad and Switch together
  (`identity_span`), the highest within that of the best; logged per car. `--engine-orders` prints the choice. The order sets PITCH only: the pad's wave plays the true
  firing frequency up to `PAD_PITCH_KNEE` (90 Hz) and over it the order compresses it to land the redline on `PAD_PITCH_TOP` (inside the pad's low path: `pad_pitch`), and the
  pad's LEVEL is the felt law's (`HdMapper.pad_engine_gain`: the crossover's low share at the TRUE firing frequency, or sqrt(1 - reach^2) where the Switch cannot reach the level at
  its tone, over the low path's weight at the wave's frequency): the same at every rpm whatever the order, and what the Switch cannot reach stays with the pad. The Switch plays
  sqrt(target^2 - delivered^2) (the pad's delivered amplitude from the magnitude it was sent: `delivered_amplitude`, `HdMapper.pad_ratio`), within its reach; a pad under its floor
  leaves it the whole share. The Switch's tone is the order's frequency in the band (1:1 between 1.1 x lo and hi / 1.1, exponential slope-1 knees), the band cut per frequency by
  the right actuator's reach. Events play on each actuator's high channel, the engine on its low channel (low + high <= `AMP_CEILING` on every path, `take_load` too). A weak
  event takes the room it needs (at most `WEAK_YIELD`, 15 % of the engine; its carrier, whose felt floor the engine's tone can keep outside that, more: room for its floor plus `CARRIER_FELT` of the event's felt level over it, at most `CARRIER_YIELD`, 40 %) at once on the pass its event starts, then by at most `WEAK_STEP` (0.05) a packet in either direction, a rise by the event's own rise where that is more (no step of the engine in mid-event or at its end); where the room cannot hold the 320 Hz amplitude its level takes (that band's felt floor is high; a 320 Hz the room clips under its floor is not played) it plays a carrier at the measured best-felt low-band frequency, chosen at the event's onset and held for the event, at least `CARRIER_APART` (1/4 octave) from the engine's tone (it glides, at most 1/24 octave per packet, only when the engine's tone comes within that, keeping to its side). A channel plays one tone: the 320 Hz dies away to the carrier (5 packets; with the 320 Hz floor at 0.5 an amplitude under it is cut at once, so the swap is in effect one packet, equal in felt level; where it is already cut the carrier starts whole), the right waiting for the left to be half way; an ended event's tone dies away at 0.05 a packet; a strong one takes over by its strength, the engine keeping `ENGINE_KEEP` of its amplitude as a felt floor (also where its own want falls faster than the yield releases), giving
  way over `EVENT_ATTACK_S` while the event plays from its first pass (whole: the FLOOR..2 x FLOOR ramp is for a strength that crosses the floor mid-event); there is no side fade.
- **The limiter** is felt: a game's limit (or, where none is known, the rpm pinned within 0.5 % of the highest seen with the throttle over 0.9 for 0.15 s) cuts the SENT amplitude
  to `LIMIT_GATE` for 45 % of each 11 Hz cycle: on both Switch actuators' engine channel after the felt mapping and the soft cap (`parts['limit_gate']`), and on the pad's strong-motor magnitude by the ENGINE's share of its drive only (`Synth.pad_engine_share`: wheelspin and slides play through the cut), never in
  the 40 ms power smoother. The pinned-rpm detection runs only where no limit is known. Checked on ACR 260 to 265 s (both actuators 0.67 to 0.10) and RBR 146.5 s (0.94 to 0.14).
- **ABS** for a game that sends no `abs_active` (FH6 and RBR; ACR sends it): derived (`Synth._abs_derived`) from the brake over 0.5, the speed over 3 m/s and the braked wheels' slip
  reversing its direction four times within 0.5 s around the peak (a packet rate of 60 folds a 15 to 25 Hz cycle: sign and size flip packet to packet), held 0.15 s; the `abs` part
  plays at the lock cycle's rate where one is measured, else at its own 14 Hz. Forza games only (`startswith('forza')`; ACR sends the flag, RBR's rally cars have none); the foot brake only; reversals counted per wheel; the braked slip never over `ABS_CEIL` (2.5 units) in the window.
- **The fill.** Where the ERM's weak motor was measured to add level under an LRA tone without taking the tone over
  (the seat gets 1.1 x or more beyond the spread, the tone's own size within 15 %, the strongest line still the
  LRA's in every repeat), it may make up what the LRA's protection takes off its low band (`hand_back` -> `_fill`),
  only while it already turns. A voice coil behind FF_RUMBLE (`kind` 'lra') takes such a share without the test of
  the motor's speed: it has no rotor.
- **The kick-start.** Per ERM motor, where the pass found one worth it (`kick_verdict`), a start from off is played
  at the kick's magnitude for its time (`Kick`, 20 to 60 ms), then as asked. It is in the magnitude before the duty
  guards, so they count it. A motor that turns is never kicked, and a start counts only after the motor was off
  for its measured fall time (`fall_37`, else 150 ms): a dropout shorter than that leaves the rotor turning.

What each kind needs from a device for this to work:
- **ERM:** FF_RUMBLE on its event node, and a motion-sensor node of the same device (an accelerometer the kernel
  exposes as an input device with INPUT_PROP_ACCELEROMETER). The sensor's scale is taken from the node, else from
  the device table, else guessed, and corrected by gravity at rest (within 0.7 to 1.4). A pad without a motion
  sensor still plays, uncalibrated (shipped starts), or is measured by the other controller's sensor where there is
  one. The weak motor usually turns faster than a sensor's Nyquist frequency: its level is measured, its speed is not.
- **LRA:** a way to play a tone of a chosen frequency and amplitude (so far only the Switch protocol: hidraw, relayed
  by the daemon at the driver's 20 ms pace), and its motion sensor. A device whose driver offers only FF_RUMBLE for
  its voice coils (a DualSense: in the table as an LRA behind FF_RUMBLE) is played, measured and calibrated the way
  a pad is: it works, without its pitch; only the rotor-speed test of `hand_back` is left out for it.

**Verified on hardware: only a DualShock 4 (054c:05c4) with a Switch Pro Controller (057e:2009), both on USB, on one
chair.** Not verified: any other ERM pad (Xbox, DualShock 4 v2, DualSense as rumble), Bluetooth for either (the
Switch's HD rumble is refused there), a pad without a motion sensor in a calibrated rig, two pads of one kind. The
check, the interaction pass and this round's pacing, curve and rebind changes are tested on a simulated chair and have
not yet run on the hardware; the figures they print on the first run are the evidence.

Outputs are a set, any number at once (`seat_shaker_outputs`, a JSON list of ids: `pad:NAME` a rumble controller by
name, `pad:` the first one, `audio`, `hd` the Switch Pro Controller's HD rumble; profile key with the app-wide fallback).
The window and the web page show one checkbox per output found on the machine (and per chosen one that is not connected).
Every chosen output gets the same synth through its own mapping and is opened, retried (every 2 s) and lost on its own:
one unplugged does not stop the others. No device node is opened twice (a pad another output plays is skipped; the Switch
controller is listed once, as HD). The older single choice still loads: a profile or `seat_shaker.ini` with only
`seat_shaker_output` / `seat_shaker_device` reads as that one output, and those two keys keep following the first
chosen output for an older version.

Each output has a status light, in the window beside its checkbox and on the web page: **green** where its device is
detected and open (playing), **amber** where it is detected but not open (not ticked, the shaker off, not opened yet, or a
failed open: the tooltip says why, e.g. permission denied or busy), **grey** where it is not detected (unplugged). Detection
is sysfs only and runs whether or not the shaker is on: a rumble pad by `capabilities/ff`, the Switch controller by its
hidraw uevent (057e:2009), the audio output by a sound card in /sys/class/sound (a per-sink check would need the sound
server; an open output is detected by definition). Open state comes from the shaker process: it reports each chosen output's
`(open, why)` over the existing socket (`OutputReporter`, non-blocking, only when the state changes); only the newest unsent state is kept, retried every 0.5 s where nobody reads, and a Test answer is never queued behind them; the parent keeps the last
report (`ShakerProcess.output_states`, read without waiting). The window polls every 1.5 s on the GLib main loop (it also
refills the list when an output appears or goes, keeping a vanished row listed 10 s with a grey light so a flapping cable does not rebuild it; one sysfs scan serves the list and the lights), the web page reads the same lights from its 2 s refresh (`lights` in the
`seat_shaker_outputs` setting). No device node is opened for it.

Older single output: `seat_shaker_output` is `controller` (default), `audio` or `hd`; `seat_shaker_audio_device` is a sound sink name (empty: the
system default; the window lists the sinks with Gst.DeviceMonitor, Audio/Sink). Both are profile keys with the app-wide
fallback. Nothing plays unless the switch is on and Audio is chosen.

Layers (the boundary is Synth -> waveform, so an audio shaker or the Switch Pro's HD rumble can be added as outputs):
1. `oversteer/seat_shaker.py`, pure: `Synth.update(sample)`, `Synth.render(n)` (1 kHz; any rate). Engine at
   rpm / 60 x cylinders / 2 (cylinders from the game, else 4) with its 2nd harmonic, amplitude from the torque (sent or
   throttle on a torque curve), idle lope, rev-limiter cut, gear-change clunk and surge (below). Traction in units of each tyre's peak:
   wheelspin (driven wheels: the game's own tyre_slip_ratio (ACR; wheel_rot x a radius learnt from free rolling only where it is not sent), Forza slip_ratio,
   RBR wheels_speed against speed), lock-up, ABS flag pulses, sliding (slip angle), Forza's surface rumble.
   `ErmMapper`: a Linkwitz-Riley split at 80 Hz, low -> the strong motor, high -> the weak, with hysteresis at the floor; ERM_START lifts values over the motor's stall.
2. `oversteer/seat_shaker_process.py`: the process ('countersteer-shaker', spawned only while on, parent-death safe),
   fed non-blocking by the listener (`Telemetry.shaker.offer`, drop on a full socket), one FF_RUMBLE effect updated in
   place at most every 10 ms and only when a magnitude changed; silence after 0.5 s without a sample.

`scripts/seat-shaker-check.py CAPTURE ...` runs the synth over recordings (no device): the engine's frequency range, how
much of the time each motor is on, and where traction fires (launch, braking, cruise), then the shifts (the gears' learnt
ratios, the class counts, the amplitudes, how many shifts rang; `--shifts` lists each), and per event kind (engine, thump, spin, lock, slide) the median and p95 of the pad's and the Switch's commanded levels and, in felt units (mm/s at the seat: the calibration's mg at the output's playing frequency over 2 pi f above 16 Hz), what each output and both together play, each traction kind's median against the engine's. The protection simulation runs at the calibrated crossover (the one in effect), not the shipped 80 Hz. Log
`~/.cache/seat-shaker-check/latest.log`.

## The pad's own events: spin, lock and slide

A DualShock plays the three apart on its own motors, beside the Switch controller or alone. Beside the Switch, the Switch keeps
its tread-frequency shares of spin and lock (hundreds of Hz: the pad's low share of them is nearly nothing) and the pad's events
come in addition. Each event's level is its onset (`onset` of its slip in units of the tyre's peak: 0 at the peak, 0.86 at 1.5
units, 0.33 at 1.1) times `power_amplitude` of the power its tyres dissipate: the sum over the wheels past their peak of friction
force x slip speed (W). One law gives the amplitude of a power (the vibration's power follows the source's, so the amplitude goes
with the square root); one physical anchor sets the level against the engine: slip power equal to the car's rated engine power
plays as the engine at full load does (`ENGINE_FULL`, 0.41, from the same expression `_engine` plays, not `ENGINE_PEAK`), in felt
units. Outputs are levelled in felt units, not acceleration: seated, equal acceleration feels the less the higher the frequency
(above about 16 Hz the sensation follows velocity a / 2 pi f; ISO 2631-1's Wk weighting falls about 1/f there; Morioka and
Griffin 2006), so a pad's strong motor (about 33 Hz, `PAD_EVENT_HZ`) and the Switch (events around 160 Hz, `SWITCH_EVENT_HZ`; the
engine at its own firing frequency, `engine_play_hz`) are only comparable in mm/s at the seat (`felt_weight`, `seat_felt`,
`felt_ratio`). Each output plays an event at the amplitude that feels as much as the engine does at that power: the pad's
amplitude is the law's x `felt_ratio(engine Hz, 33)`, the Switch's plain parts' x `felt_ratio(engine Hz, 160)`. The anchor is the
engine at its rated power, not its power now (the engine part's own load shape, an idle floor and an rpm share, is not a square
root of the power). The pad cannot play under its motor's start, so its events sit at the start's level (about 0.8 mm/s) until
the power asks for more; a spin whose power is small plays its weak-motor cue only. The force, per game (`docs/telemetry-channels.md`): ACR sends
`tyre_fx` and `tyre_fy` per wheel, used as sent (past the peak |F| / Fz has a median of 0.79); RBR and FH6 send none: Newton's
total, mass x |accel| (`accel[0]` longitudinal for spin and lock, `accel[1]` lateral for a slide), shared by load over the wheels that carry
that force (all four for a slide and a foot-brake lock, the rears for a handbrake alone, the driven for spin) and summed over those past their peak; a frame with neither: `MU_PAST_PEAK` x the load. Mass: the car table's `mass_kg` (ACR, RBR; looked up on every
path), FH6 the mass `ffb_forza.MassLearner` derives from `power`, `rpm` and `pos` (seeded with the car's stored mass, `ffb_carprops`, where there is one), else 1400 kg. Load: ACR and RBR `tyre_load`;
FH6 none: the weight over four. Slip speed: spin and lock, the slip ratio's units x `PEAK_RATIO` x the ground speed (ACR
`tyre_slip_ratio`, FH6 `slip_ratio`, RBR's wheel turning); slide, v sin of the slip angle's units x `PEAK_ANGLE` (ACR
`tyre_slip_angle` and FH6 `slip_angle` per wheel; RBR derives the worse axle's only, taken at its force, `AXLE_SHARE`). FH6's slip
is normalised (1 = the peak): the units are read as they are and converted with ACR's raw peaks, an assumption. Rated power: FH6
`power` (else `torque` x rpm), the highest seen and no less than 150 kW until the throttle has been held over 0.9; ACR and RBR the
car table's torque curve (max torque x angular speed), else 150 kW. A spin never dissipates more than `ETA` x max(the engine's power now, 0.1 x rated). Without a ground speed the old logarithm of the slip plays (`pad_level`, `PAD_TOP`). The Switch's spin, lock and slide parts
use the Switch's amplitude (the ramp from the peak to 2.5 units, the waveform factors 1 / 0.8 / 0.7). The engine's own part is
unchanged. The weak motor's rule (0 or 0.75..1.0, `WeakDrive` from level 0.35) is driven by the spin's onset alone
(`Synth.cue['spin']`), not its power-scaled strength, so a spin keeps its cue.
Only the strongest plays (`Synth._lead`, 1.2 x hysteresis), and while it plays the plain spin, lock and
slide parts leave the pad (`pad_gate`; the Switch keeps them), so nothing beats against it. The rhythm is the car's, from
telemetry:
- **Wheelspin** (strong + weak motor): the level follows the driven wheels' slip itself (wheel surface speed minus real speed;
  ACR `tyre_slip_ratio`, Forza `slip_ratio`, RBR's wheel turning), so the glimpses of grip, where the slip drops as the tyre hooks
  up, and the re-spins after are the motor's. The weak motor is only reliable in its top quarter: from a spin level of 0.35
  (1.1 units) it is driven at 0.75, rising to 1.0, off again under 0.25 (`WeakDrive`), whatever the output's strength.
- **Lock** (strong motor): the level follows the locked wheel's slip itself (the lock units, as the spin's cadence does). The
  measured lock cycle (`motion['lock_rate']`, 4 to 25 Hz) is too fast for an ERM to render: the Switch keeps it.
- **Slide** (strong motor): the sliding axle's load hop (stick-slip) dips the level by up to `HOP_DEPTH` where the axle is
  unloaded: the leading axle's two wheels' `tyre_load` (ACR, RBR), else `susp_vel`, `susp`, `susp_norm`, band-passed 0.5 to
  3 Hz (`HOP_BAND`), over the band's rms with a floor in physical units (`HOP_FLOOR`, from the slides' own p5 in the captures: a
  flat trace is not modulated). Steady where a game sends none.

The weak motor is 0 or 0.75..1.0 on every route: other content on it (a pad alone's engine high band) is mapped through the
motor's own start and curve once and dropped where that is under 0.75 (not felt), the sharing between a pad's motors starts it only at 0.75
(`weak_curve`), and a hold by its guard that would leave it under that is 0 (`share_load(weak_min=)`, so the guard accounts what is
really sent) and the load goes to the strong motor and the Switch. The weak guard (`DutyGuard(minimum=)`) stays off once dropped until
its heat is back under the limit x 0.9, so a motor asked for all the time cycles on and off, never between. The strength slider
scales a spin's weak drive within 0.75..1.0 (0: off). The pad alone (route 'full') uses the same path (`pad_feed`, `full_gains`); its
engine's high band is on the weak motor at 0.75 or more, so with a pad alone the weak guard cycles often in a long drive.

## The Switch's engine: a tone of its own, at the felt level, on the right actuator

The seated engine check (2026-12-09, 4 cylinders, the generic torque curve) showed the problem: the pad plays the engine from idle to about 4900 rpm at 18 to
29 mg; the Switch took over at the 137 Hz crossover with the engine at its true firing frequency (140 to 270 Hz), where its actuators are weak (9 to 37 mg; one
tone at 186 Hz 130 mg) and, felt as velocity a / 2 pi f, the top end was 5 to 10 times weaker than the rest ("the Switch drops out over 6200 rpm"). The engine on
the Switch is therefore a tone of its own, in the band where the actuators work, at the level that FEELS like the engine does on the pad
(`seat_shaker_engine.EngineLaw`, played by `HdMapper.bands_split`; used where the stored calibration has a per-side sweep with a usable band, else the old
chain, said once in the log). Per game, which channel drives it (`docs/telemetry-channels.md`): the engine's rpm and `throttle` everywhere; `max_rpm` (ACR, FH6;
RBR sends none: the limiter is learnt from the cuts, as before) and `idle_rpm` (FH6, DiRT; ACR and RBR: learnt from the settled idle) set the pitch's range;
`cylinders` (FH6; else 4) the firing frequency; `torque` and `power` (FH6 only) the load and the rated power, the car table's curve (ACR, RBR) or the generic
shape the load where none is sent.

**Pitch.** The band is `TARGET_BAND` (127 to 195 Hz: about 1.45 times the pitch, readable as low, mid and high; the resonance is brought down to match with the
inverse-response amplitude, not the engine confined to the strongest zone) cut at the highest frequency where the right actuator alone, at its amplitude ceiling (the
stored limit or `AMP_CEILING`), still reaches `BAND_REACH` (0.9) of `BAND_FELT` (1.1 mm/s, the felt level of the engine at full load) times the Switch's crossover
share at that rpm (`reach_band`: along the band from the onset to a nominal redline, so the low end, where a pad carries the engine, needs little, and the top the whole
level). The response is the seated sweep's: the rows the phone read at the tone's own frequency, and the rows over its Nyquist (about 207 Hz) that continue them
(`cal.hd_responses`: fits at the true frequency, repeatable to 0 to 3 % and continuous across it in the 2026-12 tests; an alias row joins while its log-log slope to the row
before is at most `ALIAS_SLOPE_TOL` (1.5) times the steepest between true rows and it is within `ALIAS_REACH` (1.5) of the last true row; the log says so, with their
frequencies, because their level is less certain). Where the data cannot support the top the band stops at the last supported frequency and the log says so. On the
2026-12-09 seated calibration it is 127 to 193 Hz at the 137 Hz crossover (190 to 195 Hz is where the response has fallen off its 178 Hz peak). The played frequency is a power
law of the firing frequency f from the Switch's onset to the redline's, `hz = lo x (f / f_on) ^ p` with `p = ln(hi / lo) / ln(f_top / f_on)`, held to [lo, hi]: the onset
(`onset_hz`) is where the LR4 crossover gives the Switch the share `ONSET_SHARE` (0.1; 79 Hz at 137 Hz), the idle where the Switch plays alone. It is monotonic and continuous
in rpm, and every interval of rpm keeps its musical interval raised to p, so the revs stay readable (here p is about 0.33: 136 Hz at 2900 rpm to 188 Hz at 7900, 1.38 times).
The band and the onset follow the crossover as it glides (`EngineLaw.set_split`, from 2 % of change). The pad keeps its own low-rpm pitch; above the crossover the Switch
takes over by the crossover's amplitude shares (the 4th-order Linkwitz-Riley split at the physical firing frequency), a cross-fade in amplitude, with no jump at the handover.

**Level.** The engine part (`engine_part`: idle floor, rpm share and load, the load being the throttle times the torque curve, the game's torque where sent) is the
intended level x. The same vibration on every output: `1 + slope x` feel thresholds (the rig's line, `feel_slope` of the pad: what the pad plays below its knee) at about
`PAD_EVENT_HZ` (33 Hz), in felt units; a tone at f needs f / 33 times the acceleration (`felt_ratio`), so the body's mg is `feel_mg x (1 + slope x) x f / 33`, and
the amplitude is that over the seated response at f (mg per unit of amplitude, interpolated in log-log) of the way it is played, soft-capped at its limit (the line
up to 0.8 of the limit, then a tanh that arrives at it, `soft_cap`). Where the band cannot reach the target it is capped and counted (`EngineLaw.held`, said once in
the log) and nothing else changes. The pad is untouched, so the idle and the pad's balance stay as they were: the Switch's level is stated against the pad's.
The shares in the crossover region add as powers (two transducers at two pitches), so they overlap to about 1.2 x of either alone at 4400 to 5400 rpm (the floor of 1
threshold is not scaled by the share); not corrected.

**Split.** The engine plays on the RIGHT actuator, and on the left too, the same tone tuple, while no traction or road event takes the left's low band. Whether both
or the right alone gives more at the body is read from the sweep per frequency (`mode_at`): on the 2026-12-09 data both is at least the right alone at every
frequency (right/both 0.77 at 178 Hz, 0.93 at 160), so both play; where the two partly cancelled the right alone would play. A strong event (`STRONG` and
over, or a tread carrier: the events that take the low band, and beside a pad only where it is the louder there, as before) takes the LEFT's low band at the amplitude that gives
what both actuators gave (the `both` response over the `left` one at its tone), within the left's limit, and its high band is on BOTH actuators (the engine has none there):
the event's felt level is the old chain's. The engine moves to the right alone and makes up the loss by the right response, within `hd_limits(item, side='right')`, over
`SIDE_FADE_S` (50 ms): the left's engine goes down, the tone changes in a gap in the middle of the fade (`SIDE_GAP`), the event comes up: no step between two audible tones.
Where the left cannot make up the event (the left alone is about 0.43 of both at 160 Hz, so a strong event over about 0.43 of the left's ceiling cannot: on the 2026-12-09
data every strong event) the event takes both low bands and the engine is muted on both, as before the law. The engine returns to the left `SIDE_HOLD_S` after the event is over (a pulsing one keeps it away). A weak event (the high band
only) plays on both actuators' high band and leaves the engine on both. With the law each actuator has its own `DutyGuard` (`HD_SIDE_DUTY`, a mean square of 0.5, the borrowed 50 %
duty figure of vibration motors: nothing is published for these actuators and this is a choice; the old chain has none, as before): a side is held under its guard's
ceiling first, what a pad's guard could not make up (`take_load`) goes on the right and is held again, and each guard accounts what was really sent (after the sag
watch's backing off and the onset hold). The Switch's watch reads the two sides merged (`seat_shaker_process.merge_sides`). The events' level is anchored at the constant
reference the engine law levels the Switch's engine in (`seat_shaker.EVENT_ANCHOR_HZ` = `PAD_EVENT_HZ`, felt units at 33 Hz at every rpm); anchored at the engine's own playing
frequency (None) an event grew relatively weaker the higher the rpm, as the law plays the engine at one felt level at all of them.

The Switch's engine is capped at `ENGINE_SHARE` (0.5) of what the Switch can deliver at its played pitch, in felt units: `seat_shaker_engine.compress`
maps the engine's whole range, by a logarithm with a slope of 1 at silence, so that its level at full load (`ENGINE_FULL`) arrives at the share
(`EngineLaw.amplitude`), so an event always has room above the engine and the engine's load keeps showing (no flat clip: the old soft cap sat
at the share for 99.8 % of the passes). This replaces ENGINE_BALANCE. `reach` is scaled by the share too, so the pad carries what the Switch
no longer plays. Measured on the Switch alone at full throttle (mm/s, no cap against the share): 0.70 against 0.27 at 3500 rpm, 1.12 against
0.56 at 5000, 0.89 against 0.34 at 7000 (about -60 %, -50 %, -62 %); from throttle 0.2 to 1.0 the engine rises 0.24 to 0.27, 0.43 to 0.56,
0.30 to 0.34 (without the cap 0.58 to 0.70, 0.71 to 1.12, 0.78 to 0.89). The way the engine is played (both, right or left alone: `mode_at`) has
a hysteresis (`MODE_HOLD`) and its changes are a crossfade over `MODE_FADE_S` (50 ms) of the sides' wants.

A gear change's clunk is an event on the Switch (the high channel, at the event tone, both actuators), not a part of the engine's
tone; on the pad it keeps its own kick. Its size is the driveline's shunt the telemetry shows `SHUNT_S` (0.06 s) after the change:
the longitudinal acceleration's step from before the change plus `JERK_W` x its jerk, against the car's median (before it is known,
`SHUNT_REF`); a smooth shift is small (`CLUNK_MIN`), a hard one big (`CLUNK_MAX`); the pulse's level is its size over CLUNK_MAX's to the power `CLUNK_CURVE` (seat_shaker_hd), coming in and going out through FLOOR to 2 x FLOOR. Where a game sends no `accel` (WRC, DiRT in the
captures), the fixed small clunk (`CLUNK_FIXED`) plays at the change. A strong event and the clunk always play at the best-response tone (`_event_hz`, 179.6 Hz); where the engine's tone is
within `CARRIER_APART` (a quarter octave) of it, the engine yields further on that actuator, in proportion to the closeness
(`_event_near`, smoothstep), down to the usual ENGINE_KEEP floor: during a strong event the engine is a background. Weak events and
carriers keep the separation rule (their carrier stays a quarter octave off the engine and glides there, `CARRIER_GLIDE`).
On the pad a traction event displaces the engine in the strong motor's drive the same way (`seat_shaker.pad_feed`: the engine's low
part is scaled by `1 - (1 - PAD_ENGINE_KEEP) x smoothstep(event amplitude)`, followed over `PAD_DISPLACE_S`); with no event the
engine is untouched. `--engine-share X` on `--replay` overrides ENGINE_SHARE for an A/B seated (0 or less: no cap).

**Where it is checked.** `scripts/seat-shaker-check.py --engine-sweep` (a synthetic engine) and `--engine-bands CAPTURE` (the engine's mm/s at the body per rpm band
of a drive, pad and Switch, before and after, at the calibrated crossover; the Switch by the seated sweep, not a phone reading), and `scripts/seat-shaker-calibrate.py
--engine-check`, which plays the new chain as 'both' (and 'right', the engine as it is with an event on the left) so it can be read seated on the phone;
`--engine-legacy` plays the old one.

### The torque curve

The load of the engine part is the throttle times the engine's torque curve, relative to its peak, so the part of the power band with the most torque is the strongest.
Per engine (`Synth._torque_shape`, keyed by car, cylinders and the rated power in 25 % steps, `power_key`: an engine swap in FH6 starts a new curve, a weaker one too: a whole `POWER_WINDOW_S` (45 s) of full throttle that never came within 25 % of the rating lowers it; kept across cars in the
process), by source:

- FH6 sends `torque`: used directly (load = torque / the highest seen) and learnt as the highest torque at over 0.9 throttle per 250 rpm (`TorqueShape.add_torque`).
- ACR, RBR: the car table's `torque_curve` where the car is in it.
- else learnt from the acceleration (`TorqueShape.add_accel`), ACR and RBR send no torque: DISABLED (`ACCEL_LEARN` False) because it was no better than the generic shape (below) until it beats it. Per sample, at full throttle, the brake and clutch off, a gear that has not changed for
  0.4 s either side, no wheelspin and a speed over 4 m/s, y = a v / w (the longitudinal acceleration, the speed, the engine's angular speed) is the engine's torque (times a
  constant: the gear ratio and the wheel radius drop out) less a drag: y = s G(rpm) + u(rpm) - d0 v / w - d2 v^3 / w, fitted by ridge least squares with the generic shape G as the
  prior (u penalised by its size and roughness, d0, d2 >= 0), streaming (normal equations, solved every 5 s). The shape is used only where two halves of the drive (alternate
  20 s blocks) agree within 0.10 rms over at least 8 bins that each have 15 samples, and only over the bins driven (a ratio to the generic shape, back to 1 over 1000 rpm beyond them).
- the generic shape (0.55 at the ends rising to 1 in the middle of the range) is the fallback of all.

How well the learnt shape matches (`scripts/seat-shaker-torque.py`, on copies of the FH6 captures 20261105-204107 and -202640 against the game's own torque channel, and an ACR
Fabia capture against the car table): rms of the two shapes over their peaks, over the reference's bins (250 rpm), per car; the learnt shape is the acceleration's alone.

| car | bins (covered) | halves agree | rms learnt | rms generic |
|---|---|---|---|---|
| FH6 2430 | 30 (0) | - (not used) | 0.063 | 0.063 |
| FH6 2470 (204107) | 30 (23) | 0.024 | 0.182 | 0.183 |
| FH6 323 | 29 (13) | 0.022 | 0.166 | 0.166 |
| FH6 3629 | 38 (22) | 0.002 | 0.123 | 0.123 |
| FH6 3670 | 23 (0) | - (not used) | 0.078 | 0.078 |
| FH6 3827 | 85 (0) | - (not used) | 0.394 | 0.394 |
| FH6 3852 | 36 (28) | 0.019 | 0.133 | 0.147 |
| FH6 615 | 36 (0) | - (not used) | 0.168 | 0.168 |
| FH6 2470 (202640) | 26 (17) | 0.020 | 0.162 | 0.165 |
| FH6 3859 | 26 (15) | 0.044 | 0.165 | 0.149 |
| ACR Fabia RS Rally2 (car table) | 32 (11) | 0.018 | 0.204 | 0.202 |

The median over the 11 cars is 0.165 for both: **the acceleration does not teach the shape better than the generic one**. What it measures is real (the relation
a v / w = T eta / m - drag v / w holds within about 40 % per sample, and the drag terms are what let the gears agree) but a car's pull is limited by shifts, wheelspin, slope
and a turbo's spool as much as by its torque, the ridge prior (needed: with a weak one the fit wanders where a gear covers a few bins) keeps the result at the prior where
the data is thin, and the generic shape is already within 0.06 to 0.17 of most of these cars' curves. So the learnt shape is a refinement the drive has to confirm (the halves
gate), never a replacement; the cars that matter most for a shape (a car table entry, or FH6's own torque) do not use it.

### The firing pattern hook

`Synth.firing` is the engine's firing intervals over its cycle (`clean_firing`): `Sample.firing` (a list of the crank angles between successive firings, one per cylinder) where a
game or a table provides one, else even (1 / cylinders each). Nothing renders from it yet: the waveform is the even one at the mean firing frequency (rpm / 60 x cylinders / 2).

## Gear changes and throttle reversals

Only what the telemetry shows happened is played (`docs/seat-shaker-physics.md` has the inventory and each part's evidence).
`_Shifts` in `seat_shaker.py` learns each gear's overall ratio per car (rpm over the driven wheels' speed: RBR's wheels_speed,
else the wheels' rotation, else the ground speed with the tyres not slipping; in gear, clutch engaged, median), and sees a
shift as a gear change, through neutral (gear 0, the time kept, the engine unloaded) or direct. What the seat feels at a
shift is the body's longitudinal jolt, but no game's telemetry gives a size that can be had in time and shown to track it, so
every gear change plays the same small clunk (32 Hz, decaying) at the change, when the game's gear channel says it happened.
`scripts/seat-shaker-table.py` checks this per game from recordings (the played estimate against the jolt after its own
window, per capture; `oversteer/seat_shaker_games.py` records the r) and a game's table entry switches a size estimate on
only where that reaches 0.7; none does today. The chassis's own acceleration transient is a later part. The engagement is the rpm
tracking the new gear's input within 4 %, or the clutch, where it was used, back (at most 0.5 s: a slow, 'missed' shift).
The rpm mismatch over the last 50 ms before it is only the class label in the log (clean, flat, missed, over-rev, unblipped
down, rough, engage) and sizes nothing. The driveline surge is the game's own acceleration ringing afterwards: its 1.5 to 7
Hz band must show at least two alternating half-cycles over 3 times its noise of the 0.5 s before; the surge then plays at
the ring's measured frequency, size and decay. It plays only for a game whose windows ring more often than random stretches
of driving do (at least a quarter of them and twice the random rate; the check script prints a shuffle test per game), and
the same ring gates the lash clunk on a throttle reversal (the drive torque changing sign).

## Zones, and the audio output's two channels

Each part has a seat and a pedals weight (`seat_shaker.ZONE_WEIGHTS`, reasons in `docs/seat-shaker-physics.md`); the pad and
HD outputs keep the mono mix (every part at 1). The audio output is stereo: each channel (left, right) is assigned **both**
(the mono mix, the default: nothing changes until set), **seat**, **pedals** or **off**, with its own strength 0 to 100 %
(default 100) applied after the engine and traction levels and before the soft limiter. Profile keys, each with the app-wide
fallback: `seat_shaker_left_zone`, `seat_shaker_right_zone`, `seat_shaker_left_level`, `seat_shaker_right_level`. The FFB tab
and the web page show, under the sound output, a zone dropdown, a strength and a **Test** button per channel, and **Swap**
(zone and strength trade places). Test plays 40 Hz pulses on that channel alone at its strength for 1.5 s (left: two
pulses, right: three) through the shaker process's audio output only: it needs the shaker on with Audio chosen (else it says
so) and never reaches a pad or the Switch HD rumble; it does not need a game, and a test in progress is not restarted by
another press.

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
- A packet every 20 to 25 ms while something plays; silence three times, then nothing. 20 ms is the kernel driver's
  own limit between two output reports over USB (it was 12.5 ms until 2026-12-08: "The controller's pacing and its
  hang" below).
- Silence whatever happens: on stop, exit, SIGTERM, the window's death and unplugging the output sends silence twice;
  and it holds an endless zero FF_RUMBLE effect on the controller's event node, which the kernel stops when the process
  ends in any way (kill -9 too), making the driver send silence itself. Without that node the raw path is not used.

Device response compensation: `HdMapper(compensate=True)` (the shaker process's; never the audio output) maps each
event's level a > 0 to floor(f) + (1 - floor(f)) x a (`feel`; `FEEL_FLOOR['low']` and `['high']`: the amplitude where
that band is first felt on the seat, a few frequencies across its range, interpolated over log frequency), so what the
data says is happening is above the feel threshold. 0 stays 0 (no hum), and so does anything under the device's own
quantum (`amp_step` 0); the engine is lifted at its firing frequency, a traction event once at its carrier before the
octave shares are applied (so the tone entering at the fold still enters at zero), and the amplitudes played are the
ones `set()` checks for silence. Frequencies, timing and relative sizes are the synth's. Routing (below) comes first, the
compensation is per device after it. (The ERM pads' equivalent is `ERM_START`.) The tables are **not measured yet**: 0.5
everywhere is a conservative default. To measure them, with no game or shaker playing, run
`python3 scripts/hd-feel-ladder.py /dev/hidrawN` (the Switch Pro's node: `grep -l 057E /sys/class/hidraw/*/device/uevent`):
it plays, uncompensated, the low band at 40, 80, 160 and 320 Hz, then the high band at 160, 320 and 640 Hz, at amplitudes
0.1 to 1.0, announcing each step, log `~/.cache/hd-feel-ladder/latest.log`; the first step felt per band and frequency
/ 10 is that point's floor.

Traction frequencies (`HdMapper`; the speeds are `Synth.motion`, from the same telemetry channels as the amplitudes).
A carrier is physical only where one frequency is believable, and that is a tyre that rolls: its tread blocks enter the
contact patch at wheel surface speed / tread pitch (the tread-pattern frequency of tyre noise).

| Event | Carrier | Pulse |
| --- | --- | --- |
| Wheelspin | (ground speed + slip speed) / tread pitch: the spinning wheel's surface speed; slip speed = slip ratio x max(speed, 3 m/s) | irregular |
| ABS, part lock | (ground speed - slip speed) / tread pitch: the braked wheel still turns | the wheel's lock-and-release rate measured from the slip passing its peak (4 to 25 Hz, the last cycle); none measured: 17 Hz lock-up, 14 Hz ABS (the synth's) |
| Full lock | resonance: a wheel that stands still has no blocks passing | as above |
| Slide | resonance | irregular, softer |

Why the resonance for a locked wheel and a slide: rubber dragged over the road is excited by the road's texture, and the
macrotexture alone spans wavelengths of 0.5 to 50 mm (ISO 13473-1's definition), so the excitation at speed v covers two
decades, v / 0.05 to v / 0.0005 Hz: noise, not a pitch. A stick-slip frequency would come from the tyre's and the
suspension's own modes, which no game sends. The tread pitch is 30 mm, an assumption (about 64 blocks round a 1.9 m
circumference), not taken from a checked source. A game that sends slip already divided by the tyre's peak (Forza) is
turned back into a speed with the synth's nominal peak (slip ratio 0.15), so its carriers are approximate.

No octave jump: the carrier is moved by octaves into 113 to 226 Hz on the low band (the octave around the 160 Hz
resonance) and plays an octave higher on the high band, each weighted by its place in the two-octave span 113 to 453 Hz:
with x the carrier's place in its octave (0 to 1), min(1, 2 sin^2(pi x / 2)) for the low one and min(1, 2 cos^2(pi x / 2))
for the high one. At the edges the tone that enters (113 Hz) or leaves (453 Hz) is at zero and the 226 Hz one, which only
changes band, is at full, so rising speed is heard as one rising pitch; both are at full near the resonances. Under
20 Hz (hardly any wheel speed) the resonance plays. A weak event (under 0.3) plays on the high band's resonance.

The loop never waits for the controller: a hidraw write is synchronous whatever the open flags (usbhid sends with
`usb_interrupt_msg`, about one endpoint interval, and up to 5 s on a controller that hangs), so a thread of the output
writes, holding only the newest packet. Closing hands it the silence and returns; on the way out of the process it is
given 0.5 s, and if it is stuck the guard is stopped so the driver sends silence itself.

## A chosen controller belongs to the shaker

While a controller is ticked by name its input nodes are held with EVIOCGRAB (the pad's event node; the Switch
controller's buttons and its motion sensors' node): no other program gets its buttons, sticks or motion from
/dev/input (evdev readers, SDL's evdev backend, joydev's /dev/input/js). Nothing is unbound, removed or re-created, so
no program sees a device come or go; the hold ends when the output is unticked or the process ends (the kernel releases
it when the node closes). If another program already holds the grab, the shaker plays on without it. The unnamed
default (`pad:`, the first controller with rumble) does not stay unnamed: while the shaker is on and a rumble pad
other than the Switch Pro is connected, the app stores it as that pad by name (`Gui._name_first_pad`, at load, when the
shaker is switched on and at each Devices refresh; its strength goes with it), so it is held and hidden like any ticked
controller. With no such pad connected it stays `pad:`, nothing is held or hidden, and its line in the outputs says
so. In fallback the Switch controller's motion node is held as well.

That hold is all there is where no proxy daemon runs. Where one does, the controller is hidden outright (next
section), and what follows describes only the fallback. What stays visible in the fallback, and why:
- The device is still listed (its nodes exist); it is only silent. A program can still send rumble to a held pad
  through its own evdev handle: the grab stops what a device sends, not what it is sent.
- Any controller with a raw HID node (PlayStation, Switch, Xbox on Bluetooth) is still read there by Steam and SDL's
  HIDAPI drivers; an Xbox-type pad on USB (xpad) has none. hidraw has no exclusive open, and the one revoke call
  (HIDIOCREVOKE) only revokes the caller's own handle, so a program without root cannot hold that node.

## Hidden from games: only Countersteer sees a seat-shaker controller

Requirement: nothing but Countersteer sees a controller that is strapped to the chair. Two programs of the same user
cannot be told apart by file permissions, so root has to hold the device: the proxy daemon
(`oversteer-proxy.service`, the one behind the combined device) does.

What is hidden: the Switch Pro (`hd`) and every pad output, each by name (`pad:NAME`; the default `pad:` is turned
into one as above), ticked being enough, whether the shaker's switch is on or off
(`equipment.hidden_shaker_outputs`). A hidden controller is also never combined into the virtual wheel. Only a real
HID controller can be hidden and served, on USB or over Bluetooth (through the kernel's own driver, or through
BlueZ's userspace HID, `UserspaceHID=true`, where the pad is a uhid device: see the channel below). An xpad-type pad
without a HID device is left visible (`seat_shaker_process.node_ids`) and keeps the fallback above. A pad named on
its cable is the same unit over Bluetooth: the rules match its address in both cases, since a driver may spell it
differently there.

How (decisions):
- **A spec of kind `shaker`** (`~/.config/oversteer/proxies/seat-shaker.json`, installed to
  `/etc/oversteer/proxies/`; `equipment.build_shaker_spec`): a list of sources (vendor, product, the pad's name) and
  nothing else. `ProxySpec` refuses an identity, mappings, a passthrough or capabilities on it, and the manager never
  starts a device for it, so it cannot become a virtual device or part of one.
- **The same hide rules** (`manager.hide_rules`, both files): the controller's `event*`, `js*`, `mouse*` and `hidraw*`
  nodes lose the `uaccess` tag and become `0600 root:root`.
- **One unit, where udev can tell it** (a source's `uniq`): the input nodes are matched by the unit's own address
  (`ATTRS{id/vendor}`, `ATTRS{id/product}`, `ATTRS{uniq}`; the pad, its touchpad and its motion sensors share it, and
  both drivers set it before they register the input devices), so a second controller of the model keeps its buttons
  and sticks. The raw HID node is matched by model (`ATTRS{idVendor}` and `KERNELS=="*:054C:05C4.*"`): when udev
  announces a hidraw node the driver has not read the controller's address yet (HID_UNIQ is empty at that moment),
  a DualShock 4 has no USB serial and every Switch Pro has the same one, so no rule can tell two apart there, and a
  rule that misses now and then would leave the node to Steam. So another controller of the model loses its raw
  HID node (Steam's own driver for it) and still works through evdev. A unit without a usable uniq is hidden by
  model, all nodes. The Devices tab says which: "…hides every NAME" or "…every other NAME keeps its buttons but
  loses its raw HID node".
- **The desktop too**: every event node of a shaker source gets `ENV{LIBINPUT_IGNORE_DEVICE}="1"`. The compositor
  opens input through logind, as root, so a mode does not keep it off: a DualShock 4's touchpad pressed against the
  mount reported its button held and libinput swallowed the real mouse's clicks. This covers the pad, its Touchpad and
  Motion Sensors nodes and the Switch's IMU node. Combined-device sources do not get this line.
- **Nothing gives the access back**: the tag file is now `72-oversteer-proxy-hide.rules` (was `71-`; the installer
  removes the old one). `70-uaccess.rules` tags every `ID_INPUT_JOYSTICK` node and `60-steam-input.rules` the hidraw
  nodes of these two pads; some distributions also ship `71-*-controllers.rules` (game-devices-udev), which sort after
  `71-oversteer…`. `72-` is after all of them and before `73-seat-late.rules`, where logind turns the tags into ACLs.
  The mode comes last of all (`99-zz-`). `ID_INPUT_*` properties are left as they are: they grant nothing after 72,
  and the Devices tab uses them to tell a touchpad from a controller.
- **How Steam and SDL find a pad, and why this hides it**: SDL (and Steam Input, and Wine/Proton through them)
  enumerate `/dev/input/event*` and `/dev/hidraw*` (udev or a directory scan) and open each node; one they cannot
  open is skipped. Steam's own rules only add `uaccess` and mode `0660` to the hidraw node, both overridden here.
  The USB device itself stays in `lsusb`; SDL's libusb backend handles neither pad by default.
- **The channel** (`proxy/shaker_broker.py`; the client is `seat_shaker_gate.py`): a unix socket
  `/run/oversteer/shaker.sock` (SOCK_SEQPACKET, JSON, each request's `id` echoed in its answer).
  - Who may connect: the socket is `0600` and owned by the user who installed the service
    (`/etc/oversteer/calibration.uid`), and each connection's SO_PEERCRED uid is checked against that user and root.
  - What it may ask for: only a node of a real HID controller matching the installed `shaker` spec, found by the
    daemon in sysfs and kept under that controller's own HID directory (`shaker_broker.hid_base`). Under
    `/sys/devices/virtual` only one kind is a controller: a Bluetooth HID directory (bus `0005`) directly under
    `/sys/devices/virtual/misc/uhid`, which is where BlueZ's userspace HID puts a Bluetooth pad (the rig's BlueZ
    5.82 does). A uinput device never is: it can carry any vendor, product, name and uniq, and Steam's rules let
    the user create them. Why uhid does not bring that back: `/dev/uhid` is root's (`0600`, no `uaccess`); and a
    user who could make a uhid device with a shaker's identity would be handed descriptors to that device only,
    because every controller is keyed by its own HID directory and a descriptor is checked to lie under it (the
    earlier hole was all virtual devices sharing one directory, so the fake dragged the proxy's virtual wheel and
    keyboards in). The hide rules would also only hide their own fake. A uhid device on another bus, deeper, or
    beside that folder is refused.
    The node the client names is only looked up in that list; the daemon opens its own path without following links
    and, after the open, requires the descriptor to be a character device that `/sys/dev/char/M:m` places under that
    controller's directory (a node number reused by another device in between is refused).
  - **Event nodes are handed over** (SCM_RIGHTS, `O_WRONLY`, close-on-exec at both ends): the shaker uploads and
    plays FF_RUMBLE itself, with no relay. Write-only stops `read()`, not ioctls: the holder can grab the node,
    write events to it and query that controller's own button and axis state. That is the whole of an evdev node.
  - **A raw HID node is never handed over**: hidraw's ioctls ignore the open mode, so any descriptor to one reads
    and writes feature reports (a DualShock 4's paired host address and link key) and sends any output report (the
    Switch's flash commands). A DualShock's raw node is refused outright. For the Switch Pro's HD rumble the daemon
    keeps the node and hands over one end of a socket pair: every datagram must be exactly an HD rumble report
    (0x10, 49 bytes, zeros after the two actuators' bytes) and is written to the node by a thread of that relay,
    the newest only and never sooner than 20 ms after the one before. Measured through the relay with a stand-in
    writer: median 0.07 ms per packet, against a 20 ms period. When the shaker's end closes without its silence (the
    process killed) the relay writes it. `HdOutput` writes to the socket as it wrote to the node; when the node fails the
    daemon closes its end and the next write fails as on an unplugged controller. A connection has one relay per
    node (asking again replaces it) and the daemon four in all; a relay ends with its connection.
  - Does handing a descriptor to a user process break the hiding? No: it stays inside the shaker process (it
    starts no other program), and a game finds controllers by scanning nodes, which it cannot open. It is not a
    wall against a program of the same user written to speak this protocol; such a program could equally ptrace
    the app. Hiding is from everything that looks for controllers, not from an attacker with the user's rights.
  - Requests are answered from a list the daemon keeps (sysfs is read at start, after a udev add or remove, every
    30 s and when a request names an unknown node), so an answer takes well under a millisecond.
  - **The shaker's loop never waits for the daemon** (`seat_shaker_gate.Gate`): the connection, each request and
    its answer, and the LED writes are done by a thread of the gate. The loop asks (`want`), goes on playing its
    other outputs, and opens the output on the pass after the answer is there (it looks again every 50 ms; the
    output's light says "Opening (waiting for the proxy daemon)" meanwhile). That thread waits 1 s for an answer;
    a daemon that does not answer is asked again only every 2 s, its connection is kept for three tries, the
    output is then opened directly and its note says "proxy daemon not answering", not "not running". A
    descriptor nobody took within 5 s is closed.
- **Lights** (marth: on while the shaker actually plays on the controller, off otherwise): the shaker process writes
  them itself, and the daemon writes nothing under `/sys`. They are scoped to the shaker's own units, so a second
  pad of the model that is played with keeps its lights:
  - The rules (`manager.hide_rules(owner=…)`, the tag file; the owner is the installing user's uid, never root and
    only ever a number) put that unit's LEDs out when it is plugged in and give their `brightness` files, and
    nothing else, to the user. A LED device has no address and udev matches parents, not siblings, so the address
    is read from the HID device's input devices, from both sides, whichever the driver registers first: a `leds`
    rule runs `grep -qixF -e ADDRESS /sys$devpath/../../input/input*/uniq && …` (hid-playstation names a LED after
    its input device, so that is there), and an `input` rule matched by `ATTR{uniq}` does the same to
    `../../leds/*/brightness` (hid-nintendo may register the LEDs first). A unit without a usable address falls
    back to the model (`ATTR{brightness}="0"` and a plain `chown`), as its nodes do: then another pad of the model
    is put out when plugged in.
  - The gate's thread writes the files (`/sys/…/<HID device>/leds/*/brightness`, found from the output's node; a
    known layout only: the DualShock's blue light bar, `blue` 64 and `global` 1, or the Switch's player 1 LED), and
    only for a controller matching a source of the installed `shaker` spec (vendor, product, name, address): never
    the unnamed first pad, never another unit. On while the output is open, the shaker on and telemetry live (a
    sample within 0.5 s from a game that says it is running), off otherwise.
  - At the end `Gate.close()` puts out what was lit itself, before anything else and without waiting for a request
    its thread may be in; a queued "on" is dropped. A process that was killed cannot: the window then puts out the
    plugged controllers of the installed spec, by the same match (`seat_shaker_gate.lights_out`).
  - Without the rules (before the first install, another user, a Flatpak) the files are root's or read-only: the
    shaker says so once in its log and leaves the lights alone.
  The unit keeps `ProtectKernelTunables=yes` with no write path into `/sys` at all, plus
  `CapabilityBoundingSet=CAP_CHOWN CAP_DAC_OVERRIDE` (the socket's owner; a device node a distribution's rule gave
  another owner) and `DeviceAllow=char-hidraw rw`. `systemd-analyze verify` and `udevadm verify` pass on the
  generated unit and rules. To check on the rig after the install: `systemd-analyze security oversteer-proxy`,
  that a controller's lights go out when it is plugged in, and `ls -l /sys/class/leds/*/brightness`.
- **Devices tab**: "Used as a seat shaker (hidden from games)", with what the rules do to the model (above);
  "(visible to games: proxy daemon not running)" or "(visible to games: not hidden yet)" where it should be hidden
  and is not.

Order of operations and the races:
- **Ticking an output** (`Gui.prune_shaker_holds`): the wanted `shaker` spec is compared with the installed one; a
  difference starts the ordinary privileged install (the password prompt), which carries the combined device as it
  is plus the shaker spec, since the installer replaces the whole set. It is never started while a Wine game runs
  (the install restarts the proxy): it waits and is tried again at the Devices tab's refresh. A prompt that was
  cancelled is not shown again for the same set in that session. At start, on a system that never installed the
  proxy service, no prompt appears by itself; ticking an output asks.
- **The install** writes the rules, reloads udev, triggers `change` on input and hidraw and then sets the mode and
  drops the ACL of the plugged nodes directly, so the nodes are root-only at once, without a replug. Two things only
  a replug fixes: a program that already had a node open keeps it (Steam), and libinput reads
  `LIBINPUT_IGNORE_DEVICE` only when a device appears. **Unplug and replug the controllers once** after the first
  install (the app says so). From then on every plug is hidden from the start: udev sets the final mode in the same
  pass that creates the node, before anything is told about the device.
- **The shaker was already playing** when the install ran: its descriptors stay valid; its lights begin to follow
  once the install's `change` on the LED devices has given it their files, and its amber note clears when the
  daemon lists the node.
- **The daemon starts before the app** (boot): it waits; the shaker connects when it starts. **The app starts
  first**, or the daemon is restarted by an install: the shaker's connection is retried every 2 s and an output it
  had to open directly is opened that way. The lights do not depend on the daemon either way.
- **Hot-plug**: a write to an unplugged controller fails, the output closes and is reopened through the daemon every
  2 s (the daemon's udev monitor refreshes its list); udev puts the new device's lights out and the shaker lights
  them again when it plays.
- **No daemon** (not installed, a Flatpak without the host service): the shaker opens the node directly as before,
  logs it, and the output's light is amber while it plays: "visible to games: proxy daemon not running"
  ("…not hidden yet" where a daemon runs but the install has not gone through, "…proxy daemon not answering"
  where it is there and silent). The lights still follow where the rules are installed; in a Flatpak (`/sys` is
  read-only there) and before the first install they are left as the driver set them.

Limits: a second controller of the same model loses its raw HID node (and everything, where the unit has no
uniq, its lights put out at plug-in too). Only real HID controllers are
hidden. Unticking an output gives the controller back through another install;
the desktop takes it back at the next replug.

Mounting: clamp each controller firmly to the chair's frame tube with a layer of rubber or cloth between, so nothing
rattles or buzzes loose. A controller that only lies on the seat loses most of its force.

## The Switch Pro's pacing and its hang

Found on 2026-12-08: the controller had stopped sending input reports altogether, twice (its motion sensor silent,
the kernel log full of `nintendo ...: timeout waiting for input report` and `Setting an LED's brightness failed
(-110)`). Those lines are the consequence: the driver waits for an input report before every LED write and every
rumble packet of its own, and none came. Binding the driver again (unbind and bind of that one HID device) brought it
back: the probe repeats the USB handshake, enables the IMU and sets the report mode.

What stopped it is not proven. What is known: hid-nintendo never sends two output reports closer than 20 ms over USB
(`JC_SUBCMD_RATE_LIMITER_USB_MS`; its rumble every 50 ms at most, each just after an input report), with the comment
that too high a rate disconnects controllers; SDL keeps 30 ms on USB; the shaker sent one every 12.5 ms, beside the
driver's own LED writes. So:

- **Pacing.** `seat_shaker_hd.PERIOD` is 20 ms, and the daemon's relay keeps 20 ms between two writes to the node
  whatever it is sent (`shaker_broker.HD_GAP`; the newest packet wins). An envelope still has 50 updates a second; a
  lock-up's fastest pulse (25 Hz) two a cycle.
- **A killed shaker.** The relay writes silence twice when the shaker's end closes; before, the last packet stood
  until the kernel's zero effect was erased.
- **Detection.** While it plays, the relay reads the node's input reports (inside the daemon; none is passed on). A
  controller in the driver's mode sends one every 15 ms; none for 1 s (`HANG_S`) is the hang. The daemon's log then
  says how long the relay was open and how many packets it wrote and replaced, so the next hang shows what led to it.
- **Recovery.** The daemon writes that device's name to `/sys/bus/hid/drivers/nintendo/unbind` and `bind`
  (`shaker_broker.rebind`). The service unit lets it write under `/sys/bus/hid/drivers` and nowhere else in `/sys`
  (**install the proxy service again once**; an older unit logs that it cannot and asks for a replug). Only: a
  controller of a seat-shaker source bound to hid-nintendo; while every node of it is root-only (`nodes_hidden`), so
  no game or Steam can have it open and none sees it come back, whether a game is running or not (a controller that
  is not hidden is never rebound; js and mouse nodes count); on USB only (on Bluetooth the raw node is not relayed
  at all: the driver's gap there is 60 ms, and the shaker plays FF_RUMBLE); once its input devices exist (a probe
  under way is silent too); at most once a minute per controller and three times in a row, after which it is left
  until it is plugged in again (said in the log; ten minutes of playing start the count afresh). A write to the
  node that fails while no report has come for 1 s counts as a hang too. At its start the daemon logs whether it
  can write the bind file ("a hung Switch Pro can be rebound" or "CANNOT"), and `proxies.json` carries it
  (`rebind`): that is how to confirm the unit after installing. The unit names the drivers' folder, not
  `nintendo` under it, because a path that does not exist when the service starts (the module not loaded yet) would
  never become writable.
- **After it.** The nodes are new (the hide rules match them as at a replug: by model for the raw node, by address
  for the input nodes; nodes are root-only from the moment the kernel makes them). Five seconds later the daemon
  checks every new node is root-only and logs either result. The relay has ended, so the shaker opens the controller
  again within two seconds and writes its lights for the state it is in (lit only while a game plays): the driver
  lights player 1 when it binds, and the gate writes a node's lights afresh whenever it is opened anew.

## The phone on the seat: calibration needs one

The calibration needs a phone running phyphox strapped to the seat (so does `--interact`, which the tool refuses without one; what it stores, the actuators' summing, timing and kick laws, is decided from the controllers' sensors and the phone is only reported in it): its accelerometer
is the absolute reference for every level at the seat, for the pad's motors and the Switch Pro alike (and for a tactile
transducer later); the controllers' own motion sensors stay for the health check, the timing (kernel-timed: 3 ms for the
LRA against 140 ms for the ERM), the silence check, and the tones within 12 Hz of half the phone's rate (about 207 Hz), which the phone cannot read. Without a phone the calibration refuses ("strap a phone running phyphox to the seat; see
docs/seat-shaker.md") and the shaker runs on the shipped best-guess defaults, which are what a calibration with a phone on the
maintainer's rig (DualShock 4 and Switch Pro Controller) produces; uncalibrated is a best guess. The check (`--check`)
runs without a phone and reports its levels when one is there.

1. Install phyphox, open the experiment "Acceleration with g", and switch on *Allow remote access* (the app shows
   `http://IP:8080`). Set the phone's screen timeout to never (or keep it awake) for the run.
2. Strap it flat on the bare metal of the seat frame with zip ties, screen up, not on foam or the cushion.
3. Give the tool the address: `scripts/seat-shaker-calibrate.py --phone http://192.168.1.20:8080`, or store it in the app's
   settings (`seat_shaker_phone` in `seat_shaker.ini`, in the app's config folder; the settings page gets a field for it later;
   the tool reads it when `--phone` is not given).

The phone just needs its plain accelerometer experiment ("Acceleration with g"); no custom file. Its accelerometer reads tones over its Nyquist frequency reliably (it is fitted at the tone's true frequency with the
real sample times, and the level is continuous across half the rate), so the run also sweeps the Switch's low band at 0.9 (or its limit) from 40 to 340 Hz in sixth-octave steps (1.5 s a tone), each actuator
alone and both together (their phases are free-running, so both is not their sum), and stores a table per side in mg (`sweep_sides`; `sweep_response` is both). A tone within 12 Hz of half the phone's rate or
20 Hz of its rate is refused ('nyquist'). The low band's floors over half the rate come from it (a frequency the Switch cannot bring to 100 mg within the floor limit is marked `unfeelable`), and the top of the
amplitude ladder is checked per side at the ladder's frequencies, 178 Hz and 260 Hz (the response at 1.0 against 0.9: `sweep_limits`). The pad's motors' spin frequencies are read on the phone too (the controllers' own sensors only fold them), and a pitch step
(strong 0.4 to 1.0, weak 0.7 to 1.0, and back) gives the time each pitch takes to settle (`pitch_settle_s`).

In the calibration run the phone records the whole run and is read once after the measurements, aligned to the run's clock. Every
level at the seat (the pad's motor curve and start, the Switch's response per frequency, floors, linear limit, Switch over pad) is the
phone's reading of the same step: a tone fitted at the played frequency within 3 %, gated at ten times the phone's noise there, said per
step beside the controllers' own sensors. The Switch's sensor under-reads above about 100 Hz, so its factor against the phone is measured
in the same run per frequency; where the phone cannot see a step (over its Nyquist, about 207 Hz: a lower bound) the shipped table of
factors (`seat_shaker_cal.IMU_PHONE`, one rig and one phone, derived by `scripts/dev/phone-attenuation.py`) stands in. Each output's response curve
is 1:1 with the telemetry up to a calibrated share (0.5 to 1.0) of the demand: the highest level the output delivers while still
linear (phone) over the 99th percentile of what the synth asks of it (`seat_shaker_cal.DEMAND_P99_AMP`, from RBR and ACR captures by
`scripts/dev/shaker-demand.py`), the rest compressed into the headroom up to its most; stored per output (per band for the Switch) and
logged with its reasons. The crossover is the calibrated one while the setting has never been set; one you set wins, and the log says
which is in effect. The run also plays the Switch's single pulses (99 and 160 Hz, 1 to 3 frames, 3 times each) and reports the phone's
peak and energy per pulse: measured only, nothing is routed from it. The calibration file also stores each output's usable band
(`bands` of the pair); the routing is still the two-way split at the crossover (TODO: share overlapping bands by response, so a full-band
transducer can play in addition).

The address must be on your own network: a private (10.x, 172.16-31.x, 192.168.x), link-local or loopback IP address over plain
http; a name or a public address is refused. The tool only asks the phone to clear, start and stop the recording (`/control?cmd=...`), to return its acceleration (`/get?acc_time=...`) and for its `/config` (a
ping between sections), every request with a timeout, through no proxy and no redirect, reading at most 64 MiB; a phone that stops answering is said once. The phone's clock is aligned to the run by cross-correlating the
envelopes (scale 1.000 +/- 0.0005 on real data, 3 % searched; a correlation under 0.3 leaves the phone out, said). A tone over
207 Hz shows folded and its level is a lower bound. The raw record is stored with the run's npz (`phone_t`, `phone_a`).

## Calibration from the controllers' own motion sensors

"Calibrate shaker" on the seat shaker page (the chair-empty run is `--empty`; the default is the seated calibration, below), or `scripts/seat-shaker-calibrate.py` (log:
`~/.cache/seat-shaker-calibrate/latest.log`; `--list` only says which controllers and sensors it would use). It plays
test signals through the ticked controllers and reads the accelerometer and gyro each of them carries, so the shaker's
settings come from what the motors deliver on this mount, not from feel. The chair must be empty and left alone; the
shaker pauses while it runs (the window does that; for the script, switch the shaker off first). About three minutes.
Code: `oversteer/seat_shaker_calrun.py` (the run), `oversteer/seat_shaker_cal.py` (the analysis and the file).

The sensors (kernel 7.0, `hid-playstation.c` and `hid-nintendo.c`):

| | DualShock 4 "Motion Sensors" | Switch Pro "(IMU)" |
|---|---|---|
| accelerometer, ABS_X/Y/Z | 8192 per g | 4096 per g |
| gyro, ABS_RX/RY/RZ | 1024 per deg/s | 14247 per deg/s |
| samples | one per input report, every 4 ms on USB: 250 Hz | three per report 0x30, "usually 5 ms apart": about 200 Hz |
| MSC_TIMESTAMP | the controller's own clock | made by the driver from the reports' mean interval |
| Nyquist | 125 Hz | about 100 Hz |

The Switch Pro's IMU needs nothing from the shaker: the driver puts the controller in report mode 0x30 and enables the
IMU when it binds, and the shaker's raw rumble reports (0x10) do not change that. Both nodes declare a fuzz (about
2 mg) that makes the input core hold back small changes; the calibration sets it to 0 while it measures and puts it
back. The rates are measured from the time stamps on every run.

Both nodes are hidden with the rest of the controller (root only, ignored by the desktop). The proxy daemon hands them
to the calibration read-only: `{"op": "open", "node": ..., "mode": "read"}` on the shaker's socket, answered only for an
event node of a seat-shaker controller whose input device says `INPUT_PROP_ACCELEROMETER`, checked again on the opened
descriptor. The pad's buttons, sticks and touchpad are never readable, the raw HID nodes are as before. **A proxy
service installed before this needs to be installed again once** (Devices tab, no game running; then replug the
controllers): until then the calibration says so and stores nothing.

Frequencies over a sensor's Nyquist frequency fold down. A vibration's power survives the fold, so a motor whose speed
is not known is measured as the detrended RMS; an actuator at a known frequency is fitted as a sine of that frequency
on the sample times, which is its folded line; drive frequencies are first moved off the places where a fold lands on
0 Hz or on Nyquist for either sensor; and since the two sensors run at different rates, a motor's speed is told even
where both see it folded. What cannot be known is each sensor's own low-pass over its Nyquist frequency. So two
outputs are only compared as ratios on the same sensors (a sensor's gain cancels, and with a sensor on each controller
so does where they sit), and a figure that had to use a folded view, or one sensor only, is marked and can only LOWER
a floor under its shipped default.

**A reading is a number only at ten times its sensor's noise** (`seat_shaker_cal.SNR_MIN` = 10, amplitudes: an
RMS against the sensor's RMS at rest, a fitted sine against the same fit on the rest). On the hardware the gentle
steps were not measurable: the Switch's own sensor read about 1 mg of its actuators on 1.2 mg of noise. So in the
check, the interaction pass, the replay and the calibration every reading is logged with its SNR; one under 10 is
"not measurable at this level" and is never stored or decided on: it is on no response curve, gives no response
per unit, times no onset and judges no summing law. A motor's first turn (`turns`) and the amplitude an actuator
is measurable from are found by stepping up until a reading clears it. `DETECT` (2 x) and `TONE_DETECT` (3 x) only
say that something still moves (the silence after a step, a response that left its line): never a level. The
ladders go up to what a drive plays (the pad's motors to 0.8 in the check and 1.0 in the calibration, the Switch
to 0.9 and 0.98, under its measured limit), so each actuator has a step that clears it; the check fails an
actuator only where none does.

**The check first** (`--check`, and the window's button runs it before anything else: `--check-first`). About
35 s, nothing stored but the time it passed (`~/.cache/seat-shaker-calibrate/check-passed`); a calibration
and an interaction pass start only within ten minutes of it (`--no-check` overrides). 2 s of rest (both sensors'
rate, noise and gravity), the ERM pad's strong motor at 0.30, 0.45, 0.60, 0.80 and its weak at 0.45, 0.60, 0.80, the LRA
controller at about 60, 120, 160 and 250 Hz at 0.4, then 160 Hz at 0.7 and 0.9 and 60 and 250 Hz at 0.9 (never over
this controller's measured limit), through the path the shaker plays (the Switch: the daemon's relay at
its 20 ms pace, not FF_RUMBLE); 0.7 s each with a 1.3 s rest (a motor's spin-down and the seat's ringing take about 0.6 s on the hardware: 31 mg at 0.1-0.4 s after the off, 10 at 0.3-0.6, under 2 at 0.6-0.9, the same for every way of switching off; silence is read 0.9 to 1.2 s after the off). PASS or FAIL per item with the numbers, in the log:
the sensors stream (100 Hz or more, gravity within 0.7 to 1.4 g); each motor and the LRA controller have at least
one step that a sensor measures (SNR 10 or more; every step's SNR is in the line); the LRA controller's input reports kept coming (no gap of 0.25 s in its sensor's samples, which arrive in
those reports, nor between the last sample and the end of the check, and its output did not fail); no sensor overruns (SYN_DROPPED; seated with the phone running, any overrun of a controller is a warning only (the phone is the reading sensor); an empty chair's is a failure); silence after every step, measured;
every node of the controllers root-only; every light off as the driver has it; and each sensor's timing against
the commands ("Sensor timing": the median time from a command to 10 % of the motion it makes, at most 250 ms, the
time until it is gone, and that the stretch before a command is still, over the steps the sensor saw plainly (half
its largest or more): a sensor whose clock is not the commands'
shows the motion late or before it was asked for). The samples are timed by the kernel's own event time on
CLOCK_MONOTONIC (`EVIOCSCLOCKID`), the clock the commands use, not by when the reading thread got to them; the
"silent" window ends 100 ms before its hold does, for samples still on their way.

**The replay** (`scripts/seat-shaker-calibrate.py --replay [CAPTURE] [--replay-from S] [--replay-seconds S]`; chair
empty, shaker off in the app, no game; about 80 s; nothing stored). The check's steps are short and alone; a drive
runs the pad to about 0.8 and the Switch harder, for hours, through the synth, the crossover, the guards and the
response curves. The replay shows that. First a strength ladder at those levels (each motor at 0.45, 0.6, 0.8; the
Switch at 160 Hz, one low and one high frequency at 0.4, 0.7, 0.9 under its measured limit; 0.7 s each with 1.3 s
of rest, the motors' mean magnitude under a tenth). Then the tool closes its outputs and starts the seat shaker's
own process, the one the app starts (`seat_shaker_process.ShakerProcess`: nothing of it is written again), with the
app's stored settings (outputs, strengths, crossover, levels; no sound output), which opens the controllers through
the daemon and takes the installed calibration as in a game, and feeds it a stretch of a capture sample by sample
at the capture's own times: by default 120 s from 4 s before the first launch from a standstill. The process writes
what it commanded each pass to a trace (`Trace`: the synth's parts, each pad's magnitudes as written, the Switch's
frequencies and amplitudes); both sensors record throughout. The log has, per second, the commanded means and
peaks per output and the parts' levels beside the mg at each sensor with its SNR and the seat's level from the
sensors that measured it; then each event (the telemetry's gear changes; each coming of a clunk, spin, lock, ABS or
slide in the synth) with the level before it, the peak within 0.5 s, its delay and whether it shows (measurable,
and 1.5 x the level before). The raw samples and the commanded stream are in
`~/.cache/seat-shaker-calibrate/replay-<date>.npz`. Two limits, said here because they are not the game's: the
tool holds both motion sensors, so the process's own watch on the Switch's response (`SagWatch`) gets no samples
and never backs off; and a capture stored at a lower rate than the game sent feeds the synth at that rate.

A pad's motors are switched off by the effect uploaded at magnitude 0 and its stop 20 ms later, in a later pass
(`PadOutput.set`). The kernel's rumble layer (ff-memless) takes a playing effect out of play when it is uploaded
again and plays it at its next timer tick; a stop that arrives before that tick finds nothing playing and sends the
motors nothing, so they run on at their last magnitude. Until 2026-12-08 off was a zero upload and the stop at once:
the motors ran on after every off (the first run of the check on the hardware showed it: every step "still moving",
the weak motor running on through the Switch's tones). A stop alone has the same gap within a tick of the last
change of magnitude. The zero upload has none, and the stop after it finds the effect playing and sends zero at
once. 100 ms after the off the zero is started anew and stopped again, for a tick that came later than the stop; the
effect holds zero from the off on, so nothing else is ever replayed. On the hardware the zero alone left 7 to 16 mg
in the last 0.3 s of a 0.7 s rest where the stop alone seemed to leave none; the A/B then showed all three ways
leaving the same tail (spin-down and the seat ringing), so 'both' stays, as the safest. `--off-ab` compares the three ways ('both', 'upload', 'stop'; `--off-method` picks one
for a run) in one session, about 40 s: what is left 0.1-0.4, 0.3-0.6 and 0.6-0.9 s after the off, per sensor.
`sudo scripts/usbmon-capture.sh 054c:05c4 60 OUT` records the bytes the pad is sent meanwhile (read-only).

The LRA's tones are judged as the calibration judges them: a sine of the tone's frequency fitted to the window,
against the largest such fit in pieces of the rest x `TONE_DETECT`. At 0.4 these actuators deliver a few mg off
their resonance, under the sensors' whole noise (the second hardware run read "none showed" with 11.5 mg at 137 Hz
on the pad's sensor and 5 mg of noise) and far over the noise at one frequency. Four tones (60, 120, 160, 250 Hz);
one at least has to show (a tone that does not is said as a fact: an LRA is weak away from its resonance, 60 Hz at 0.4 read about 1 mg). Over 100 Hz (`TRUST_HZ`) a level is relative only: the sensors' own low-pass takes it down (a
tone at 137-160 Hz that was plain to feel read 17-23 mg on the pad's sensor and 1 mg on the Switch's own), so the
check says "plays (relative only over 100 Hz)" and never judges such a tone by its mg, and the calibration marks a
Switch floor there `unanchored` instead of `weak`: it may only lower the shipped floor. The daemon logs each relay's totals when it ends (packets written, replaced, refused, input
reports read): `journalctl -u oversteer-proxy.service | grep relay`. The relay's own count of input
reports stays in the daemon: the check sees them through the sensor.

**How the actuators act together** (`--interact`, needs a passed check; also between the check and the calibration
from the window). About three minutes on a pad with a Switch controller (2 min 45 s planned; it says its own figure
first, a progress line per section, and when it is done), chair empty. Every condition is played three times
(`INTERACT_REPEATS`), in an order drawn at random within its section (the seed is in the log), so warming and drift
do not line up with one condition; the log gives mean +/- spread (the standard deviation over the repeats), and every
decision needs its margin beyond the spread. Bursts are 0.9 s (kicked starts 0.5 s) with a rest at least as long;
the motors' mean magnitude over the last 30 s is watched (it stays near 0.2; the guard holds 0.5) and an 8 s
cool-down is taken from 0.4. The raw samples of both sensors and every burst's times are written beside the log
(`~/.cache/seat-shaker-calibrate/interact-<date>.npz`: `erm_t`, `erm_a`, `erm_g`, `hd_...`, `meta` as JSON), so the
pass can be analysed again without another run.

Section 1, adding and timing. Each combination alone and together, the whole compared with its parts at both
sensors; the law is judged on the sensor that sees the two parts most alike (a mean over two places does not keep a
law; `seat_shaker_cal.summing`: 'power' from 0.85 of the power sum, 'cancel' under 0.9 of the stronger alone,
'unclear' where one part is under a quarter of the other; 'amplitude' as above):
1. the ERM pad's two motors (strong 0.6, weak 0.7), and a beat (`beat`: the strongest 1 to 30 Hz line in the
   vibration's power; it counts where every repeat shows it 0.2 deeper than the parts);
2. the strong motor with an LRA tone (0.3) at its measured speed, and with one at 160 Hz;
3. a share on each (strong 0.45, LRA 0.2: what a split at the crossover plays) against the power sum, in percent;
4. each one's delay from the command to 10 % and 63 % of its vibration on its own sensor, from rest; and the strong
   motor's to 10 % of a step from 0.45 to 0.60 (`step_time`);
5. the weak motor under an LRA tone: how much more the seat gets, whether the tone's fitted size and the strongest
   line stay the LRA's.

Sections 2 and 3, the kick-start, one per ERM motor. Targets 0.30 (a motor may not start there by itself) and 0.45
(it starts slowly), each from rest with no kick and with a kick of 0.8 or 1.0 for 20, 40 or 60 ms before it; per
row: in how many of the starts the motor ran and held the target (the last 0.25 s), the settled level, the highest
peak of the running RMS over the starts, the time to 63 % and 90 % of the settled level, and the kick's cost
((kick - target) x time, magnitude-seconds per start). The criterion (`kick_verdict`): a kick is taken only where it
helps, that is a target that never ran by itself runs in every start with it, or 63 % comes 20 ms sooner beyond the
two spreads; and where it is not felt as a bump the telemetry did not ask for: at every target the motor then runs
at, the highest peak is within 15 % of the level without the kick (the settled level, or the plain starts' median
peak where higher: a steady motor's running RMS swings by itself), or under the 100 mg threshold. Of those the one with
the least level x time; otherwise "no kick" with the count of each reason. The calibration's start (first turn,
100 mg) is still measured without a kick: a kick that starts a lower level is reported, the starts are not lowered
by it yet.

Stored under the pad's key (`interactions` in the calibration file, apart from the devices and pairs: a later
calibration leaves it; `--no-store` keeps it and the raw samples out) and used as the top of this page says. The
split (3) and the near-speed result (2) are reported only: nothing reads them yet.

What is played, gently: nothing longer than 1.5 s; an ERM motor rests as long as it ran after every burst; full
magnitude twice per motor, a second each.

1. 3 s of silence: each sensor's rate and noise.
2. Each ERM motor alone, every step from rest (1 s on, 1 s off): magnitudes 0.1 to 1.0 in tenths, then the tenth
   under the first step that delivers the feel threshold in steps of 0.025, then 1.0 again (how well the run repeats).
3. The Switch's actuators: ten frequencies of the low band (seven from 41 to 200 Hz, where the response is unknown),
   three of the high band (0.5 s on, 0.25 s off). At each frequency the amplitude goes up in ten steps, 0.1 to 1.0,
   and the ladder ends at the first step whose response is no longer linear (below): nothing is played over it. A
   step that fails is played once more before it counts, so one noisy burst is no limit. The noise a step must clear
   is fitted on pieces of the rest as long as a step's window. Before the sweep, three bursts of one signal (160 Hz,
   0.2): how well the controller repeats. Test frequencies are also moved off a quarter and a third of either
   sensor's sample rate (50, 66.7, 150 Hz at 200 Hz), where the third or second harmonic would fold onto the tone
   itself and hide a response that is no longer linear. The frequency mapping itself is not calibrated (it is right;
   confirmed by feel).

What is found, and what the shaker does with it (stored per controller under `vendor:product:address` in
`seat-shaker-calibration.json` in the app's data folder; a controller without a calibration plays the shipped values):

- **The seat's level** (`seat_shaker_cal.seat`), the one figure the starts are set by: the geometric mean of what
  the two sensors saw of a vibration (each is the near one for one output and the far one for the other, so no output
  gains by sitting on a sensor), each first put on one scale by its own reading of gravity at rest (`scale_of`). 1 g
  is the one acceleration of known size both measure: the DualShock 4 here reads 0.838 g and the Switch 1.023 g, so
  the same vibration would read 18 % apart. This takes a sensor's error for a gain error, equal on its axes; a
  reading of gravity outside 0.7 to 1.4 g is not used. The bursts both sensors see are not used for the scale: their
  ratio is how the seat carries vibration between two places, and it changed with the motor's speed (0.88, 1.05,
  1.30 on 2026-12-08). With one sensor the level is that sensor's (flagged).
- **Feel threshold**: 100 mg at the seat (`seat_shaker.FEEL_MG`, the user's figure; the DualShock's strong motor at
  0.45, which was felt as its start, measures 101 mg so). Every actuator starts at the command that delivers it.
- **Start** of each motor: the magnitude that delivers 100 mg, between the two steps either side. The noise at rest
  only says which steps count (those from the first that shows above twice the largest noise, every larger one
  showing too). A motor already over 100 mg when it first turns starts there. One that never reaches 100 mg gets no
  curve: it plays from its first turn in equal steps of magnitude, as an uncalibrated motor does, under what the
  others deliver (held at its most it would run at full for any level, which is duty for nothing). Both are flagged.
  Replaces `ERM_STARTS` for that unit.
- **Response curve** of each motor from its start to 1.0, in mg at the seat, and **the curve every actuator plays
  through** (`seat_shaker.feel_curve`): the smallest amplitude delivers the threshold; from there a straight line
  with one slope for every actuator of the rig, so the same amplitude is the same vibration at the seat whichever
  actuator plays it; an actuator follows the line up to its knee, three quarters (`KNEE`) of the way from the
  threshold to its most; above it a logarithm takes the remaining amplitudes into the remaining range, leaving the
  knee at the line's slope and arriving at the actuator's most exactly at amplitude 1. Nothing clips, and the largest
  events still differ. The logarithm because it reaches the top with a slope left (a tanh or an exponential only
  approaches it: unused range or a flat top) and because steps of equal ratio are how a vibration's strength is told
  apart. The slope is one for the whole rig, the strongest calibrated motor's among all the pads playing
  (`seat_shaker_process.rig_slope`; the Switch alone plays its own line per frequency): its knee is at amplitude
  0.67 (`KNEE_AT`). Why there: over the 13
  captures the strong motor's amplitudes are two groups, the engine and clunks under 0.45 and traction events at 0.7
  to 0.87; with the knee at 0.67 three quarters of its playing time is on the line (74.5 %; 61 % with the knee at
  half the range and 0.4), the line is 12 % steeper than equal steps were, and the duty changes little (below). A
  weaker actuator has the same line and reaches its knee earlier (at 0.67 x its range over the strongest's); one
  that never reaches the threshold has no curve (above). An uncalibrated controller plays as before.
- **Rise and fall** of each motor (10, 63, 90 % of the settled vibration from the command; back to 37 % after the
  stop), and from them the gear change's clunk: it keeps a motor on for about 0.12 s (the fixed clunk decaying with
  0.11 s down to the motor's off threshold). If the strong motor, from rest at its start magnitude, has reached less
  than half its settled vibration by then, it cannot play the clunk (what is felt is late, weak and as long as the
  spin-down), and with the Switch controller also playing the clunk and the lash clunk go to the Switch whole, at their
  own level (`part_gains(clunk_high=True)`). Otherwise nothing changes. The run's log says which.
- **Floor per frequency** of the Switch (`FEEL_FLOOR`'s place): the amplitude at which it delivers 100 mg at the
  seat (its response is a line through 0 up to its limit), with or without a pad; never under the amplitude that
  clears the noise, never over 0.7 (flagged 'weak': it does not deliver 100 mg by then). From the floor it plays
  through the same curve, up to its amplitude limit at that frequency.
- **Crossover**: the frequency from which the Switch at full amplitude delivers as much as the pad's strong motor at
  full. It is set once in the Crossover setting, which stays adjustable; where the setting was never touched the
  measured value is the default.
- **Strengths** are no longer set by a calibration: the shared response curve already gives the same vibration for
  the same amplitude on every calibrated actuator, and a strength on top would take one under the other. The run
  still reports the Switch at full against the pad at full; the per-output strength settings stay the user's. The
  first calibration of this kind puts the calibrated outputs' strengths back to 100 %, once (an older calibration's
  would stack on the curve).
- **Amplitude limit per frequency** of the Switch (`seat_shaker_cal.hd_onset`): on its own sensor, the amplitude from
  which the fitted sine falls 10 % (or 3 x the unit's repeat spread, where that is more) under the line through the steps
  before it, or from which what there is beside the
  sine (harmonics, knocks: they fold, but their power stays in the whole RMS) grows by 0.3 of the sine. Either is the
  sign of the moving mass reaching the end of its travel or of the drive saturating. Both are judged only once three
  steps show and only where the difference clears the noise. The shaker then stays at 0.7 of that amplitude at that
  frequency, between the measured frequencies by straight lines over log frequency (`HdMapper(limits=)`,
  `amp_limit`). The 10 %, the 0.3 and the 0.7 are choices. A rattle of the mount reads the same as the actuator's own
  travel and gives a limit that is lower than needed, never higher. Where the response is linear to the top there is
  no limit. For a given amplitude the travel is largest at the resonances (160 and 320 Hz), not at the lowest
  frequencies, where the same command moves the mass less; that is why every frequency is swept, not only the low ones.
- **Repeat spread** of the Switch, and its response per unit of amplitude on its own sensor at every frequency: what
  the live watch on its response starts from ("Protection" below).
- **Coupling**: the share of each output's vibration that reaches the other controller's sensor (reported), and what
  the Switch's sensor sees of each pad motor at each magnitude.

The low-frequency parts this corrects: the gear-change clunk and the lash clunk (32 Hz), the road part and everything
else the pad plays get the measured start, the shared response curve and their share at the measured crossover; the
clunk is routed by what the motor can do. Their sizes and timing stay the synth's, from telemetry.

**The mount.** Nothing takes an axis for up: a vibration is the three axes' together with the mean (gravity, wherever
it points) taken off each, so controllers hung under the seat, upside down and tilted, measure the same. Each run
stores each controller's gravity vector at rest. A later run in which it points more than 5 degrees elsewhere (a
choice) says the mount moved: that run is the calibration from then on and its differences from the earlier one are
not reported as wear. The shaker says the same once, in its log, when the Switch controller's sensor shows it
sitting more than 5 degrees from its calibration while it plays: calibrate again.

**Wear watch.** Every run is kept with its date (the last 50 per controller). A later run flags a motor whose start
moved by 0.05 or more, or whose vibration at full changed by more than three times the runs' own repeat spread (and at
least 15 %), a Switch response that changed by more than 30 % at a frequency, and a Switch amplitude limit that came
down at a frequency by more than one step of the ladder (a first limit at the top step is within that) (its response stops being linear earlier than it did); the window's calibration row and the log
show it.

### The pad's motors as a system: steps and rhythms (needs the phone)

After the ladder, once the run's own phone record has been read, (seated by default, like the rest of the calibration) the calibration records each ERM motor's dynamics (`seat_shaker_erm.py`,
`seat_shaker_calrun.erm_model_step`; it starts the phone afresh for each recording, waits until the phone reports samples, refuses a phone under 150 Hz).
A motor's speed follows the drive with a rise time constant and a fall one (the pad can only drive 0 to 1: a fall is a coast-down); the vibration is the speed
squared on a mount that does not resonate, and on one that does (a measured pad: more vibration at 0.6 drive than at 1.0) a measured
map S of the speed, from the ladder's steps (the phone's level at each drive against that step's spin frequency over the full drive's); the dynamics are the speed's, S is what the phone sees
of it, and a rhythm never drives above the drive of S's peak (beyond it more drive gives less vibration and more heat). With a driver on the seat the mount's resonance is damped (a measured pad: seated, the strong motor's level rises with the drive to full, 6 to 53 mg): in the default (seated) calibration the ladder itself is the seated response, so S and the peak come from its own steps (`conditions.seated`; its `seat` levels are in the shaker's units, x10 of the phone's mg, and only their ratios are used) and `erm_model` is read as stored; where the pad's file is an empty-chair one with a seated top-up pass (`item['seated']`) S and the peak are that pass's (`seat_shaker_cal.erm_model` applies them on reading, whichever pass came first; the empty chair's otherwise); the target is a share of the vibration at that peak;
a command reaches the motion a delay later (the pad's latency, about 35 ms, with each recording's alignment error in it, which can be tens of ms either way: the fit allows -0.15 to 0.15 s, the planner uses only its positive part, and the learnt lead corrects what is left per rhythm).
**Speed table**: only from the ladder's spin frequencies read on the phone, 15 to 120 Hz, rising with the drive; otherwise no model for that motor (nothing is guessed from levels).
**Steps** (one phone recording, about 16 s): from rest to full and back, a middle level to full, full to the middle level (the weak motor's middle is 0.75; it is only ever driven at
0 or 0.75 to 1); the phone's accelerometer, band-passed 15 to 100 Hz, gives the Hilbert envelope per 20 ms, and the rise and fall times, the delay and the full-drive vibration
are fitted; a fit with a time constant on the end of what is searched, or an error over 10 % of the full speed, is not stored, and a motor whose vibration is under 8 times the recording's noise floor in the envelope (the seated weak motor: 6 to 10 mg over a 1.3 to 3 mg floor) is refused before it is fitted, said ("too weak on the phone to read its dynamics"), with no model for it. (A delay that could not go under 0 made the first seated fits fail at 14 %: the phone's clock was 90 ms ahead in the record; read on the calibration's own 1 s ladder steps the strong motor fits at 3 %, rise 0.13 s, fall 0.41 s.) **Rhythms** (up to four recordings, about 20 s each):
envelope sines between 0.3 and 1.0 of the full vibration at 2, 4, 6, 8 and 10 Hz, 1.4 s each, played through the inverse (more than the steady drive to rise faster, nothing to coast down
faster, an overdrive never longer than 0.2 s per rise); each trial is read by a lock-in at the rhythm's rate over whole cycles of the drive only (the coast-down is left out), giving
its depth (at most 1: the fundamental of a pulse train can be over its mean) and its lateness (the log says beside them what the model predicts for the drive that was played, the lateness on the pad's own sensor, and the phone's alignment: under a correlation of 0.7 the pad's sensor's lateness is the one used; one update moves a lead by 50 ms at most); per rate the lead and the gain are learnt from them, stopping once the depth gains under 5 %, and the try with the smallest error is kept. About 90 to 110 s in all.
**Safety**: the calibration's plays bypass the shaker's duty guard; the duty is kept by the schedule (no drive over 1.5 s in a row by the clock, a rest as long as it really ran: 50 % at most),
and a lost controller (EPIPE/ENODEV) silences the motors and goes to the run's restart. Stored under `erm_model` of the pad's entry per motor: rise, fall, delay, full vibration, the speed
table, per rate the lead, gain, measured depth and error, the depth the simulation reaches and the plain drive's (`seat_shaker_cal.erm_model(item, motor)` reads it; the synth does not use
it yet). Old keys are untouched.
**Slow coast-down, the kick pattern and what is felt**: the pad cannot brake, only cut the power, and a seated strong motor coasts with a fall time constant of about 0.4 s (rise 0.13 s), so at 4 to 10 Hz the speed never falls far in the gap of a beat. Each rate's lines therefore say, from the fitted model,
the plain on/off drive's depth and the share of the beat under the felt level (`SEATED_FEEL_MG`, 10 mg at the body: as a share of the vibration at the top drive, `fit.felt`), against a **kick pattern**
(`seat_shaker_erm.best_pattern`): full power for a short pulse at the start of each beat (shorter than the beat) and the early cut-off for the rest, whose peak is at least twice the felt level and whose gap under the felt level is the largest.
Where the pattern makes the clearer beat than the inverse's first plan (`prefer_pattern`) the learning plays it at that rate and learns only its lead (`rates[rate]['pattern']` = the pulse in s, `sim_kick`, `sim_onoff`). On the measured pad (strong motor, simulated from the fit on the ladder's steps) the share of each beat under 10 mg:
plain on/off 29 % at 2 Hz, 4 % at 4 Hz, none from 6 Hz; the kick 72 % at 2 Hz (pulse 145 ms), 48 % at 4 Hz (95 ms), 6 to 18 % at 6 Hz (70 ms; marginal, it depends on the fit), none at 8 and 10 Hz (the best the pattern does there is a depth of 0.45 and 0.36 between 22 and 14 mg of peak and trough).
**The plan for 8 to 10 Hz**: those rhythms go to the Switch's left actuator as on/off pulses of its carrier, with the strong motor as a swell underneath (the pad cannot make a felt gap there). The kick is a pulse of at least 30 ms (`REARM_S`) and at most the overdrive limit (0.2 s) or half the beat, whichever is shorter. The lead is learnt from the pad's own sensor (on the run's clock) whenever it exists; the phone's reading gives the depth, and each sensor's lateness is also set against what the model predicts it reads (the pad's: the speed squared, no seat map; the phone's: through the map), modulo the beat: one over 30 ms is said and the pad's lag still leads, both over 30 ms means the alignment or the model is off and the trial is not used (said); a fitted delay under -50 ms is said as an alignment warning. A recording whose rest window gives no noise floor refuses the fit.
**`scripts/seat-shaker-calibrate.py --erm-model`** runs this step alone (only on a seated calibration; about 2 minutes: sit still, the phone on the seat; it reads the stored ladder, needs the pad, the phone and a stored calibration, and stores only `erm_model` into it).
## The seated calibration (the default) and why the phone must be aligned by the schedule

The shaker is used with a driver on the seat, so the calibration is made that way, once: `scripts/seat-shaker-calibrate.py` with nothing else
checks, plays the interactions and calibrates with you seated. It prints the plan (check about 0:40, calibration
about 5:30: about 6 minutes) and "Sit still on the chair, feet down, hands off the controllers and the wheel; starting in 5 s". The phone
stays where it was (strapped to the bare seat under you); the shaker is switched off in the app. The chair-empty run is kept as a developer's
diagnostic behind `--empty` (everything as described above, nothing seated); a file with only empty-chair data reads as before, and a seated
calibration replaces the controller's entry (its wear history starts again: seated and empty levels are not compared).

Every step is measured seated: the check, the ladders, the Switch's per-side sweep, the pitch steps, the pad's motor model (the interactions and kick tests are not: see below). The same hardware
rules hold: no continuous drive over 1.5 s (MAX_ON), a rest at least as long as an ERM drive, the weak motor never between 0 and 0.75 (the rig refuses it:
its seated ladder is 0.75, 0.8, 0.9, 1.0, its pitch step starts at 0.75, its kick targets are lifted to 0.75), an overdrive at most 0.2 s per rise, nothing above
the stored and encoded limits, silence in `finally`, every phone request bounded, nothing stored on a failure.

The check accepts a seated driver. The body damps the controllers' own motion sensors, so a motor or tone that the controller's sensor cannot measure is
not a FAIL where the phone reads it (SNR 3 on the phone); FAIL is for real faults: a sensor that sent nothing, an actuator that no sensor and not the
phone reads, a step that does not end, overruns, not hidden, a light on.

**The phone is aligned by what the run played, not by a controller's sensor.** The first hardware seated pass read almost everything as "unseen" or
"(noise)" (Switch 135 Hz 2 mg, strong motor 0.8 to 1.0 noise) while an ad-hoc recording minutes earlier at the same phone position read cleanly (Switch 140 Hz
45/85/58 mg, strong motor 6 to 53 mg). The readings themselves were right: the same fits on the ad-hoc recording gave the ad-hoc numbers to within 8 %. The
cause was the alignment: the phone's record was laid on the run's clock by correlating its envelope with the controller's own sensor (correlation 0.61 seated, where
the body damps that sensor) with a free clock scale, which fitted +0.46 % on a clock that is good to 0.05 %, and an offset about half a second out, so most
1.1 s windows landed on rests or on a neighbour. Now the run logs every stretch it drives on its own clock (`Rig.drive_log`) and the phone's start
(`Phone.started`), and `seat_shaker_phone.align_schedule` finds the offset (and a scale within +/- 0.1 %) at which the phone's high-passed envelope best follows
that on/off pattern. The offset is searched only in [asked - 0.3 s, answered + 0.7 s] of the phone's start (under half the shortest period, the check's 2.0 s: the
sweep and the check repeat, and a free search takes the neighbouring step). The alignment is REFUSED, with the reason in the log, where the best fit does not beat the best one
half a second or more away (inside that window widened by a second) by 0.05 in correlation, or where the phone's high-passed level in the drives is not 1.5 x its level between them (a dead
block of the schedule, a phone that did not see the steps). Seated nothing falls back to the controller correlation: a check with a refused alignment FAILS ("Phone alignment"),
a calibration with one stores nothing and says why. On the ad-hoc recording the schedule gives the offset to 0.1 ms, the scale 0.9997 and a gap of 0.33.

**The feel level is an absolute level at the body.** The empty chair's 100 mg (`FEEL_MG`) is what the bare seat surface must show to be felt. With a driver on it the phone lies
between body and seat, so its reading is close to what is transferred into the body, and equal phone mg is equal felt (DualShock strong motor 6 to 57 mg at drive 0.3 to 1.0,
x0.10 to 0.20 of the empty chair, and the driver clearly feels it). So seated the feel level is the constant `SEATED_FEEL_MG` = 10 mg (the order of the seated whole-body
perception threshold, about 0.1 m/s2); it does not depend on the phone's noise, which only decides whether a reading is valid (from 3 x the noise, with the noise's power taken
off first: good to a few percent; `SEATED_SNR_MIN`) and is refused over 4 mg at rest (`SEATED_NOISE_MAX_MG`: you were not still, or the phone is loose). Floors are the amplitude that delivers 10 phone mg at each
frequency, a motor's start is where it delivers 10 mg and its curve the measured shape from there up, so equal requested levels give equal phone mg across actuators and frequencies, inside
each actuator's limits. The weak motor plays from 0.75 to 1.0 whatever the seat shows (its seated levels, 6 to 13 mg, sit under the feel level and the driver feels it): its start is 0.75 and its curve its
measured shape over 0.75 to 1.0. A Switch floor is never raised by the seated shape above the empty chair's at a frequency (it may only lower it or keep it); unread frequencies keep theirs. The
log states the constant and each actuator's felt range (mg at its start .. at its top) on every run. The curves and `seat` levels are stored times `FEEL_UNIT / 10` (the shaker's units, in which its level 1 is 100 mg), so
the shaker's mapping needs no change; each entry's `conditions` says `{'seated': True, 'feel_mg', 'gain', 'noise_mg'}`. The linear shares are ratios and need no scaling. The Switch's `response`,
`sweep_response` and the pulses' `ticks` stay in true phone mg (not the shaker's units): they are the measurement, the shaker reads floors and curves.

**Interactions are not measured seated.** The interaction pass (summing, timing, kick tests) reads the controllers' own sensors, which the body damps, and reading it from the phone is a larger change than
this pass. The default seated calibration therefore does not play it: the stored interactions (measured with `--empty --interact`) stay, and the log says so. The run is about 6 minutes (check 0:40, calibration 5:30).

**Raw records.** Every seated pass and calibration saves the phone's raw record and the schedule to `~/.cache/seat-shaker-calibrate/seated-<date>.npz`.
`scripts/seat-shaker-calibrate.py --reanalyse FILE` aligns and reads it again with the current code and prints the readings (a top-up pass's record: the whole
analysis; a calibration's: the alignment and the phone's level in every drive, since the rest of that analysis needs the controllers' sensors, which are not
saved); it stores only with `--store`, and only for a top-up pass. A reading bug never needs another sit.

## The seated top-up pass (`--seated`)

The calibration above measures the empty chair. With a driver on the seat the seat answers differently (mass and damping), so a second,
separate pass measures it seated: `scripts/seat-shaker-calibrate.py --seated`, started only once you sit down, with the phone strapped to
the seat as before and the shaker switched off in the app. It needs the empty-chair calibration of these controllers first (it stops and says
so without one) and the phone (its address as for the calibration). It needs no passed check and does not combine with --check, --interact or --replay. Sit still and quiet
while it runs; a few seconds of silence come first.

How long: about 2 minutes 20 (141 s of holds on the test rig: the rests are long enough to read after the actuators and the seat have stopped ringing). What it plays, never
harder than the empty chair's ladder and sweep were and never above the stored limits:
- The Switch's low band, each actuator alone and both, in 1/4 octaves from 40 to 340 Hz (14 frequencies, minus those the phone would refuse near half
  its rate), 1.5 s a tone at the sweep's amplitude 0.9 (under a measured limit), 0.9 s of rest between. The empty run's 1/6-octave grid, the
  ladder's own frequencies and the 1.0 top tones are not repeated: the limits stay the empty chair's.
- The pad's ladder: each motor at the magnitudes the empty run played (from one step under the motor's first turn), 1.0 s on and 1.3 s off, one
  motor at a time. The weak motor is played only at 0 or from 0.75 to 1.0, never between.

They are read on the phone as in the main run (the fit at the true frequency, the refusal near half its rate and its rate; the pad's levels with
everything under 10 Hz taken off, so breathing and shifting do not count). Every reading is in the log like the empty run's, and each is
compared with the empty chair's at the same frequency (the Switch, per way of playing) or magnitude (the pad): `seated / empty ... x0.80` and a
median per way of playing and motor, so how much sitting changes things can be read off the log, and per motor how many steps were read (a step that was
refused between two that were read is interpolated in the curve). A reading is refused, and the pass stops without storing if over half are, where the rests
around it (read late in the rest, after the ringing, with the same 10 Hz high-pass as the readings) are louder than 3 x the phone's noise on the empty chair,
high-passed the same way ("sit still"; a calibration made before this was stored has no such noise: the pass's own opening rest, high-passed, then stands for it).

What it is stored as: beside the empty chair's keys, which are never changed, under `seated` of each controller in
`seat-shaker-calibration.json` (the Switch: `sweep_sides` per way of playing with its table, rows and the seated/empty ratios, `floors`, `limits`
(none: it plays no top tone), the noise; the pad: per motor its `steps` with the seat level and the spin frequency, `curve`, `start`, `full`, and the
strong motor's `knee`). A new empty-chair calibration replaces the controller's entry, seated pass included: run `--seated` again after it.

What it changes when the shaker plays (`seat_shaker_cal.py`): what is felt is mapped by the seated reading where there is one, the empty chair's
otherwise (an older file reads exactly as before): the Switch's low-band floors per frequency (the empty floor shifted by the shape of the seated / empty response of both actuators, phone against phone: that ratio over its median, where the two neighbouring tones were read; the empty chair's floor at the other frequencies, at most the usual 0.7; not the empty chair's 100 mg applied to a seat that never shows it), the pad's response curves and its linear share (and
so the strongest felt drive of the strong motor). What protects stays the empty chair's, with anything stricter the seated pass found: the Switch's limits are
the lower of the two per frequency, and a motor never starts under the empty chair's start (its own turning threshold; a seated curve that begins
lower is cut there). The Switch's two bands' linear shares keep the empty run's on purpose: a linear share needs the amplitude ladder up to its top (where the response stops being linear), and the seated pass plays one amplitude, which cannot show that.

## Sonic target: the second controller system

Shaker settings have a **Controller system** choice: **Motor driven** (everything above: each part mixed for each motor; the default,
and what a profile or store written before the choice existed plays) and **Sonic target**. Changing it in a drive crossfades over
0.4 s (the pads' magnitudes are mixed; the Switch's old tones fade out, then the new ones in, as two systems' tones are not the same
frequencies). Each system keeps its own engine and traction levels (`seat_shaker_engine` / `seat_shaker_traction` and
`seat_shaker_sonic_engine` / `seat_shaker_sonic_traction`); the system is `seat_shaker_system` (`motor`, `sonic`), in the profile and
the app-wide store like the other shaker settings. Sonic target plays only where every open output has a model (a calibrated pad, a
Switch with its seated sweep); elsewhere Motor driven plays and the log says why.

Sonic target is two layers with a WAVEFORM between them, like an audio system:

- **The sound source** (`seat_shaker_sonic.Source`) knows no controller. From the synth's parts (the telemetry's reading, shared with
  Motor driven) it renders the waveform a bass shaker under the seat would play: the engine's firing order at the true firing
  frequency with the orders an octave and more below it down to the half crank order, wheelspin, lock-up and ABS at the tread
  frequency with sub-harmonics, the clunk and the surge at their own frequencies, slide and road as 30 to 130 Hz band noise. A
  shaker's band is 20 to 200 Hz (second order at both ends); a part's level is what is IN the band, so as the firing order leaves
  the band its lower orders carry the level by the band's slope (no order is switched). Levels rise in 10 ms and fall in 40 ms.
  The module's text says per game which channel drives each part.
- **Each part compressed on its own, in the source** (`seat_shaker_sonic.Dynamics`, the user's decision of 2026-12-09). Every
  part (the engine, each event kind, the road, the clunk, the surge) is compressed on ONE static curve in dB with a 6 dB soft
  knee before the parts are rendered and summed: the quietest engine (the engine's own low mark before the rev limiter's cut,
  followed down in 0.5 s and up in 30 s) arrives at the feel threshold (`Driver.threshold`, the makeup) and full scale at the
  top of the driver's line (0.8), so the ratio is the content's range over the rig's (about 2 on the stored calibration and these drives);
  under the knee the gain is the makeup alone, so a fade goes out to silence. Each part has its own detector (its level, 25 ms
  attack, 200 ms release) and the gain multiplies the part's level as it is now: a clunk's decay or the ABS's pulses keep their
  shape, an onset is played at the gain the part had before it (a transient kept), and nothing is shared, so an event never
  turns the engine down. The waveform leaves the source mastered to the rig's range; the driver's soft top is the ceiling only.
  Offline on three drives through the models (ACR 20261208-212822 180 to 300 s, RBR 20261207-183449 and FH6
  20261105-204107 120 to 240 s) the engine beside an event is the engine alone (median 0.0 dB; p5 down to -1.4 dB, all of it
  where the ceiling rounds an onset), the ceiling acts on 3 to 8 % of passes (median -0.1 dB, the worst -3.9 dB) and the
  played contrast of events (what the models predict at the seat) ranks with the telemetry's at 0.78 to 0.86. (The multiband compressor this replaced still ducked
  the engine 2 to 7 dB, as the engine and events share bands.)
- **The speaker driver** (`seat_shaker_driver.Driver`) knows no car and looks at nothing in the content: it is a speaker system that
  plays what it is sent. Its configuration is fixed when it is built, from the emitters' measured responses alone
  (`Driver.configuration`; `scripts/seat-shaker-driver-check.py` prints it):
  - each emitter is a fixed mechanical description: the Switch's two LRAs (sensitivity per frequency and side, the phase between
    the sides, the linear range; per actuator a low and a high channel of ONE tone each; where the two sides cancel at the seat the
    stronger plays alone, by the frequency, blended along it), the pad's ERMs (felt level over magnitude; a motor's speed is its
    level, so it plays a LEVEL and no pitch; the weak motor the levels under the strong motor's start);
  - a crossover network: the Switch's band is where its most is within 10 dB of its best (98 to 201 Hz with the fit of
    2026-12-09), under and over it the pad's; Butterworth ways (-3 dB at a point: the emitters' phases are not locked, so their
    powers add, and the ways are flat in power) as steep as the Switch's linear range ends: the lowest order (4 to 12) whose ways
    fall over the third of an octave outside each point at least as far as the Switch's linear range falls there, so content
    just past a point is never asked of the Switch in a larger share of its range than at the point. The fit of 2026-12-09 falls
    about 11 dB in that third of an octave on both sides, which gives order 8 (48 dB per octave). At 4th order the Switch was
    asked past its range at the band's edges (80 to 90 Hz and 210 to 230 Hz: up to -1.2 dB on a tone at 0.5); at 8th order
    these are within 0.5 dB and the felt level delivered over the three drives above has a median of 0.98 to 1.00 of what was
    asked (0.92 to 0.99 at 4th order). Its cost: the Switch's band is 6 to 11 ms later through the filters (group delay), and at full
    scale 100 to 150 Hz now rests more on the Switch, whose linear range there is about half (a tone at 0.8: -2.4 dB at 104 Hz,
    -3.9 dB at 120 Hz, against -1.6 and -2.8 dB);
  - per-emitter compensation: the Switch's amplitude is level / sensitivity up to its linear range, the pad's magnitude its
    curve inverted;
  - a pass is then only: waveform -> crossover -> emitters. The pad plays the felt level of its ways. The Switch's band is
    encoded as its two strongest components (a demodulator per tone, the frequency corrected by the demodulator's phase turning,
    a new tone found in a 48 ms window from which the followed ones are taken off), tones at their own frequencies with the
    band's felt level kept in them; a tone's amplitude follows in 2 ms and a tone let go fades out at its own frequency in
    15 ms. The four amplitudes sent (each side's low and high channel) then go through two one-poles of 4 ms each and move at
    most 28 per second (full scale in 36 ms), so whatever moves them (a side's weight along the frequency, a channel's edge, the
    cap, the two channels scaled under the actuator's range, a release) comes out as a ramp, and a channel let go rings out at
    its own frequency. On a 40 to 300 Hz glide at 0.5 beside a pad tone switching on and off no 5 ms pass moves one by more than
    0.14 (0.37 before); a tone's onset reaches half of its level in 20 to 30 ms (the crossover's delay counted). Noise is not told from tones, nothing is banned, and nothing is handed from one emitter to another by what plays.
    The level times the rig's most is what is asked; the soft top over 0.8 of full scale is the safety ceiling only.
  What an emitter cannot do in its band (the Switch's linear range is about half of full scale from 110 to 150 Hz) is not made
  up elsewhere: there the Switch plays at its linear range and the rest is not played. The
  user's crossover setting is Motor driven's; Sonic target's crossover is the configuration's. A real bass shaker would be
  another backend of the same `feed(samples)` interface.

Every hard rule (limits, duty guards, sag watch, start, kick, weak motor rule, load sharing, silence) is the output loop's and acts on
the driver's answer exactly as on Motor driven's (`seat_shaker_process.SonicStage` only replaces what is ASKED of the outputs). The
Switch's stored amplitude limits and the ceiling on an actuator's two bands together are put on Sonic target's sides there too
(`limit_side`), and an answer that holds a value that is no number drops the system for a second and builds it again (Motor driven
plays meanwhile).

`scripts/seat-shaker-driver-check.py [--rig both|switch|pad] [--wave FILE.npy]` tests the driver alone, offline: the configuration,
then waveforms (sines, two and three tones, a sweep, bursts, AM, noise bands, a tone in noise, any waveform of your own) through the
driver and its own models of the emitters, the predicted seat against what was asked, band by band. With the fit of 2026-12-09 the
whole felt level is within 0.5 dB on all of them but three tones (+1.1 dB) and a 180 Hz tone at 0.4 of full scale (+0.7 dB); in
the Switch's band a tone inside its linear range is within 1 dB (120 to 150 Hz), a noise band 110 to 150 Hz within 1.2 dB; what is
in the pad's ways (under 98 Hz, over 201 Hz) is played at the motor's own 24 to 43 Hz. The models are the stored calibration's (levels; the left/right phase only as
far as the 'both' sweep implies it) until a speaker suite record is fitted: `scripts/seat-shaker-calibrate.py --speaker-fit RECORD.npz`
writes the Switch's model (`seat-shaker-sonic-fit.json` beside the calibration, which is not touched; delete the file to go back):
each side's level per frequency as a person's (the jug's factors), the two sides adding in POWER where the record's left/right
phase ran free and by what 'both' measured where it repeated within 25 degrees. The record of 2026-12-09 (jug, 205 trials): the
phase was locked at 2 of 16 frequencies only, so both sides play nearly everywhere; two tones on one actuator keep their levels
(x0.95 to 1.19, 10.7 Hz apart and more) but the SAME frequency on both tones of one actuator cancels (60 mg against 167), which
the driver never does (two tones nearer than 16 Hz are followed as one). With that fit the driver's own prediction is 1:1 from
120 to 180 Hz (-0.4 dB at 120 Hz) and -18 dB at 80 Hz. The pad's model stays the seated calibration's (a jug moves its levels).

## The speaker characterization suite (`--speaker`, `--speaker-ab`)

`scripts/seat-shaker-calibrate.py --speaker [--phone URL]` measures every actuator as an EMITTER of one speaker system (`oversteer/seat_shaker_speaker.py`): the phone on the seat
reads the waveform they make together, so what is measured is each emitter's transfer to the seat as a waveform (amplitude AND phase on the three axes), not only its level. It is the
data the Sonic target mixer's emitter models are fitted from. It runs unattended, about 11 minutes, with a water jug on the seat in place of the driver and the phone under it; the
shaker must be off in the app. **It stores nothing in the calibration file, whatever is on the seat** (a jug is never a calibration): the raw phone record of every block, the plan, what
was played and every reading go to `~/.cache/seat-shaker-calibrate/speaker-<date>.npz` (rewritten after every block, so a run that stops keeps what it had; `--reanalyse FILE` reads it again
with today's code), every row to `latest.log`, and the terminal gets a short summary.

| Section | What is played | What is read |
| --- | --- | --- |
| `transfer` | Each Switch band (low, high) per frequency: one hold of left, left + right, right at ONE frequency without stopping the tone (the order drawn per repeat). Low band 41 to 80 Hz coarse, 100 to 200 Hz in 1/12 octaves, 226 to 320 Hz; high band 113 to 200 Hz and 226 to 640 Hz; at 0.9 or the stored limit | Each side's line and both, as complex amplitudes against one phase reference: the left/right phase and its spread over the repeats (within `PHASE_LOCKED`, 25 degrees: locked, it can be modelled; else free-running), whether both is left + right as waveforms (`SUPERPOSE`), both against the power sum, the transfer in mg per unit of amplitude per axis. Over 200 Hz (and over half the phone's rate) the level only: the tone folds, its phase is not used. Attack (10/63/90 %) and release (37/10 %) from the same holds' ends |
| `linearity` | Per side, band and frequency (127, 160, 180 Hz low; 160, 320 Hz high) a rising amplitude ladder in two holds (0.1, 0.2, 0.35; 0.5, 0.7, 0.9) | mg per step and its phase against the first; the amplitude up to which the level stays within 10 % of the low steps' line |
| `twotone` | One actuator's two tones: low alone, low + high, high alone (160 + 320, 143 + 180, 127 + 180, 160 + 170 Hz, and 180 Hz on BOTH bands), 0.5 and 0.45 | Each line's level with the other on, the intermodulation lines (f2 - f1, 2 f1 - f2, 2 f2 - f1, f1 + f2, the harmonics) in the middle segment against the first, and for one frequency on both bands whether the two add as waveforms and at what phase |
| `detune` | Both sides at one frequency, then the left one encoder step (1/32 octave) up for 0.75 s, then both in tune again | The beat's top and bottom (left + right in and out of phase), the left/right phase before and after (cosine law), against the turn the detune predicts: whether the phase can be STEERED by playing one side a step off for a moment |
| `padsum` | A Switch tone, then the pad's motor with it, then the motor alone (strong 0.6 and 1.0, weak 1.0); the strong motor, then both motors | How the levels add (power, amplitude, less, unclear where the two sums are within four spreads), whether the Switch's line changes while the motor turns, the motor's spin frequency. The ERM's phase is free-running: powers are expected |
| `erm` | Each motor's steps (strong 0.4 to 1.0, weak 0.75, 0.85, 1.0: 1.2 s) and steps between two drives while turning | Spin frequency and level per drive (the speed <-> frequency map), rise and fall of the level, the pitch track (level and Hz every 40 ms, in the record), the time the pitch takes to settle after a step |

**Order and repeats.** Every condition is played 2 or 3 times (`REPEATS`, `--speaker-repeats N`) and ALL trials are shuffled together (`--speaker-seed N`; the seed is printed and stored), so a drift of
the seat or the load falls on every condition alike. Every figure is a mean with its spread over the repeats. One run still ranks nothing against another run: jug runs differ by up to 2 x.
`--speaker-sections transfer,erm` plays only those; `--speaker-plan` prints the plan and stops (nothing is opened or played).

**Hard rules**, checked over the whole plan before anything is played (`validate`) and again at each hold: a run of drive at most 1.35 s (`HOLD_S`, under `MAX_ON`); a rest after it at least as long, 1.15 x
as long after a trial that drives the pad (`REST_PAD`); the weak motor 0 or 0.75 to 1.0; no Switch amplitude over the stored limit or `AMP_CEILING`, one actuator's two tones together at most `AMP_CEILING`; every
actuator's mean square over `DutyGuard.TAU` under 0.5 along the schedule as played; silence in a `finally`; every phone request bounded. The phone records one block of about 100 s at a time; each block is aligned by
its own schedule (strict, as the seated passes: a block that cannot be placed is not read and said, its record is kept), then by the Switch's own onsets (`onset_shift`: an LRA answers in about 3 ms, so the median
lag of its onsets is the alignment's error; the attack and release times are bounded by the envelope's 24 ms window and by this).

**Reading.** A hold's tones are fitted on the phone's sample times with one clock scale for the whole hold (searched within 3 %: the Switch plays about 1.4 % low), fixed by the lines that run on through several
segments; each segment's line is then read at that scale with nothing assumed between segments (`fit_lines`). Phases inside one hold share one reference, which is what makes the left/right phase and the superposition
readable without knowing a tone's absolute phase (its spread against the command is logged too: it says whether a tone's phase can be known from when it was started).

**Jug to person.** A jug is not a body: under it the pad reads more than twice as high, the Switch about as a person does. Every level is therefore also given as a person's, the reading times a factor per
actuator and band (`JUG_TO_PERSON`: pad 18 to 70 Hz x0.42; Switch 110 to 150 Hz x1.07, 150 to 200 Hz x0.84, 300 to 340 Hz x1.28), fitted from the same 120 s ACR replay (20261208-212822 from 180 s) played
seated and on the jug on 2026-12-09 (`--speaker-fit-norm SEATED.npz JUG.npz` fits it again from two `--replay` records: per second and band the level over its noise, the two aligned by their envelopes, a line
through the origin; quartiles of the per-second ratios 0.35 to 0.48, 0.90 to 1.49, 0.77 to 1.05, 1.09 to 1.40). The jug run is replay-20261209-205316 on the rebuilt jug setup (two runs on it agree within a few %;
an earlier setup with the phone moved varied up to 2 x and is not used). It is ONE pair of runs, and the 320 Hz band is the least certain (read through its alias, 2 mg and 9 s of it in the replay). Outside the fitted bands the nearest band's factor is used and said. The drive is never lowered for a jug (that would change the motors' behaviour, the
ERM's start for one). `--speaker-load seated` (or `empty`) gives the readings as read.

**A/B (`--speaker-ab A B --capture PATH [--start S] [--seconds N] [--speaker-rounds N]`).** Two builds or settings compared on a stretch of a drive (default 30 s, 3 rounds), interleaved A, B, A, B, ..., each play
through that variant's OWN shaker process (its `live_player`, with all its guards) in a process of its own, recorded on the phone play by play (`speaker-ab-<date>.npz`). A variant is `TREE[@key=value,...]`: a
source tree (`.`: this one) and settings beyond the app's (e.g. `.@system=motor` against `.@system=sonic`, or two worktrees). Per band (pad 18 to 70 Hz, Switch 110 to 150, 150 to 200, 300 to 340 Hz) it prints
each variant's level, B over A, the plays' own spread, and a verdict: `differs` only where the two means are further apart than twice the standard error the plays' own spread gives; otherwise `within the
spread`. Per kind of event it also says how many the seat shows, their peak, delay and contrast (the peak over the level before it, of
the events that showed; where some did not, the contrast over all of them as well), and the engine's level under events against
without. Nothing is stored.

A Switch that re-enumerates under the suite (the daemon's hang recovery binding its driver again) is waited for (`REBIND_SETTLE`),
its nodes are fetched again and the suite starts over once, as the calibration's passes do; the first attempt's record is kept.

Not verified on hardware yet: the suite and the A/B have run on a simulated chair only (`tests/speaker_fakes.py`: known complex transfers, locked or free-running phases, a knee, intermodulation, ERM motors
with a rise and a fall). Whether the Switch's two sides (and its two bands) keep a fixed phase to each other, and whether a detune steers it, is exactly what the first run answers.

## The seated engine check (`--engine-check`)

`scripts/seat-shaker-calibrate.py --engine-check [--phone URL]` is a seated baseline of what the shaker's engine gives at the body, for deciding how the engine should be
split between the pad and the two Switch actuators. Sit still on the chair with the phone under you (as in the seated calibration; the phone's address is `--phone` or the app's
setting; the Switch must be ticked, the pad is played too where there is one). It plays no calibration step and **stores nothing** in the calibration file; the shaker must be off.

What is played: the shaker's own engine synth (`Synth`, then `HdMapper.bands` / `pad_feed` / the pad's response curves, weak-motor rule and `share_load`: the same code the shaker's process
runs) offline on synthetic frames, at the app's settings (engine level, crossover, output strengths) and the stored calibration (floors, limits, curves, knees). The frames: rpm 900, 1500 ... 8000
in 12 steps at full throttle, and idle (900) at closed throttle (gear 0); no torque is sent, so the synth's generic torque curve is used; 4 cylinders (so the firing frequency is rpm / 30:
30 Hz to 267 Hz, inside `ENGINE_HZ`); `max_rpm` 8500, so 8000 is under the limiter's cuts, which a steady hold would average. Routing is today's: with a pad and the Switch both open the pad plays
what is under the crossover and the Switch what is over it. Each rpm is played in five configurations: the Switch's two actuators (`both`), the right only, the left only (the same per-actuator
amplitude as `both`, no compensation: what one side gives), the pad alone (its share of the mix), and the pad with both actuators (the full mix). A step that is silent in the mix (the Switch's share
at 900 rpm is nil) is not played. Not modelled: the pad's kick-start, the Switch's onset hold, the hand-back between outputs, the sag watch.

Since the engine law (above) the check plays the chain the shaker plays: 'both' is the two actuators with the engine as the law gives it (a tone of its own in the band,
the same on both), 'right' the engine as it is while an event takes the left (the right alone at the amplitude that makes up the loss: its mg against 'both' is the
split's cost, the aim being 80 % or more), 'left' the left at the amplitude of 'both'. `--engine-check --engine-legacy` plays the chain as it was (the engine at its own
pitch, 'right' and 'left' at the amplitude of 'both') for the same table before and after. The table's `played` column is the tone now (the compressed one), `fire Hz` the
engine's firing frequency. The rows at 7000, 7600 and 8000 rpm play the top of the band (about 184 to 190 Hz on the 2026-12-09 calibration, the rows over 178 Hz
resting on the sweep's aliased fits), which is what to read seated to see whether the top holds its level; the chain's crossover, band and onset are the app's, so with a pad the
low rows are the Switch's small share.

Hard rules, held in the plan (checked before anything is played, and again at each hold): every hold at most 1.4 s (under `MAX_ON`), a rest after it of at least 1.4 s (so the pad's motors rest at
least as long as they ran), the weak motor 0 or 0.75 to 1.0, no Switch amplitude over the stored limit or `AMP_CEILING`, silence in a `finally`. The phone is asked only to start, to
fetch and once for the stop (each with a timeout). The plan, its length (about 2 minutes 15, countdown included: a step where the pad or the Switch is zero is not played) and the app's settings are printed at the start, then the 5 s "sit still" countdown.

Reading: the phone's record is aligned by the schedule alone (`seat_shaker_phone.align_schedule`, strict; a record it cannot place is refused, never read on a controller's sensor). The rest noise
(high-passed over 10 Hz) over 4 mg refuses the run (you were not still, or the phone is loose). Each hold's level is the phone's high-passed RMS over the last second but 0.1 s, with the rest's noise power taken
off, counted from 3 x the noise (`<noise` under it; `moved` where the rest after the hold was over 4 mg). The table: rpm x configuration, the phone's mg at the body, with the firing frequency (physical and
as played), the amplitude per actuator, and a `*` where the played frequency is near the phone's Nyquist or its rate. The summary: right/both and left/both per rpm; the rpm where the right
alone is under 80 % of both; and, per rpm, what the right actuator's amplitude headroom (up to its stored limit or 1.0) could make up, assuming a linear response (which the calibration measured):
the right's mg times cap / amplitude, as a share of both. Raw record and schedule: `~/.cache/seat-shaker-calibrate/engine-check-<date>.npz`; `--reanalyse FILE` reads it again
with today's code and prints the table (nothing played or stored). Log: `~/.cache/seat-shaker-calibrate/latest.log`.

## Protection against hours of high output

Protection, not shaping: it acts in the shaker process after all mapping, changes nothing in ordinary playing, and
the log says every time it does something.

| | limit | basis |
|---|---|---|
| ERM motors, mean square of the drive over 30 s | 0.5 | published: the life of rumble-type vibration motors is tested and stated at 50 % duty at rated voltage (Precision Microdrives: 2 s on, 2 s off, about 1780 h mean time to failure for their 307-103; the usual industry test is 1 s on, 1 s off) |
| Switch actuators, amplitude | 1.0 per band | published: the encoding's steps from 1.025 up "are not safe for the integrity of the linear resonant actuators" (dekuNukem, rumble_data_table.md); the kernel stops at 1.003 (`joycon_max_rumble_amp`). The last step used is 0.981 (`AMP_CEILING`, `MAX_STEP`; the ladder asks 1.0, which encodes to it) |
| Switch actuators, amplitude per frequency | 0.7 of the amplitude from which the response is no longer linear | measured on the unit at calibration (above); the 0.7 is a choice |
| Switch actuators, response while playing | a lasting sag of 15 % (or 3 x the unit's repeat spread) | measured on the unit while it plays (below); the figures are choices |
| Switch actuators, duty | 0.5, each actuator alone (`seat_shaker_engine.HD_SIDE_DUTY`) | nothing is published: the part itself is not identified, and the kernel driver holds both bands for as long as a game's effect lasts. The 0.5 is the vibration motors' 50 % duty figure, borrowed: a choice. `seat_shaker_hd.DUTY_LIMIT` overrides it |

**The motors' duty, with the load shared.** `seat_shaker.DutyGuard`, one per pad motor: the mean of the delivered
level squared over about 30 s (heating goes with the square of the drive). Under 90 % of the limit nothing is changed;
above it a ceiling comes down from 1 to sqrt(0.5) = 0.71, and only a level over the ceiling is held to it, so a level
at or under 0.71 always passes and a motor is never taken under its start. Held at full from cold, the ceiling starts
down after about 18 s. The 30 s is a choice (no thermal time constant is published): every event of a few seconds
passes whole. The DualShock 4's motors are driven by its own firmware from the USB port it declares 500 mA for;
nothing the host sends can overdrive them, so only duration matters there.

Driving does reach that duty (with the shipped starts the strong motor's 30 s mean square peaks at 0.56 in ACR), so
what a guard takes off a motor is not dropped. With a calibration (`seat_shaker.share_load`):

1. the pad's other motor is raised until, by the two motors' measured response curves, the vibration delivered is
   what was asked for. Two vibrations that are not in step add as powers, so the other motor's response squared grows
   by what the held one's lost. It is never raised over its own ceiling, always rounded down, and a motor that is off
   is only started where what is missing is at least what it delivers at its start;
2. what the two motors cannot make up goes to the Switch's low band (`seat_shaker_hd.take_load`), at the frequency
   the telemetry gives that content (`seat_shaker.content_hz`: the firing frequency, the clunk's 32 Hz, a traction
   part's own; played at 41 Hz, the band's lowest, where it is under it), by the calibrated transfer between the two
   controllers (the Switch at full amplitude over the pad's strong motor at full, per frequency). Only while the
   band is silent, or while its own tone is within half an octave of that frequency (then it is added to that tone
   as power). While the band plays any other tone nothing is moved: merging the pad's rumble into the engine's tone
   would make that tone louder than the telemetry says;
3. what is still missing is missing: the log says how much ("protection reduces ...").

Nothing is added: the vibration delivered is never more than was asked for, and no tone is made louder than the
telemetry has it. The one change of pitch left is the pad's own second motor (step 1), which turns faster than the
strong one. Without a calibration there are no response curves and the guard only holds.

`scripts/seat-shaker-check.py` over thirteen of marth's captures (nine RBR, four ACR, about 2.4 hours), the pad beside
the Switch controller as the shaker routes them (each part split at the 80 Hz crossover: the pad's strong motor plays
the low share, its weak motor only what sharing gives it). No calibration of the real controllers exists yet, so the
sharing ran with a stand-in the script states: the motors' vibration with the square of their speed through the three
bursts measured on the chair on 2026-12-08 (the strong motor 101 mg at 0.45 and 277 mg at 0.70, about 600 mg at full
by that law; the weak 66 mg at 0.70, about 150 mg at full), the Switch equal to the strong motor at 80 Hz and rising
with the square of the frequency to 160 Hz. Only the three burst levels are measured. It shows how the sharing
behaves, not what this seat does. With the shared response curve (knee at 0.75 of the range and amplitude 0.67):

- The strong motor is on the straight line 75 % of its playing time (64 to 89 % per drive).
- In twelve of the thirteen drives no guard engages: the strong motor's 30 s mean square peaks at 0.15 to 0.43.
- In one ACR drive (20261120-160937) a guard is engaged 6.1 % of the playing time. Of that, the vibration is made up
  in full (within 3 %) 42 % of the time, the mean shortfall while engaged is 11.9 %, and 0.73 % of that drive's
  vibration is missing. The Switch takes load in 41 % of the engaged time. (With equal steps and the earlier stand-in,
  whose weak motor was half the strong one: 3.5 %, 59 %, 6.5 %, 0.22 %. Two things changed: the line is 12 % steeper
  than equal steps under the knee, and the measured weak motor is a quarter of the strong one, so it can take less
  (with the weak motor at half again, `--weak-full 0.5`, and the new curve: 6.1 %, 65 %, 4.9 %, 0.30 %).
  The curve alone, guards without sharing, same stand-in: the strong motor is held 0.39 % of all its playing time
  against 0.16 %, 6.3 % against 2.6 % in that drive.)
- What keeping the pitch costs (from the earlier stand-in, with equal steps): with the content merged into whatever tone the Switch's low band was playing (the
  rule before), the same drive was made up in full 77 % of the engaged time, with a mean shortfall of 3.9 % and
  0.13 % missing. The difference is vibration that is now left out, not played an octave or more up.
- Each motor's mean square over a whole drive is far under the limit: strong 0.06 to 0.26 (as with equal steps); the
  weak motor is silent but for the sharing (0.007 in that drive, 0.20 at its highest half-minute).
- The pad alone, playing everything on both motors without a Switch controller and without sharing: the guard held
  the strong motor 6.8 % of that ACR drive and nothing in the other twelve.

**The Switch's amplitude limits.** `HdMapper(limits=)` holds each band's amplitude under the calibrated limit at the
frequency it plays; `take_load` respects it too. The log says once when it first holds. How often it holds depends
wholly on what the sweep finds: where the response is linear to the top, never. If the response left the line from
0.8 at the 160 Hz resonance (limit 0.56 there, tapering to none at 80 and 320 Hz; an assumption, to see the cost), it
would hold on 21 to 35 % of the passes in which the Switch plays in those captures: the Switch spends much of a drive
near its resonance at a high amplitude. So a limit found there is worth a second look before it is trusted (a rattle
of the mount reads the same), and the 0.7 is the number to revisit. That figure is for the shipped floor of 0.5. With
measured floors the response curve ends at the limit of the frequency played, so the amplitude arrives there at
amplitude 1 instead of being cut off on the way (held on 0 % of the passes in the replay with the stand-in's floors).

**The Switch's own check while it plays** (`seat_shaker_hd.SagWatch`, fed by `seat_shaker_process.HdWatch`). A coil
that heats has more resistance (copper: +0.39 % per K) and delivers less for the same command. The shaker reads the
Switch's motion sensor while it plays, on the descriptor its Switch output already holds the node with: the output
grabs that node so no other program sees it, and a grabbed node gives its samples to the grabbing descriptor only (a
plain reader beside the running shaker gets nothing, as a probe on the hardware showed). The node's fuzz is 0
meanwhile and put back. Per second it sets the vibration the sensor saw (each axis high-passed at 10 Hz, second
order, so gravity and the driver's movements go) against what that second's commands should have delivered by the
calibration's response on that sensor. The sensor samples at about 200 Hz, so a tone folds; its power survives, but
one that folds near 0 Hz (180 to 220 Hz, an engine near 200 Hz, the high band at twice a 100 Hz carrier) is then taken
off by the high-pass. So what is expected is weighed by the filter's own gain at the folded frequency, with the
sample rate as measured, and a second in which less than a quarter of what was played passes the filter does not
count.
With someone in the seat the ratio is not the empty chair's, so it is compared with itself: per third of an octave
of the frequency played, the first 20 s that count are the cold figure. A second counts only where the Switch's own
part is 80 % of what the sensor should see (the pad's motors' part is known from the calibration's coupling) and
clears the sensor's noise.

A response that stays more than 15 % under the cold figure (about 40 K of copper; or 3 x the unit's repeat spread
where that is more) for 20 s is taken as heating, but only while energy went in: the mean square amplitude of the
last minute must be 0.1 or more. The amplitudes are then multiplied by 0.7 (half the heating), once, never further,
and are whole again when the response is back within half the threshold for 20 s.

A driver who sits differently lowers the ratio too, for good. The two are told apart by what the step does: half
the heating lets a hot coil cool, so its sag falls; the seat's does not. Three minutes after the step, a sag that has
not lost a quarter of what it was is taken as the seat's: the cold figures are learnt again and the amplitudes are
whole. That judgement can be wrong (a coil that settles, at 0.7, where it was when stepped), so the session's first
cold figures are never replaced and the sag against those is the bound: past twice the threshold (30 %) nothing is
learnt again, the amplitudes go to 0.7 whatever the newer figures say, and they stay there until it is back under one
threshold. `tests/test_seat_shaker_cal.py` runs both against a coil model (a first-order temperature that follows
the power in and lowers the response): a seat that passes a quarter less costs one step for three minutes, once; a
coil that would settle 22 % down is cycled between 0.7 and whole inside the bound; one at 35 % is held at 0.7 for as
long as it is played hard; one at 60 % is taken for the seat once and then held for good by the first figures. The
price: a change of the seat of more than 30 % keeps the amplitudes at 0.7 for the session.

While it is backed off, what the low band loses goes back to the pad's strong motor only where that motor, at the
magnitude it would get, turns within half an octave of the tone (its measured speeds; `hand_back`), inside the
motor's own duty limit; otherwise it stays missing. A motor cannot choose its pitch, and the Switch's lowest tone is
41 Hz, so this is rare. While the Switch is backed off it is given no load from the pad. All of it is logged.

It costs about 4 microseconds per pass (about 1 ms per second of playing, measured with a 200 Hz sensor stream; the
worst single pass 0.4 ms) and cannot hold the loop up: the descriptor is read without waiting. What it cannot do, and what is not known:

- it has not run on the hardware; none of its figures is a measurement of these actuators. Whether a seat with a
  driver in it keeps the ratio steady enough for 15 % to mean heat is the open question (the tests pass a wobble of
  10 % either way, and a lasting shift costs the one step above). The log's lines are the evidence the first drives
  give;
- a session that starts with the actuators already hot takes that as its cold figure;
- 0.7 is the only step: an actuator that keeps heating at 0.7 is not taken further down. Only a measured duty figure
  (`DUTY_LIMIT`) would do that;
- the captures hold no sensor data, so it cannot be replayed on them;
- where the pad's motors are most of what the sensor sees, it does not judge.

The alternative, if the first drives show it cannot tell heat from the driver: a soak at the end of the calibration,
chair empty, one moderate signal held for minutes with the sensor watching the sag, which would give the actuators'
thermal time constant and a duty figure for `DUTY_LIMIT`. It is not built: it heats the actuators on purpose, which
needs the user's say first.

## Recommended controllers

Each pad output and the Switch controller has its own strength, 0 to 100 % (percent only: 1 is 1 %) (default 100; `seat_shaker_strengths`, a JSON map keyed by output id: `hd`, `pad:NAME`, `pad:`; app-wide; a slider on the output's row in the window and on the web page, sent live like the crossover). It scales the requested amplitude after routing and before the feel floor / `ERM_START`, so any strength above 0 is still lifted to what is felt and 0 is silent; it is the level match between the two devices. The audio output has its channels' strengths instead.

A DualShock 4 (Sony 054c:05c4 / 09cc; any rumble pad works: Xbox-style, any FF_RUMBLE device that is not a wheel) for the
low end plus a Switch Pro Controller on its USB cable for the higher frequencies. Each kind has a reproduction range: an
ERM pad's heavy (strong) motor reproduces what is low (the gear change's 32 Hz clunk, the engine's firing frequency at low
rpm), its light motor is a rough band above; the Switch Pro's LRAs reproduce around and above 80 Hz (resonance 160 and
320 Hz; a 32 Hz clunk cannot be felt there, confirmed on the chair); the audio output reproduces everything.

With an ERM pad and the Switch Pro both open, the synth's content is routed by frequency through a Linkwitz-Riley
4th-order crossover (24 dB per octave: each side is -6 dB at the crossover and the two sum flat), 80 Hz by default, set
between 40 and 200 Hz (`seat_shaker_crossover`, app-wide with the other keys; a "Crossover" row in the window and on the web page,
shown only while a pad and the Switch controller are both ticked; it takes effect live, over the same socket as the other
settings, the pad's motor split moving with it) (`ErmMapper(split=...)`, `lr_weights`; `route_outputs`, from which outputs are open now): the pad plays the part under
it (its strong motor only; `route_magnitudes`), the Switch controller the part above it (`HdMapper.bands(..., route='high')`:
each component of the engine part weighted by the high share at its own physical frequency (the firing frequency before any fold or clamp, the clunk's 32 Hz, the surge's own), and each traction part by the high share at its own frequency: the tread frequency where a rolling tyre gives one, else the frequency the synth renders that part at (`TRACTION_HZ`: 38, 17, 14 Hz, noise about 65 Hz). The pad plays the same part through its filter, which keeps the low share of that frequency, so the two shares add up to one part and nothing is doubled. Each part's requested level is split linearly (HD: a x high share, pad: a x low share), each device maps its part through its own response (HD `feel`, pad `ERM_START`), and only the device with the smaller share (under 0.5) is faded after that, by `minor_fade`: 0 at a share of 0.1, rising smoothly to 1 at 0.3; the dominant device is never faded, so any event one device would play is felt on at least one of the pair, and a part sweeping the crossover enters without a step. The fade is per part, never per mix: `part_gains` gives each part (engine, clunk, surge, each traction part) its own gains for the low device and the high device (`Synth.render_parts` renders them apart). A traction part's gain is its share times its fade and bypasses the filters; the engine, clunk and surge waves are scaled by their fade and then go through the filters, which keep the share of their own frequencies. The ERM motor power is the sum of the parts' powers, so a quiet 30 Hz engine under a loud 500 Hz spin stays felt on the pad, and the spin is felt on whichever device carries it, including a Switch controller played as a plain pad (its weak motor). On the Switch controller's own path each engine component (firing, clunk, surge) is split by its own share, the linear levels are faded per component and summed, and the floor is held by the most-present component (floor x F + (1 - floor) x sum of the faded levels), so a faded minor component never dims the dominant one; a full mix is `feel()` of one level, as before. A step of the pad's or the Switch controller's own onset (the ERM floor to `ERM_START`, one quantum) remains where a part fades through it. The crossover glides to a new setting at one octave per 0.5 s (state kept), so a big jump does not drive the strong motor through a transient). The two cover the whole range, so nothing falls to the closest device; if one is lost
the other plays the full mix again at once. A single output, or several of one kind (two pads), keeps the full mix, and the
audio output always gets the full mix. Nothing is invented: timing, size and frequency are the synth's, only which device
plays which part. What each alone does: the pad alone plays everything its two motors can (no pitch, no content over ~80 Hz
but as power in the weak motor); the Switch Pro alone plays the engine and traction well and the clunk and low firing
frequencies only faintly.
