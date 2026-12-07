# Seat shaker: what a real car puts through the seat

The rule: reality is the baseline, and only what the telemetry shows happened is played. An event's frequency band (what a
transducer can reproduce) may come from physics; its timing and size must come from the data. Every part below carries
an evidence class:

- **delivered**: the game sends the quantity that is the event (or its trigger and size).
- **derived**: computed from channels the game does send (named).
- **assumed**: a constant pattern that is not in the data. Listed in the last section; none removed yet.

Channels (decoders in `oversteer/telemetry_formats.py`): **ACR** (bridge v5, ~330 Hz): rpm, gear, clutch, throttle, brake,
wheel_rot, tyre_slip_ratio / angle, tyre_load, susp, contact_normal, vibrations (kerb, slip, g, abs), abs_active, tc_active,
accel, vel. No torque. **RBR** (~510 Hz): rpm, gear, clutch, wheels_speed (the speed the wheels read: wheelspin included),
susp, susp_vel, susp_forces (rollbar, spring, damper, strut), tyre_load, accel, ang_accel. No torque. **FH6** (~60 Hz, 32 in
the files): rpm, max_rpm, gear, clutch, torque (noisy sign), power, cylinders, slip_ratio / angle (normalised), wheel_rot,
susp, susp_norm, rumble (per wheel), surface_rumble, accel, abs flag not sent.

## Zones

Two transducers, one stereo amplifier: **seat** and **pedals** (floor and pedal base). Each event is routed by where a real
car puts it. The weights (seat, pedals) multiply each part before the zone's sum; the mono mix (the pad and HD outputs,
and an audio channel set to "both") is the parts at weight 1, exactly as before zones.

| Part | Seat | Pedals | Why |
| --- | --- | --- | --- |
| Engine (firing, lope, limiter cut) | 1.0 | 0.5 | the engine mounts carry it to the seat rails; the floor and firewall carry less of it |
| Shift / lash clunk | 1.0 | 0.5 | the torque step goes through the gearbox mount and the floor tunnel; smaller at the pedals |
| Driveline surge | 1.0 | 0.3 | a body-pitch mode: felt in the seat, little at the floor |
| Wheelspin | 1.0 | 0 | tyre and driveline shudder reaches the seat through the body |
| Sliding (scrub) | 1.0 | 0 | tyre noise through the body |
| Road, kerbs, bumps (surface rumble) | 1.0 | 0 | wheel input to the body |
| Lock-up judder | 0.4 | 1.0 | the brake's judder returns through the pedal; some reaches the body |
| ABS pulsing | 0.25 | 1.0 | the modulator pulses the pedal itself |

## Inventory

| Candidate | Physical origin and what the seat feels | Channels (ACR / RBR / FH6) | Status |
| --- | --- | --- | --- |
| Shift quality | engagement of the new gear while the engine is not at its input rpm: a clunk (impulse, 20-40 Hz, 50-150 ms) grown with the rpm mismatch and the torque passed, then a driveline torsional surge (3-6 Hz, 2-3 cycles, ~0.5 s) on a rough one | rpm, gear, clutch, throttle, wheel speed (all); accel for the surge (ACR, RBR; FH6 rings no more than the road); torque (FH6) | **in synth** (`seat_shaker._Shifts`): derived |
| Missed / slow shift | gear 0: no drive torque, the revs flare or fall, the clunk when a gear engages | gear 0 time and rpm against the new input rpm (all) | **in synth**: the neutral dwell unloads the engine; the flare is in the mismatch at engagement |
| Driveline lash on throttle reversal | slack in the splines and diff taken up: a clunk and a small surge, ~2-8 Hz | drive torque sign: torque (FH6) or throttle; accel to show it happened | **in synth, gated by the data**: plays only for a game whose reversal windows ring more than its road (`_Shifts.rings`); see the measurements below |
| Clutch bite judder, stall | a slipping clutch's stick-slip (10-20 Hz) while the clutch is between engaged and released with load; the stall's lurch | clutch + rpm + speed (ACR, RBR); no judder channel | **not delivered**: no channel shows the stick-slip |
| Launch | clutch dump or rpm hold + wheelspin + squat | covered by shift engage, wheelspin, accel | covered (no separate event) |
| Bumps and road texture | wheel and suspension velocity into the body, 2-30 Hz | susp (all); susp_vel, susp_forces, tyre_load (RBR); tyre_load, susp (ACR); surface_rumble (FH6) | surface_rumble **in synth** (FH6 only); **to build, 1st**: suspension velocity and strut load for ACR and RBR |
| Bottoming on the bump stops | travel at its end: a hard hit, broadband, 10-60 Hz | susp against its learnt range (ACR, RBR); susp_norm at 1 (FH6) | **to build, 2nd**: travel at its learnt end with velocity |
| Landings, airborne | the loads go to zero, then a vertical impulse at touchdown | tyre_load (ACR, RBR); contact_normal (ACR); none for FH6 (susp_norm instead) | **to build, 3rd** (with bottoming) |
| Kerbs, rumble strips | periodic wheel impacts, 20-80 Hz at speed | vibrations.kerb (ACR); rumble (FH6); susp velocity (RBR) | **to build, 4th**: ACR's kerb channel, FH6's rumble, RBR by susp velocity |
| Collisions | an acceleration spike | accel, vel (all) | **to build, 5th**: peak above the road's running level |
| Gravel / surface | broadband noise from the surface | surface_rumble (FH6); contact_normal and slip (ACR); none for RBR | partly in synth (road noise, FH6); rest follows bumps |
| Wheel hop | a driven axle's 10-20 Hz bounce under power or braking | tyre_load oscillation (ACR, RBR) | **to build, 6th**: only where the load shows the oscillation |
| Gearbox whine (straight-cut, dog box) | gear-mesh tone at rpm x teeth, hundreds of Hz | none (above the transducer's band, no channel) | **not possible** |
| Rev limiter | fuel and spark cut at the limit | rpm against max_rpm (ACR, FH6) or the learnt limit (RBR) | in synth |
| Engine | firing at rpm x cylinders / 2 | rpm, cylinders (FH6), torque (FH6) | in synth |
| Traction parts | wheelspin, lock-up, ABS, sliding | slip (all games, see `seat_shaker.py`) | in synth |

## Existing parts: evidence

| Part | Evidence | From |
| --- | --- | --- |
| Engine frequency | derived | rpm x cylinders (FH6 sends it; else 4 assumed) / 2 |
| Engine amplitude | derived | torque (FH6) or throttle x a torque curve |
| 2nd harmonic of the engine | assumed | a fixed 0.4 share |
| Idle lope | assumed | 2.7 Hz and 28 % depth |
| Rev limiter cut | derived / assumed | detected from rpm and throttle; the cut rate of 11 Hz and the 15 % residual are assumed |
| Shift clunk size | derived | rpm mismatch, torque or throttle, clutch release speed |
| Shift clunk frequency (32 Hz) and decay (110 ms) | assumed | a pattern chosen for the transducer's band |
| Surge size | derived | the game's acceleration band after the shift |
| Surge frequency (4.5 Hz) and decay | assumed | a pattern in the 3-6 Hz range of real cars |
| Lash clunk | derived | throttle / torque reversal, and accel ringing beyond the road |
| Wheelspin | derived | slip against the tyre's peak |
| Wheelspin 38 Hz | assumed | a fixed frequency |
| Lock-up | derived | slip under braking |
| Lock-up 17 Hz | assumed | a fixed frequency (the lock-cycle rate is measured for the HD output only) |
| ABS | delivered (ACR flag) | abs_active; 14 Hz pulses assumed |
| Sliding | derived | slip angle against the peak; the scrub noise is assumed |
| Road | delivered (FH6) | surface_rumble (noise assumed) |
| Peak, unit and radius constants (PEAK_RATIO, PEAK_ANGLE, nominal 0.33 m, ENGINE_PEAK, TRACTION_PEAK) | assumed | the scale of the units |

**Assumed, to decide with marth:** the 2nd harmonic share, the idle lope, the limiter's cut rate and residual, the clunk (32 Hz,
110 ms), surge (4.5 Hz, 0.45 s) and wheelspin / lock-up / ABS carrier frequencies, the scrub noise, the default cylinders.

## Shift measurements

`scripts/seat-shaker-check.py`, six captures (ACR 2 cars, RBR 2 runs, FH6 2 drives), 2026-12-07. Gear ratios learnt per gear
(rpm per m/s of the driven wheels' speed), plausible in every capture: RBR 106 427, 293, 216, 168, 136 (steps 1.45, 1.36,
1.29, 1.23; identical in two runs); ACR Skoda 439, 311, 229, 173, 139 and Audi 322, 214, 161, 130, 111 (steps falling
from 1.5 to 1.17); FH6 309, 199, 149, 117, 100, 90 (steps 1.55 to 1.12). A first gear with few samples (FH6: 22, 13) is
poor, since a car is rarely over 3 m/s in it.

| Capture | Shifts | Classes | Rang beyond the road | Lash clunks |
| --- | --- | --- | --- | --- |
| ACR Skoda | 216 | clean 34, rough 170, missed 4, unblipped 4, flat 2, engage 2 | 114 | 167 |
| ACR Audi | 147 | clean 62, rough 54, unblipped down 27, missed 1, engage 3 | 17 | 75 |
| RBR 106 (a) | 105 | clean 56, flat 45, missed 2, engage 2 | 7 | 19 |
| RBR 106 (b) | 180 | clean 101, flat 73, over-rev 1, rough 1, missed 1 | 5 | 6 |
| FH6 (long) | 520 | clean 258, flat 186, rough 44, over-rev 28, unblipped 3 | 164 | 319 |
| FH6 (short) | 47 | clean 18, rough 15, flat 9, unblipped 5 | 12 | 51 |

Clunk plus surge amplitude (x ENGINE_PEAK, a firm shift today is 0.9): median 0.50 to 0.87 per capture, maximum 1.67 (worst
about 1.8x the old thump). 'Rough' is the engine's rpm more than 250 rpm or 7 % away from the new gear's input rpm 40 ms
or more after the change; it dominates ACR, whose gear index changes before its rpm settles.

Does the data show the shunt? The band of the longitudinal acceleration (1.5 to 7 Hz) in the 0.4 s after a shift or reversal,
against the same band's peak over random 0.4 s stretches of driving (median, m/s2):

| Game | Road | After shifts | After throttle reversals |
| --- | --- | --- | --- |
| ACR | 1.2-1.3 | 2.9-4.2 | 1.7-1.8 |
| RBR | 0.8 | 1.9 | 1.1 |
| FH6 | 0.3 | 0.4 | 0.5 |

ACR and RBR show clear shift transients; ACR's reversals only just (so few pass the test of 1.6x the road); RBR's reversals
and FH6's shifts and reversals are within the noise by this measure, yet the per-game test (`rings`) lets FH6 through for
some windows. Caveat: the band-pass of a plain step in acceleration (a real torque cut or a lift) also responds, so the
test cannot tell a ring from a step; both are a driveline event the game's physics shows, but the surge's 4.5 Hz
oscillation itself is assumed.
