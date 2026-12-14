# Changelog

## 0.18.0 — 2026-12-14

Summary of this release. The detailed notes of everything since 0.18.0-rc3 follow it.

### Steering force (FFB)
- 1:1 force mode is the default: the torque at your hands is played 1:1 up to a point read from your wheel's calibration, eased into the wheel's limit above it, the same for every car.
- Forza Horizon answers faster (about 12 ms less lag at the yaw acceleration), and a released wheel no longer oscillates on a straight.
- Settings the wheel calibration can determine are Auto by default, with the chosen value shown and an "Auto" box to override: soft clip, friction compensation, column damping, and the "1:1 up to" point.
- The wheel calibration has a gear-backlash step (about 20 s, hands off) that tells a gear-driven wheel from a belt one and sets the gear guard.
- "Match the car's rotation" for RBR, ACR and Forza Horizon.
- The car's steering wheel diameter follows its class (rally 350 mm, road 370 mm).

### Seat shaker (off by default)
- Motor driven (the default) is better: 1:1 engine pitch, engine order, headroom compression, clunks at gear changes, crossfaded modes.
- New under "Controller system": Sonic target, which makes the waveform a bass shaker would play and has all the controller motors reproduce it together.
- Calibration is done seated, with a phone running phyphox on the seat.

### Also
- Data view in Telemetry: browse every run, stage PB history, replay in Live, car totals.

### Details since 0.18.0-rc3

### Countersteer FFB (steering stability)
- Forza Horizon: a released wheel no longer oscillates on a straight (4-4.5 Hz, 5-8 deg at 21-41 m/s on a G29). The centring stiffness about where the wheel sits (the tangent of the force against the wheel angle, from the car's own slip law, read at the slow operating point) now goes to the driver's local aligning spring, which acts on the wheel's position in its own ~12 ms loop; the telemetry path (35-50 ms on FH6) keeps the rest, so the steady force is unchanged. The spring now points at the slow operating point (the telemetry's wheel angle over 0.2 s) instead of the zero-slip angle, for every game: it is linear about where the wheel is in a corner too, and a spring the driver does not render leaves the force whole. The spring and the budget work on the wheel's measured position (full resolution, read where the game read it), not the game's steer channel: Forza's has 255 steps, a detent and a small limit cycle of their own. The stiffness fades out over the last of the steering before the lock instead of stepping off there.
- A passivity budget for the stiffness that stays in the telemetry loop (over the driver's k_limit, or while the spring is held off): above half of the wheel's own calibrated damping over the loop's delay it plays the wheel angle one delay ahead, so it adds no negative damping and nothing changes in steady state.
- Forza Horizon: the yaw acceleration is no longer counted twice in the fast part of the front force (the front slip's changes are the front force already), and the front slip's relaxation lag steps exactly (at a 60/s packet it had all but vanished).
- Forza Horizon: the front slip angle is played as the game sends it, with no relaxation lag of our own: the game's channel already carries it (it lags the slip the car's motion gives by about sigma / V, and the game's own force follows it with none), so ours counted it twice (18 ms at 80 km/h, up to 0.1 s at walking pace).

### Countersteer FFB (Auto from the calibration)
- Settings a calibration can determine are Auto by default, shown with their chosen value and an "Auto" box to override (saved profiles move once, `countersteer_schema = 3`: a value still at its old default becomes Auto, a value you set stays).
- Soft clip: Auto is the knee of the stored torque curve (where its slope falls under 0.7 of the mid-range median, about 90 % on a G29), the point the usable limit is read at. Friction compensation: Auto is half the live friction (the driver's re-identification, else the stored one), never more than 0.8 of the lowest directional breakaway torque. Column damping: Auto adds what the wheel's measured own damping leaves of a real column's 0.17 Nm s/rad at the hands (none on a G29).
- The wheel calibration has a backlash sweep (about 20 s, hands off, the same forces as its other steps): pushes after a same-side and after a reversed hold, the extra onset time of the reversal is the backlash. It sets the result's `pathway` ('gear' where a reversal is late by 2 ms and twice the scatter, else 'belt') and, for a gear drive, the gear guard's flip and band (Auto flip). The guard is on only for 'gear'.
- "Match the car's rotation" switches: RBR (exact, twice the car's steering wheel lock) and ACR/Forza Horizon (estimated: the learnt road-wheel lock times an assumed ratio, labelled so); the estimated range is written once per car, only while stopped with the wheel near the centre (each range write resets the driver's dynamics for 100 ms); switching it off puts the profile's range back.
- Friction compensation Auto applies (half the live friction, the stored one until then) and its cap is now 0.8 of the torque at the lowest directional breakaway (it was the median of all).
- The car's steering wheel diameter is Auto by class (rally 350 mm, road 370 mm; Forza keeps 375).
- The "1:1 up to" row shows the computed point in the real mapping ("Auto: 75 % (2.32 Nm), from the wheel calibration"); the knee slider only in the knee and classic mappings.

### Countersteer FFB (force latency and 1:1)
- Saved profiles move once (marker `countersteer_schema = 2`): a steering mapping still at the old default `knee` becomes `real`, a gear flip still at the old default 15 becomes 10; a value you set yourself stays.
- 1:1 mode is the default steering mapping: the torque at your hands is played exactly 1:1 up to a knee at 82 % of the wheel's usable limit (read off the stored wheel calibration's torque curve, 92 % of the peak on a G29, or the "Usable limit override" you set) and eased into the limit above it (a tanh that approaches the limit and never reaches it), the same for every car; no per-car compression and no hard clip at a car's p99. "Match torque at the wheel" plays the car's torque instead of the force at the hands. The FFB tab shows the limit, its source and the share of your last drive played exactly 1:1. The older mapping stays as `countersteer_mapping = knee`.
- Gear guard: flip 10 % (a crossing of about 8 ms: 7.5 FS/s, band 4 %); it is on only for a wheel whose calibration measured the gear pathway. The driver still plays its latching stage; a continuous crossfade form is specified in `ffb_gear.Crossfade` (tests only) for a later driver change, which would allow a flip of 6 %.
- Forza Horizon: the yaw acceleration is a backward difference (not the central difference a packet late: about 12 ms less FH6 lag at the yaw acceleration, 2 ms end to end on the replay). The output filter has an optional faster attack and slew that stay off (2 ms for +0.003 of high-frequency noise); a compensation of the game's 110 ms yaw lag from the steer channel is in the code but off.
- ACR: the load relaxation lag is capped at 20 ms (was up to 100 ms at walking pace).
- After a soft hand-back (a gap or rate dip that lasted) the same car takes over again after 0.1 s and glides in over 0.3 s (was 2.5 s and 2.5 s); a car change, a refused fit or a real stall keep the long wait.
- The texture carries on through a frame hitch up to 250 ms (filters restarted, ramped back in over 0.15 s) instead of going silent for 0.4 s; a sample missing its channel holds the last force 20 ms and eases it out over 30 ms instead of dropping to 0; RBR's landing gate returns in 10 ms.

### Seat shaker (off by default)
- Calibration needs a phone running phyphox strapped to the seat (the absolute reference for every level; the controllers' own sensors keep the check, timing and silence). The address (private-network IP, plain http) is given with `--phone` or stored in the app's settings (`seat_shaker_phone`); without one calibration refuses and the shaker runs on shipped best-guess defaults. The Switch Pro's crossover now comes from where it is measurable over the strong motor's range, neither controller is turned down to the other's ceiling, and a silence is repeated once after a short gap. See "The phone on the seat" in docs/seat-shaker.md. The calibration reads every level on the phone live (the controllers' sensors through a per-run factor where it cannot see), chooses each output's 1:1 share of the response curve from its measured linear capability against the 99th percentile of what RBR and ACR ask of it, keeps the crossover calibrated until you set one, and measures the Switch's single pulses.
- Seat-shaker calibration reads the phone's accelerometer over its Nyquist frequency (fitted at the true frequency): the Switch's response per actuator (left, right, both) over 40 to 340 Hz, the top of its amplitude ladder (1.0) per side, and the DualShock's motor pitch and its settling time; tones within 12 Hz of half the phone's rate or 20 Hz of its rate are refused (and not played).
- Seat-shaker calibration measures the DualShock 4's motors as a system with the phone (rise and fall times, delay, an inverse that overdrives to rise faster and coasts to fall faster) and learns, per rhythm rate (2 to 8 Hz), the lead and gain with which the inverse tracks a vibration rhythm best (about 100 s more; a resonant mount is handled through the measured seat response, rhythms never above its peak drive; stored, not yet used by the synth).
- Seat-shaker calibration has a seated pass: `scripts/seat-shaker-calibrate.py --seated`, started once you sit down (needs the empty-chair calibration and the phone), plays the Switch's per-side sweep (1/4 octave, 40 to 340 Hz) and the pad's ladder at drive levels for about two and a half minutes and stores the seated response beside the empty chair's; the shaker then maps what is felt (floors, response curves, linear share) by the seated response and keeps the stricter of the two limits. See "The seated pass" in docs/seat-shaker.md.
- Seat-shaker calibration is made seated, once: `scripts/seat-shaker-calibrate.py` checks and calibrates with you sitting still (the interaction pass stays as measured chair-empty) on the chair (plan printed, about 6 minutes, "sit still, feet down, hands off; starting in 5 s"); the check accepts a driver (a motor the body damps on the controller's own sensor is no FAIL where the phone reads it), the pad's weak motor is never driven between 0 and 0.75, and the chair-empty run is `--empty` (a developer's diagnostic). Seated, the feel level is an absolute 10 mg at the body (the phone between body and seat: equal phone mg is equal felt; not the bare seat's 100 mg) and the stored curves are in the shaker's units. Fixes the first hardware seated pass reading almost everything as unseen: the phone's record was aligned by correlating a damped controller sensor with a free clock scale (+0.46 %, half a second out); it is now aligned by the run's own drive schedule (refused where the schedule does not say; to 0.1 ms on a real recording). Every seated pass saves its raw phone record to `~/.cache/seat-shaker-calibrate/seated-*.npz`, and `--reanalyse FILE` reads it again (`--store` stores). See "The seated calibration" in docs/seat-shaker.md.
- Seat-shaker motor model works on the seated calibration: its own ladder is the seat's response, the fit allows a recording's alignment error as a delay under 0, a motor too faint on the phone (the weak one) is refused said instead of fitted to a bound, rhythms go up to 10 Hz, and each rate says what plain on/off and a short full-power kick make of the beat against the felt level (the pad can only coast down, about 0.4 s); `scripts/seat-shaker-calibrate.py --erm-model` runs that step alone (about 2 minutes).
- Engine and traction rumble from telemetry for any game: through a controller's rumble motors, or as a sound for a tactile transducer (bass shaker) on any sound output, with advice on which transducer suits the seat.
- Switch Pro controllers play HD rumble: engine pitch on the low band and traction as pulses around the actuators' resonance, with the lock cycle felt on braking.
- Several outputs at once: a checkbox per output found, each opened (and lost) on its own; older single-output settings still read.
- Without the proxy service, a pad you tick by name is held while the shaker uses it: games get no buttons or sticks from it (Steam can still see it through its raw device; the app says so). A mounting tip shows how to fix it to the seat.
- Seat-shaker controllers are hidden from everything but Countersteer: every pad output (the default first pad is taken by name once the shaker is on) and the Switch Pro becomes root-only like a combined-device source, including its touchpad and motion nodes, and the desktop ignores it; the proxy service opens it for the shaker (the Switch Pro's raw node stays with the service, which passes only rumble packets), over Bluetooth as on the cable, and the shaker lights it only while it plays. Another controller of the same model keeps its buttons but loses its raw HID node; the Devices tab says so. Ticking one asks for the administrator password once (never while a game runs); replug the controller once afterwards. Without the proxy service the shaker plays as before and the output's light says "visible to games: proxy daemon not running".
- The pad (beside the Switch controller or alone) plays wheelspin, lock-up and a slide apart, each by its own slip with the car's own rhythm: spin follows the driven wheels' slip (the weak motor joins in its top quarter only, 0.75 to 1.0), lock the locked wheel's slip, a slide the sliding axle's load hop; only the strongest plays, and the Switch keeps its engine bands while a pad carries the event.
- A device chosen as a seat-shaker output is never folded into the combined device (a stored spec listing it drops it), and the Devices tab shows it unticked as "Used as a seat shaker"; a rumble pad is never carried into a regenerated combined device, only an explicit tick adds it.
- A DualShock 4's strong motor starts at 0.45 instead of 0.20 (measured on the chair: 0.35 is the first step that turns it, 0.45 to 0.80 is felt); other controllers and the weak motor keep 0.20.
- The engine's idle response no longer fades after a stall, a bog or a clutch dip: where the game sends no idle rpm (RBR), the idle is learnt from settled idling only (throttle off, standing or out of gear, a steady rpm; 900 until one is seen, reset on a car change), not as the lowest rpm ever seen.
- The Flatpak now has sound access (`--socket=pulseaudio`) for the audio output.
- Gear shifts and throttle reversals are felt from what the data shows: every gear change plays a small fixed clunk at the change (no causal size estimate tracks any game's own jolt; a per-game table and `scripts/seat-shaker-table.py` switch one on only if it validates), and a driveline surge and the lash clunk play only for a game whose acceleration measurably rings after them (none of ACR, RBR or FH6 does); the audio output is stereo with a zone (seat, pedals, both), a strength and a Test per channel, and Swap. Each output has a status light (green: detected and open, amber: detected but not open, with the reason in the tooltip, grey: not connected) in the window and on the web page, updated within about 2 s of plugging or unplugging, also with the shaker off. The Switch Pro's HD rumble amplitudes are mapped above a per-frequency feel threshold (0 stays silent; timing, frequencies and relative sizes unchanged; default 0.5 until measured with `scripts/hd-feel-ladder.py` on the chair); with a pad and the Switch Pro both chosen the synth is routed by frequency through an adjustable crossover (80 Hz by default, 40 to 200; the pad: under it, the clunk and low engine; the Switch Pro: above; each part split by its own frequency, never doubled), and each controller has its own strength (0 to 100 %), see "Recommended controllers" in docs/seat-shaker.md. Inventory and each part's evidence: `docs/seat-shaker-physics.md`.
- Calibration from the controllers' own motion sensors: "Calibrate shaker (chair empty)" on the seat shaker page (or `scripts/seat-shaker-calibrate.py`) plays short test signals and reads each controller's accelerometer and gyro. It measures each rumble motor's start, response and spin-up, the Switch Pro's response and floor per frequency, the crossover where the two deliver the same, the strengths that match them and how much each reaches the other's sensor, per controller (by its address); about three minutes. The shaker then plays each motor from its measured start through its measured response (equal steps of delivered vibration), uses the measured floors, sets the crossover and the strengths once (both stay adjustable), and sends the gear-change clunk to the Switch Pro where the pad's motor is measured too slow for it. Later runs flag a motor whose start or response has drifted, and a Switch Pro whose response or amplitude limit has. How each controller sits (its gravity vector) is stored: one that sits more than 5 degrees differently is reported as a moved mount that needs this new calibration, not as wear; vibration is measured on all three axes together, so the controllers may hang at any angle. The proxy service hands out the hidden motion-sensor nodes read-only, and nothing else: install it again once from the Devices tab. See "Calibration" in docs/seat-shaker.md.
- Protection of the shaker's controllers. Rumble motors: each is kept at the duty the makers' life tests use (a mean square of half of full drive over about half a minute); when a motor nears it, its load is shared, not dropped: the pad's other motor and the Switch Pro's low end play what it cannot, by the calibration's measured responses, so the seat gets the same vibration; the Switch plays it at the frequency the telemetry gives it and never merges it into another tone, and what cannot be made up that way is left out and logged. Switch Pro: no amplitude over 1.0 is ever sent; the calibration finds, per frequency, the amplitude from which its response stops being linear and the shaker stays at 0.7 of it; and while it plays, its own motion sensor checks that it still delivers what it did at the start of the session: a lasting sag after hard playing is taken as heating and it is backed off one step; a sag that stays is taken as a change of the seat and learnt. Events and ordinary driving are untouched. See "Protection" in docs/seat-shaker.md.
- Every shaker actuator starts where it delivers 100 mg at the seat (the least that is felt), measured by the calibration with both controllers' sensors on one scale (each by its own reading of gravity). Above that every calibrated actuator plays through one response curve: the same amplitude is the same vibration whichever controller plays it, a straight line for most of the driving and a soft bend above it up to each actuator's most, so big events still differ and nothing clips. Calibrate again after this update (older calibrations are not read).
- Switch Pro: rumble packets are sent no faster than the kernel driver's own limit (every 20 ms, was 12.5), and the proxy service notices a controller that stopped answering and brings it back by itself (only while it is hidden from games), then checks it is hidden again. Install the proxy service again once for this.
- Shaker calibration: a reading counts only at ten times its sensor's noise. Gentle steps were under that on the hardware, so the check and the calibration now step up to the levels a drive plays, log every reading's SNR, and call anything under it "not measurable at this level" instead of storing it. `scripts/seat-shaker-calibrate.py --replay` plays a recorded drive through the shaker's own process and measures what the seat got, second by second and event by event.
- Shaker calibration starts with a 35 s check (sensors, each actuator in steps, the Switch's real path, silence after each step, hiding, lights; PASS or FAIL per item) and only goes on if it passed; `scripts/seat-shaker-calibrate.py --check` runs it alone, an interaction pass (about 3 minutes, every burst three times in a random order) then measures how the ERM pad and the LRA controller add, beat and line up in time and whether a kick-start helps each motor, and the shaker uses it (summing law, the LRA's start held back when a motor starts from off, the light motor filling in, the kick). Verified on hardware so far: DualShock 4 + Switch Pro on USB only.
- Seat shaker: a rumble pad's motors now stop when asked. A zero magnitude uploaded just before the stop could leave them running at their last level.
- RBR: the sliding rumble works. RBR sends no slip angles, so it is derived from the car's own motion (sideways speed, yaw rate and steer against the assumed wheelbase and the car table's lock), as the worse of the two axles; the same derivation tracks ACR's sent slip angles (r2 0.96 to 0.999).

### Steering force
- ACR: wheel hop and road-mesh jitter on rough gravel no longer make one-sample spikes at the rim: the front tyres' force follows the load through the tyre's relaxation lag, while slip-driven changes pass at once (rim spikes of 0.25 Nm or more on a Greece gravel drive: 21 a minute before, 0.8 after).
- RBR: brake pull from pedal pressure and each wheel's load, with the car's own scrub from ACR (else 30 mm). FH6's brake pull and front-drive torque steer were tried and left off: FH6 sends no wheel loads, so its brake pull estimate stays too weak to feel (0.006 Nm), and torque steer needs the differential type, which no game sends.
- RBR and FH6: impacts no longer flip the force; the tyre forces stay inside what grip and load allow. FH6's inferred force is smoother (about 10 % fewer steps at the rim, same level).
- Tyre trail past the peak follows ACR's table per grip: the trail fades with the grip in use, then with slip past the peak. ACR cars play their own learnt scrub.
- Parking speed (RBR, FH6): the weight at the wheel is played as friction from the tyres' twist, plus the kingpin's centring; both fade out by 2.5-5 m/s. Column friction is scaled like the torque, so only what your wheel lacks is added. Forza's rack is ready standing still. See `docs/ffb-parking-speed.md`.
- RBR: road texture comes from the struts' loads.
- Parking twist (ACR now too, from its front loads and speed): the tyre patch pressure is the game's front tyre pressure where it sends one (RBR), else 30 psi (206.8 kPa, was 220 kPa assumed): +3 % on the twist before the driver's friction cap, which still limits what the wheel can play (the driver's ffb_dyn_friction register and its 0.6 share of the wheel's own friction).
- Parking twist friction goes on top of the wheel's own friction instead of sharing the driver's friction register with a column share (which left the twist 0.02 Nm of headroom): the register's cap and the driver's own limit (0.6 of the wheel's friction added) are now the only bound.
- Column friction (all games): none is added beyond the wheel's own. ACR's delivered force shows no Coulomb term (parked and steering over 30 deg/s its median along the steer rate is within 0.006 Nm of 0 at the column over 7 captures), so the assumed 0.75 Nm x rho (which the driver could render only up to 0.12 Nm on top of a G29's own 0.2 Nm) is gone; the parking twist remains the parked friction.
- Lock stop (ACR, RBR, FH6): as strong as the wheel can safely be (0.92 of full scale, 2.83 Nm on a G29, was 1.85 Nm), reached over 12 degrees past the lock (stiffness as before, damping 0.003 FS per deg/s instead of 0.005); the stiffness and damping are the stiffest that stay still at the real write rates (100 Hz and up) in a closed-loop simulation of the calibrated wheel.
- FH6: the front lock-up cue (a 40 Hz buzz while the fronts lock under braking) now plays, from the wheels' rotation against the car's speed.
- The power steering assist fades out with the engine off without a step.
- ACR: two one-sample steps in the force are gone. The trail clamp no longer switches on as the front lateral force crosses 500 N (it cut the kingpin torque by up to 6 Nm at once; a tyre torque out of line with a small lateral force is now bounded at speed too, and left alone below 2.5 m/s where it is the tyres' twist), and the reversing bound comes in between 1.5 and 2.5 m/s backwards instead of at 1.5 (a 0.7 Nm step at the rim).
- FH6: a car's stored mass and lock are a starting prior, keyed by the car, its PI and a fingerprint of the tune from the packets (class, drivetrain, cylinders, tyre radius, gear ratios). A swap (drivetrain, cylinders, class) widens the mass prior but keeps the car's own last mass (the generic 1400 kg only for a car never seen); a class change drops the lock prior; tyres or gearing alone touch neither. Entries saved before keep loading as a prior (the old RatioLearner lock on an FH6 car is noise and is not read); a damaged stored fingerprint is ignored.
- FH6: the car's mass is learnt all the time: a prior (its own stored mass, sd 20 %; generic, sd 50 %) combined with the regression's evidence (sd from its residuals, outliers and the stretch after a contact left out, a big departure needing proportionally more evidence), slewed at 4 % per second at most; a weight tune settles within about 1-2 minutes of driving, 440 kg and 3 t cars are accepted (sanity bound 300-4000 kg). The engine's power is taken to the wheels by an ASSUMED driveline efficiency (0.90 front or rear drive, 0.85 all-wheel; not identifiable from the data; if FH6 models no loss every mass reads 10-15 % light).
- FH6: the road wheels' lock behind the steering ratio is the live one (it was a constant 0.75 rad), from steer against yaw rate over speed and the front-rear slip difference (the slip scale fitted, not assumed), slewed at 0.02 rad/s; 0.64-0.86 on the 13 cars recorded, the stored one or 0.75 until it holds.

### Telemetry
- Data view: browse every run with filters, run details, each stage's PB history and trend, and Open in Run.
- PBs are protected on every deletion path (pruning, retention, re-analysis, merge, forget).
- Data view, Play in Live: a stored run is replayed through the Live view at 1x or 4x against its PB (or a run you choose), marked as a replay, and the real live data returns on Stop or when a game starts sending. A run whose trace was pruned shows the button disabled with the reason.
- Data view, Cars: totals per game (km and hours), and per car the stages, runs, distance and time, the median revs of its flat-out upshifts per gear, and its launches to 50 km/h. 0-100 km/h and 0-60 mph are left out: a stored trace begins at 3 m/s.
- Car names stored with underscores (`Alpine_A110`) read with spaces, and one car stored under both spellings is one in the Data filters and stats; the database is not rewritten.
- New deep links: `#telemetry/data/cars`, `#telemetry/live?replay=<run>&vs=pb&x=4`.

### Tools
- Replays of one drive give the same force every time; RBR captures record the car.
- New: `scripts/ffb-pull-fit.py`, `scripts/ffb-hit-fit.py`, `scripts/ffb-road-check.py`, `scripts/ffb-new-game.py`.

## 0.18.0-rc3 — 2026-11-08

Prerelease. After installing, run **Calibrate wheel** again if you haven't since rc1.

### Steering force, end to end from physics
- Every Nm is now worked out at the hands on your rim, and the rally power steering is fitted to a real rally car's hand torque (about 0.4 Nm cruising, 0.9 light, 1.5 medium, 2.0 heavy and 2.4 at the limit on a 279 mm rim). Hydraulic assist no longer changes with speed: the wheel no longer stiffens as you go faster.
- RBR's force uses the car's own steering ratio, and Assetto Corsa Rally and RBR now agree within about 4 % in the same car.
- The front tyres' side force follows the grip you're driving at (about 0.85 of m a_y on loose, 0.96 on tarmac, measured from ACR's tyres) instead of one figure.
- ACR's brake pull: the scrub radius is learnt on straight braking (11-22 mm on the Fabia), where it read 0 before.
- Forza Horizon: road-wheel lock measured (0.75 rad), the ratio from your wheel's range, the trail fading on Forza's own slip scale, the yaw term at its physical weight, slip scale 0.2 rad per unit, and car mass learnt per car and tune, re-estimated slowly. Forza's car wheel defaults to 375 mm (road car).
- Calibration: the first runs' table over-delivered small forces by 34-42 %; the G29's peak is 3.08 Nm (2 litres of water lifted 3 inches at 0.92).

### New in the FFB tab
- Power steering: Hydraulic, Electric road car or None; a pinion preload for hydraulic racks, and `countersteer_power_class` in the profile INI takes `k=`, `r=`, `gain=`, `speed=`, `preload=` after the class.
- Fast-spin relief for gear-driven wheels (off by default): the real column's damping becomes the total, so the driver takes the wheel's own extra drag off a fast-spinning wheel.
- A hand-force line: rim, car wheel and scale in use, and where each comes from.
- Peak force box (per wheel); clutch and throttle response presets (since rc1).

### Fixes
- Forza's shift lights now reach the top two LEDs (Forza reports a max rpm the engine doesn't reach).
- FFB tuning recordings carry the driver's game force level and scale; their limits are `telemetry_ffb_max_minutes` and `telemetry_ffb_max_mb` in config.ini (60 and 600 by default).

### Known
- Forza Horizon plays about 12-17 % under ACR in the same situations (part of it the 375 mm road car wheel); street (electric) assist is still a shaped curve.

## 0.18.0-rc2 — 2026-11-05

0.18.0-rc1 never got a download: tests failed in release CI. No change to the app; rc1's notes follow.

## 0.18.0-rc1 — 2026-11-05

### Wheel calibration and peak force
- This is a prerelease. The slip-based force for every game comes later, so the games do not feel alike yet. The comparisons
  between games used recordings older than this build.
- **Run the wheel calibration again after installing** on a gear-driven wheel: the old curve read the wheel too weak at low
  force, so small forces played too strong. An old stored calibration still applies until then, on the new peak, which makes
  it heavier. A new run replaces it without the "inconsistent" stop.
- Calibration: a speed term that grows with the force level replaces the single damping figure; pulses run on measured speed
  and last 57-116 ms at 33 % force and up; a push at its top speed starts the pulse; one odd push no longer stops a run.
- The G29 class peak is 3.08 Nm (2 litres of water lifted at 0.92 of full force from the outside of the rim), and each wheel
  has a Peak force box on the FFB tab.
- Pedals: clutch response presets (road car, soft take-up, rally, race) and a progressive throttle; linear stays the default.
- Known issue: a 1 kg hanging-weight test suggests the wheel may still give more than the new curve at low force. Under
  investigation.

### Countersteer FFB, all games
- The steering force is the car's real wheel torque in Nm, played 1:1 up to a set share (50 % by default) and compressed above
  it, with a hydraulic top end; the strength setting works inside that mapping.
- Countersteer FFB no longer depends on the global gain, and runs in its own process so a busy app cannot starve it.
- Dedicated Countersteer FFB page in the app and the web view, with the live status, steering, texture and game settings.
- Texture: a very subtle road, landing and front-lock texture.
- Column damping and a rim-diameter setting so the hand force matches the car's wheel.
- Countersteer holds through short game hitches instead of handing back, and hands back and takes over with matched levels.
- Kickback is one-directional and off by default; Drive pull (default off) replaces the old reversing kickback.
- "Record for FFB tuning" captures full-rate drives; `scripts/ffb-parity.py` and `scripts/ffb-benchmark.py` compare them with a
  reference.

### Assetto Corsa Rally
- The force is the car's rim torque: front aligning torque plus the caster trail and scrub couple, learnt per car, through
  a power-assist boost curve.
- The aligning spring runs from the learnt lock and ratio, and a soft stop plays at the game's measured steering lock.

### Richard Burns Rally
- RBR plays through the same chain as Assetto Corsa Rally, its force derived from physics telemetry by default (the game's own
  force through the INI key `countersteer_rbr_source = ngp`), and it takes over within seconds.
- The wheel range follows the identified car's real lock-to-lock, and the aligning spring, Caster in slides and the
  strength fit are set from the car table.

### Forza Horizon
- Forza Horizon plays Countersteer's own force through the same chain, with its own texture and kick; before, an add-on
  lightened the game's force as the front tyres passed their grip.

### BeamNG
- Countersteer FFB for BeamNG through a vehicle extension (installed with one click) that streams the rack force and per-wheel
  load and slip.

### Countersteer FFB
- Gear guard: new-lg4ff's gear-crossing stage (`ffb_gear_cross`) in place of the guard in the engine: it runs on the driver's final
  force, friction, damping and aligning spring included. Written while our force fully plays on a gear drive, off at hand-back, on
  every way out and from the GUI if the engine process dies; a driver without it means no guard and one log line. "Gear guard level"
  is the crossing's speed (1 % steps, 61 % the default, 100 % about 2 FS/s), "Gear flip point" how far the force must reverse first
  (3-30 %, 15 % by default).
- The estimated delay of a big force reversal shows beside the sliders that move it, red over 50 ms (a warning only), with a "50 ms"
  mark on the gear guard level, and in the take-over log line (`oversteer/ffb_delay.py`).
- Column damping now adds to the wheel's own damping (`countersteer_column_added`, 15 % by default); before, as a total, 5-15 % took
  damping out. The old key `countersteer_column_damping` is ignored and dropped at the next save: such a profile starts at 15 %.

## 0.17.0 — 2026-10-26

### Richard Burns Rally: the same features as Assetto Corsa Rally
- **Real sectors.** The stage's own split lines from RSF's stage files (480 stages) give S1, S2, S3 that add up to
  the game's result, with splits, sum of best and sector bests as in ACR. A run is judged to start at the go by the
  game's clock; an older run that began mid-stage gets no sectors rather than false sector bests.
- **The car is recognised from its gearing**, with no setup and no access to the install (the packet has no car id).
  After a few seconds of driving the steps between gears are matched against a shipped car table built from RSF's
  own physics files (Ford Fiesta WRC 2019, Hyundai i20 Coupe WRC 2021, Skoda Fabia RS Rally2, Toyota GR Yaris
  Rally2; names for all 102 RSF cars). A gearbox other RSF cars may share is named "by gearing" and kept per car
  slot; two shipped cars with one gearbox are shown under both names; any other car gets a name of its own
  ("RBR car #1"). Shift points, coaching and PBs are then learnt per car. Runs driven before the car is recognised
  are moved to it, PBs included; nothing is deleted.
- **Rev lights and the best upshift from the game's own data** for the shipped cars: limiter, torque curve, gear
  ratios and drop gear. The best upshift worked out from them matches RSF's own automatic gearbox within 50 rpm.
- **Coaching, the stage map and the potential lap from the positions.** The positions, speed and accelerations were
  checked on real runs, so RBR now gets launch, spin and stall coaching, the speed-drop reads and the potential lap
  built from the road the car drove.

### Stored data
- **One-off repair on the first start of 0.17** (backup `telemetry.db.pre-0.17-...bak` first): RBR runs are worked over
  again with the new rules and their potentials rebuilt; every game's potentials are rebuilt once when that is
  done. Nothing is deleted; PB runs keep their place.
- A run that was a PB stays protected from trace pruning when its runs move to another car.

### Store listing
- The app's description now covers the telemetry and the coach, not only the wheel settings.

## 0.16.0 — 2026-10-26

### Telemetry
- **Richard Burns Rally (RallySimFans, NGP plugin) telemetry.** The 664-byte packet is decoded: pedals, steering,
  gear, rpm, speed, position and attitude, velocities and accelerations, per-wheel suspension, forces, tyre
  temperatures (surface, carcass, tread, 8 segments), pressures and wear, brake temperatures and wear, engine
  temperatures. Auto and the port drop-down listen on 6776, the usual NGP port (RSF's launcher sends there from its
  Telemetry page); a game that sends to 5310 works as well. A run starts when the car moves and the stage clock runs,
  ends unfinished when the stage is loaded again, and finishes when the stage clock stops at the line (the result is
  the game's own time, penalties included). A pause or the results page starts no run. Stages are named from a shipped
  table of RSF's stage list, with no setup. The steering sign and the other signs (sway, yaw rate, roll, pitch,
  heading) were checked against the G29's axis and the positions on a real session; the coach still treats the
  speed channel as unchecked, so there is no launch, spin or stall coaching and no speed-drop reading yet.
- RBR finds the install by itself (Steam shortcuts, Lutris, Bottles, Heroic, Wine prefixes) when the app can see
  it, and then names the car and any stage the table lacks exactly. Otherwise the car shows as "RBR car" and
  nothing is learnt per car; runs and PBs are still kept. A stage no table has is "RBR stage <id>", renamed once a
  table knows it. RBR captures are saved at 60 Hz (the packets come at 720 a second; the live view and the coach
  use every packet) and record the car. Captures recorded before 0.16 do not become runs.
- **DiRT Rally 2.0:** the stage plan is no longer mirrored, the stage is matched by the length the game sends, and
  cars have their real names.

### Coaching and timing
- **Steering is shown as "% lock"** (the share of the car's own lock) on a square-root scale in the live, Run and
  web strips, so the small angles rally driving lives in are readable and two runs compare.
- **Counter-steer** is judged against the car's yaw a moment later, not at the same instant: 0.3 s in Assetto Corsa
  Rally, 0.6 s in DiRT Rally, 0.4 s in Richard Burns Rally. Unwinding the wheel no longer counts as counter-steering.

### Stored data
- **One-off repair of the stored data on the first start of 0.16.** Oversteer backs up the database first
  (`telemetry.db.pre-0.16-...bak`, kept), removes phantom DiRT runs, moves DiRT runs to their stage under the new
  length match, gives DiRT cars their real names, and works every stored run over again in the background (the
  coach and the pages fill in as it goes). PB runs keep their place meanwhile and are never deleted or pruned.
- **`oversteer --retime-from-captures`** (Flatpak: `flatpak run io.github.berarma.Oversteer --retime-from-captures`)
  re-times the stored runs from the captures with the current finish rules (a stored trace does not hold the finish
  exactly); `--retime-dry-run` only says what would change, and on its own it is a dry run. It backs the database
  up first and needs Oversteer closed. After updating: (1) start Oversteer once and let the repair finish;
  (2) close it and run `--retime-dry-run`, then `--retime-from-captures`; (3) start Oversteer again, which works
  the re-timed runs over.

## 0.15.5 — 2026-10-26

### Telemetry
- The UDP port in Settings -> Telemetry is now a drop-down with the games' ports (5310 Oversteer
  default for the Assetto Corsa bridges and Forza, 20777 DiRT Rally / DiRT Rally 2.0 / DiRT 4 / EA SPORTS WRC,
  4444 BeamNG.drive) that also takes any typed port from 1024 to 65535 (applied on Enter or when you
  leave the box; an invalid entry shows an error and keeps the last port). The saved value is still
  the number. A saved port outside 1 to 65535 now falls back to the default instead of failing to listen.
- **Auto port** (the new default): the first row of the port drop-down, "Auto: listen on all of these",
  listens on 5310, 20777 and 4444 at once. A port another app holds is skipped, shown in the status
  ("Listening on UDP 5310, 4444 (20777 busy: another app has it)") and tried again every 30 s; while Auto
  holds 20777 the status says SimHub needs a fixed port instead. The first packet of a game Oversteer
  decodes picks the active port ("Receiving DiRT Rally on UDP 20777"); the others are ignored until it
  has been quiet for 3 s, and a different game or machine ends the session, so runs never join two
  streams. 5300 (where WRC Generations and bridges set up before 0.14 still send) is in Forza Horizon 6's
  range, so Auto only listens there for 1 s now and then, until a game has been heard on its own ports,
  and says "UDP 5300 has telemetry: set the game to 5310". "Record raw telemetry" records the active
  port once a game is locked, and every port (a file each, unknown packets included) while none is; the
  capture format and the cap are unchanged. Profiles with no port or the old default 5310 open in Auto;
  a profile with another port keeps listening on that port alone (saved as `rev_leds_port_auto = 0`).
  The web page's "Waiting on UDP" lists Auto's ports.

### Coaching and timing
- Runs end at the finish line, and coarse stage clocks (a clock that ticks in steps) are timed smoothly.
- DiRT Rally 2.0 and WRC Generations take the game's official stage time.
- No phantom runs from the results screen, and retiring half-way is not a finish.
- Your PB is the fastest finished run, offs included, and a new PB is compared with your previous best.
  With no finished run the page says "No PB yet on this stage: finish a run".
- Coaching covers only the stage you just drove. On a stage with no earlier run it says "First full run
  of ... gives the coach a reference." Habit tips are said once per sitting.
- Sector bests ignore a sector spoiled by an off, a spin or a hit within 200 m; if every run was spoiled
  there, the PB's own time is used, so the splits stay in sectors.
- PB runs and their traces are never pruned.

### Diagnostics
- A rotating log file (5 x 2 MB) in the data folder (`oversteer/logs/oversteer.log`),
  INFO by default, DEBUG with `--debug` or Settings -> Diagnostics. It records the game
  detected, runs (start, end, finish), car and stage recognition, backfill, coach analysis
  latency, potential, web changes and every uncaught exception with its traceback.
- "Record raw telemetry" also writes the wheel's own inputs (steering, pedals, buttons,
  range, sensitivity) to `<capture>.wheel.gz`, on the capture's clock. The capture format
  is unchanged.
- Settings -> Diagnostics: open the log folder, save a diagnostics bundle (also
  `--diagnostics-bundle PATH`): logs, the latest captures, versions and settings, no database.
  The bundle's logs have the last two parts of IPv4 addresses masked; the Settings "Detailed log"
  option no longer makes the terminal output detailed (only `--debug` does).

## 0.15.4 — 2026-10-18

### Fixed
- Settings → Web page: the pairing code and QR now appear when "Allow changes
  from the web page" is turned on (the row stayed hidden).

## 0.15.3 — 2026-10-14

### Web page
- **Controls and FFB tabs** on the web page read and change the wheel's
  settings (rotation range, sensitivity, pedals and pedal response curves,
  centring spring, force feedback strength and effects, rev lights, profiles),
  through the same rules as the app, which follows every change. Changes are
  off until you turn on Settings → Web page → "Allow changes from the web
  page" and pair the browser with the code or QR shown there; "New code"
  unpairs every browser. Reading stays open to the network as before.

### Tools
- `scripts/merge-telemetry-db.py` ports one telemetry database's runs into
  another (for example a development build's into the Flatpak's), with a dry
  run, a backup first, duplicates skipped and the runs re-analysed.

## 0.15.2 — 2026-10-06

### Coaching and telemetry pages
- The splits row, its table, the ribbon and the live view's split are the game's
  own sectors (S1, S2, S3 …) wherever a stage has real sector lines (every
  Assetto Corsa Rally stage), timed on the game's clock and coloured LiveSplit's
  way against your PB; the sum of best is the sum of your best sectors. The
  coach's corner sections stay in the Run view's "where the time went" and in
  the top 3. Stages without sector lines (other games, Livigno) keep corner
  sections, labelled as sections.
- Comparison labels say what the comparison is: viewing your PB compares with
  "next best", the Live view names its reference "Run N" unless it is the PB, and
  the stage map's START label sits away from the route.
- Absolute times are written one way everywhere (coach sentences, split and sector tables,
  GTK and web): m:ss.s, 28.7 under a minute; differences stay signed seconds.
- The coach compares with your PB (the quickest run by stage time), not with the run that was quickest after the
  start: a slower run with a long standing start is no longer the reference.

## 0.15.1 — 2026-10-06

### Coaching
- The coach diagnoses each corner from the braking, the speeds and the grip
  together, measured on the same metres of road as your best run, and says one
  thing to do. Over-slowing is now called as such ("Brake less there, or not at
  all, as your best run did: carry 24 km/h more through the slowest point. About
  26 % of the grip was left there."), and so are a slow run-up ("Leave the 4 left
  at 1.7 km 15 km/h faster: you were 15 km/h slower before braking here"), a
  slide, a braking point that was too early, a braking after the slowest point, a
  late throttle, coasting and a gear. A later slowest point with grip to spare is
  not an overshoot.
- Every tip has one thing to do. A corner or a section the numbers cannot give a
  fix for says what it measured and leaves it there, as a note, not a tip. The
  top 3 places say the cause and the fix in one sentence ("the 2 right at 4.1 km:
  about 2.1 s is there, mostly into the bend. Brake 45 m later, where your quickest
  pass did"); a place with nothing to do that the run shows is skipped for the next,
  and a section tip inside a top 3 place is left to it, so the same fix is not said
  twice.
- The old braking advice is gone. "Brake 41 m earlier" came from measuring
  each run's braking back from its own slowest point, so a slowest point that
  moved read as a braking point that moved; the braking point is now where the
  brake went down on the road, and the Brake column of the Run view is measured
  the same way. The top 3 places say "brake N m later", "brake or lift less to
  carry N km/h more to the apex" or "full throttle sooner" only where your own
  braking, speed or throttle there agrees, and a gear shorter than your fastest
  pass is quoted only when it cost time on the exit of that place.
- A spin or a near stop says what was measured (the heading, the speeds in and at
  the slowest point) and one fix the numbers point at: arrive at the speed your
  quickest pass came in at, catch it with opposite lock sooner (where you steered
  against it for little of it), or a shorter handbrake pull (where the handbrake
  was measured). Nothing is said about the line, a flick or the handbrake unless it
  was measured.

### Assetto Corsa Rally
- **The stages' real start, split and finish lines**, read from the game's
  level data, for all 46 stages (`sector_lines_m` in the stage table). The
  sector times (S1..) now add up to the stage time on every clock: the first
  starts at the clock's start and the last ends at the result, with the time
  taken where the car's distance along the road crosses each line (on the game's
  clock, to within a few hundredths of a second). They no longer show the
  approximate mark. The live view's sector delta uses the lines too, placed from
  where the reference run began.
- Three cut stages (Hafren Forest, Zeli Reverse, Aghii Theodori Reverse) had
  their start line placed 51 to 274 m too early; it is now the game's.
- Afon Bidno's finish line is corrected (5294.1 m, was an estimate of 5287.4);
  runs timed at the old line are moved to it.
- A run that did not record where it began is timed to the flying finish from its
  own trace, not from where the stage's runs mostly begin (Steigenbach: 299.435 s,
  not 299.717 s). The first start of this version works every stage's finished
  runs over again on the new lines (a background job, as after an update), and
  tries once more the runs that could not be re-timed before; a stage is worked
  over again whenever its start line, finish or road length changes.

## 0.15.0 — 2026-10-06

### Read this first
- **The telemetry database moves to schema v3** the first time this version
  starts. The migration is automatic and keeps a backup next to the file
  (`telemetry.db.v2.bak`). Afterwards a one-time background job works through
  your old runs: it re-analyses them, re-times them, re-classes them (clean,
  learning, off, partial) and rebuilds the potentials. It runs a few runs per
  tick, off the hot path, so the Telemetry tab fills in over a few minutes.
- **Assetto Corsa Rally: the shared-memory bridge is now v4** and needs this
  version of Oversteer. Relaunch ACR through `oversteer-run` to get it; an
  older bridge keeps working, without the game's own stage clock.
- **Pedal response needs new-lg4ff 0.8.0 or later** and the udev rule changed:
  re-run the permission prompt (or reinstall the rules) so the new attributes
  are writable.

### Coaching
- The coach is technique-aware. Tips come by place and cause ("the left-left
  at 2.1 km: ...") instead of by metric, name the reference (your best clean
  run) and say where the gain is. Good driving is praised: a section quicker
  than your next best, a clean launch, a well-timed exit. Offs and resets are
  stated as facts; there is no labelling of the driver, and a technique line
  is shown neutral.
- Runs are classed (clean, learning, off, partial) before they are judged. Only
  clean runs are a reference; a run that did not finish keeps its slow tail as
  an off and leaves the last section out; a stage's tips appear as soon as it
  is finished, not at the start of the next one.
- Fewer false alarms: a launch is a bog only against the car's own launches on
  a loose surface, a corner's radius needs more than 5 m/s, a drop of speed
  across one row is no hit in a game whose speed channel is not checked, and
  praise or advice is given only against a reference section without an off.
- Potential time: for each stage and car, a quasi-steady-state simulation
  gives three layers: you (the sum of your best sections), grip (what the
  tyres allow on this road) and car (what the engine and mass allow). The top
  three sections to work on are shown after every run, quoting the splits'
  sections (name, bounds, time), and the splits sheet has an Avail column.
  The car's mass is the shipped one plus crew and fuel; tight corners are read
  through a short window, so a 5.5 m hairpin is no longer read as 8.8 m.
- Splits and sum of best: every grid section is timed by distance for any run
  that covered it, in the LiveSplit table and colours (gold best ever, green
  or red against the PB by cumulative time, dark or light by the section).
  Assetto Corsa Rally's own sectors are the splits S1 to Sn; where a time is
  estimated it is marked with a ≈. A run that began mid-stage is left off the
  reference.

### Telemetry pages
- Coaching | Telemetry sub-tabs on the web page (phone and desktop) and in GTK.
- **Live**: the delta to your PB (big ±0.00 and a ±2 s bar), the splits row,
  pedal and steering strips, a g-g plot and a minimap.
- **Run**: traces against the PB, the previous run or any run; the stage map
  (START and FINISH labels flip at the map's edge); where the time went, each
  section with the coach's advice. A run picker and compare chips.
- New JSON endpoints behind them: `/api/v1/live?since=` (the live run's ring
  and its delta) and `/api/v1/runs`, `/api/v1/runs/<id>`,
  `/api/v1/runs/<id>/trace`.
- Maps are drawn from one plan per game: ACR was drawn mirrored and WRC
  Generations rotated. **Corner left/right from positions changed** for games
  with no yaw-rate channel (DiRT, EA SPORTS WRC, OutGauge): they now use that
  same plan view, so old corner records of these games may read mirrored
  against new ones.
- The shift points table shows the coach's lights band (6900-7100 rpm
  (lights)) instead of the limiter the engine data ends at.

### Assetto Corsa Rally
- **Flying finish**: Oversteer learns each stage's finish line from the game's
  own clock (where it stopped, per run), so result times stop at the line
  instead of at the stop control. At the first start, old runs are re-timed;
  runs that cannot be are classed partial and stay out of best, reference and
  sum of best. A run that began mid-stage is not recorded finished.
- **Results on the game's own stage clock** (bridge v4): the time of a run is
  the game's, not an estimate from packets; a clock that restarts on a looped
  stage is a lap, not a restart.
- The car's position is read again (map, elevation), and the maps are no
  longer mirrored.
- Rev lights light to the car's limiter from the game's files, as ACR sends no
  max rpm.
- Tyre radius is learnt so slip is filled in; a stage the track name does not
  give is no longer guessed.

### Other games
- Every channel the games send is decoded: ACR per-tyre loads, forces, slip,
  radius, ride height, grip and angular velocity; Forza torque, tyre
  temperatures and wear, fuel and laps; EA SPORTS WRC and OutGauge extras.
- WRC Generations: forward direction (was backwards), steering sign, suspension
  travel in metres, the two fake g channels dropped, brake temperatures read.
- Assetto Corsa and ACC: a lap of a circuit is no finish and its wrapping lap
  distance is not the run's distance.
- DiRT: a frozen packet counts as a stop past the finish only once progress is
  1 or the stage clock ran past the result, so a pause is no finish.
- EA SPORTS WRC: progress is clamped to 0..1.
- Codemasters games: the rpm unit is the one that makes the maximum roundest,
  and acceleration the format lacks is unknown, not 0.
- A bridge newer than the decoder is logged once.

### Wheel and devices
- Hotkeys: hold a wheel button (or the keyboard shortcut) to repeat a step:
  the first repeat after 0.4 s, then every 0.12 s, for the strength, spring,
  damper and similar steps, the shift point and the rotation range. It stops
  when you let go, at the control's limit, when you start setting a button, or
  when you switch device. Toggles and profile switches fire once.
- Pedal response: a "Response..." button under each pedal's Invert box in the
  Controls tab sets the deadzone at the released end (0 to 45 %), where the
  pedal reaches full (55 to 100 %) and a curve (50 linear, lower softer at the
  start of the travel, higher sharper), in pedal travel whichever way Invert
  has the axis. It applies live, is kept in the profile and is ignored by the
  driver while the pedals are combined (the buttons grey out then). Presets:
  Linear, and Spring brake for stock spring-and-rubber brakes. Needs new-lg4ff
  0.8.0 or later with `pedal_response`.
- Devices tab: a "Steam launch options for wheels under Proton" row with a
  Copy button: `SDL_JOYSTICK_HIDAPI=0 %command%` keeps SDL (in Proton) from
  driving a Logitech wheel itself, bypassing the kernel driver and Oversteer's
  settings. The line under it reminds you to set the game's Steam Input to
  Disabled and shows the combined form with the shared-memory bridge.
- Applying the combined device, the handbrake direction or starting the proxy
  service while a Wine/Proton game runs now asks first: re-creating the virtual
  wheel under Assetto Corsa Rally crashes the game.
- A library of known device profiles for the proxy (identity and capability
  set per device, with a validating loader), starting with the G29's axis
  ranges and effects as read from a real rig.

### Under the hood
- The proxy tests skip themselves while a Wine game runs, for the same reason.
- A car's shipped drivetrain replaces a learnt one at the next start; a stage
  the shipped table knows takes its discipline from it.
- A run whose backfill fails keeps its old rows and class and is tried again at
  the next start; the trace of each car's best finished run on a stage
  survives the cap.
- The drive log's change stamp moves only after the run is committed, so a
  reader that sees it move finds the run in the file.
- Design and research notes: the technique-aware coach, the telemetry UI,
  anti-cheat policy for proxy identities and telemetry extrapolation under
  `docs/` and `research/`.

## 0.14.2 — 2026-09-28

### Added
- Assetto Corsa Rally: Oversteer ships each of the game's 18 cars' engine
  and gearing, derived from the game's own files (torque curve, limiter,
  gear sets, final drive, tyre radius, mass, drivetrain, the game's own
  shift-light rpms). The best upshift per gear is then exact from the
  first drive: for the Skoda Fabia RS Rally2, the limiter in every gear.
  The learnt gear ratios pick the gear set in use and stay as a check:
  where they are more than 4 % off every gear set the game gives the car
  (and wheelspin does not explain it), the game's data is set aside and
  the best upshifts are learnt, which the Telemetry tab says.
- Best upshifts per surface: a gear whose measured drive at full throttle
  (wheelspin included, over several pulls) stays well below what the
  engine gives in it (1st on gravel, say) is grip-limited there, and its
  best upshift is lowered to where the next gear reaches the same grip;
  from there up to the engine's best, changing up costs nothing, and all
  of that range is on target. The rev lights in Auto use the best for the
  surface of the stage being driven (from the stage tables), the
  Telemetry tab's shift table says which surface it shows and marks each
  best as from the game's data or lowered for grip, with its range.

### Changed
- Coaching measures each change up against the best for the run's
  surface and that gear, and says whether that best comes from the game's
  engine data or was learnt. Early changes on a loose surface (gravel,
  snow, ice, a mixed stage) are coached only once that gear's grip there
  is measured over a few full-throttle pulls: against the game's engine
  data or the learnt best where it does not limit, against the best
  lowered for grip where it does. Until then the coach says once that it
  is waiting for that.
- Some learnt shift points are learnt again after the update: a car's
  pooled power curve learnt on hills without the slope taken out is
  dropped (the per-gear curves stay), and the drive samples that measure
  grip per surface are measured again.

### Fixed
- The learnt best upshift of a car driven where the game sends no slope
  (the Fabia's 5100–5200 rpm, 800 rpm below where it should be): power is
  no longer pooled over the gears unless the slope is taken out, bands
  need more samples while hills are left in, and the slope now also comes
  from how the car's position climbs (Assetto Corsa Rally sends it now).
- Gear ratios are no longer learnt while coasting or braking.
- The rev lights in Auto no longer freeze for a moment every 2 s: working
  out a best upshift took up to a second with many samples learnt; it is
  now kept until what it depends on changes and worked out off the
  telemetry thread.
- A car whose slope comes from its position (Assetto Corsa and ACC over
  the bridge) no longer flickers between two ways of learning its power
  below about 24 km/h.

## 0.14.1 — 2026-09-26

### Fixed
- Assetto Corsa Rally: the distance along the stage is read (it was
  always 0), and steering, clutch, acceleration, speed and yaw are
  decoded with signs confirmed on real stages, so counter-steer and the
  car's balance are measured. The first packets of a stage, before the
  game names the car, no longer start a session for an unknown car.
- When a game sends to the other telemetry port (5300 or 5310), the
  Telemetry tab's live line says so and how to fix it; it was only
  shown under Settings, and noticed rarely.

### Added
- The web page accepts this computer's Tailscale name, so
  `tailscale serve` can give it real HTTPS, which a phone's browser
  needs to keep the screen on.

## 0.14.0 — 2026-09-25

### Added
- Rev lights: **Learn the limiter at each launch**. A rally stage starts
  with clutch in, handbrake up and the throttle floored, which holds the
  engine on its limiter; Oversteer learns that RPM at every standing
  launch and the % shift point applies to it, so each car on each stage
  gets its own shift light even when the game reports no maximum or the
  wrong one. It is raised if the car is later held on a higher limiter
  flat out (a launch control capping the revs at the line), never by a
  moment past it, and forgotten when the telemetry stops between stages.
  With no handbrake fitted, clutch in and throttle floored is the launch.
- Rev lights: **Shift lights at the learnt best upshift for each gear**:
  once Oversteer knows the car's power curve and gearing, the lights
  complete where the next gear starts pulling harder; a gear that pulls
  to the limiter still flashes as it gets there.
- Telemetry tab: the shift table has a column per way of changing gear
  (H-pattern, sequential, paddles) once you have used it. How each change
  was made comes from the control you pressed: a shifter gear, the
  sequential plate or a paddle.
- EA SPORTS WRC telemetry: the game's default structure, or Oversteer's own
  (car and stage ids, session start/end/pause), set up with two Copy
  buttons under the Telemetry tab's Settings.
- `scripts/telemetry-capture.py --write` records raw telemetry to a file;
  `scripts/telemetry-replay.py` plays it back through the shift learner,
  re-sends it over UDP, or cuts a piece out of it.
- Telemetry history: every drive is kept as runs (a stage attempt, a lap
  session, a stretch of free driving) with their corners, a 10 Hz trace
  and every change of gear up or down, flagged when a gate was missed,
  a gear skipped, the engine over-revved or a paddle double-tapped. Each
  run is judged a discipline (rally stage, hillclimb, circuit,
  rallycross, time attack, free roam) with the evidence that decided it,
  or left unknown when there is none. Each gearing a car was driven with
  is kept as a tune.
- Coaching from that history in the Telemetry tab: what the last session
  was and why Oversteer thinks so, the habit to work on first, up to
  three tips with their numbers (changing up early or late per gear and
  way of changing, the limiter, missed gates and double taps, bogged
  launches, both pedals at once on tarmac, coasting and corners against
  your best run of a stage) and praise when a habit improves. A tip
  shown on two occasions (hours apart) goes quiet until it gets worse. Changing up early waits
  until the surface is known, since short-shifting on gravel can be
  right.
- Tuning advice from the runs on the car's current setup: a final drive
  too short or too long for a stage, a gear too long out of corners, and
  oversteer or understeer fitted to how you drive, always "if the setup
  allows" and with the driving alternative first.
- "Label last session…" in the Telemetry tab: say what a session was
  (discipline, surface, wet, shifter), for Oversteer to learn surfaces
  from.
- A read-only web page for a phone or another computer (off by default,
  TCP 5301, under the Telemetry tab's Settings): the live gear and revs
  against the shift point, the shift tables, coaching, setup advice and
  recent sessions with their evidence. Nothing can be changed from it;
  anyone on the same network can read it, so it can be limited to this
  computer. Clients with a public address are refused.
- "Learn from game telemetry": learn shift points and keep the history
  with the rev lights off, or with a wheel that has none.
- "Record raw telemetry" under the Telemetry tab's Settings (off by
  default): what the game sends is kept as it arrived, a file per drive,
  in Oversteer's data folder, up to a size you choose (1 GB by default;
  the oldest go first). Labelling a session also labels its captures and
  keeps them.
- Telemetry tab: the best upshift of each gear shows the range it is
  known to.
- Stage tables for WRC Generations (all 21 rallies, 165 stages), Assetto
  Corsa Rally (46 stages to update 0.6) and DiRT Rally 2.0 (every rally
  stage, rallycross track and DirtFish): a run on a known stage has its
  name, rally and surface from the first drive, without labelling. The
  WRC Generations and Assetto Corsa Rally tables come from the games'
  own data (exact lengths, names, surface shares); WRC Generations sends
  each stage's exact length, which identifies it, stage and reverse
  alike. DiRT Rally 2.0's data is encrypted: its table is the community
  one, checked against the game's stage counts.
- The Assetto Corsa family bridge (`oversteer-run`) sends more: the
  stage's length and the progress along it, wheel speeds, suspension
  travel and the game's current rev limit. `OVERSTEER_BRIDGE_VERBOSE=1`
  in a game's launch options logs the rest once a second, for checking a
  game's layout.
- Oversteer reopens the profile last used when it starts (unless
  `--profile` or a setting on the command line says otherwise): cars
  and history are kept per profile, and starting on none showed an
  empty Telemetry tab.

### Changed
- Profiles saved before this version get both new rev light switches
  (the launch limiter, the learnt upshifts) turned on, as new profiles
  do: the lights then follow the car rather than the fixed percentage.
  Untick them under the Telemetry tab's Settings for the old behaviour.
  A profile that never stored a shift point keeps 97 %; new ones start
  at 95 %.
- The shift learner compares each gear's own power curve where it knows
  both, takes the slope out of the acceleration where the game says
  which way is up, ignores turbo lag and wheelspin, and gives each best
  change up a range. Its database moves to a new layout (a copy of the
  old file is kept as `telemetry.db.v1.bak`), and writing it no longer
  happens on the telemetry thread.
- A driving session now ends after two minutes without telemetry, not
  two seconds, so pausing mid-stage no longer splits it. Forgetting a car
  starts its learning over but keeps its history.
- The telemetry port is now **UDP 5310** for new profiles and
  `oversteer-run`. Forza Horizon 6 binds its own socket in 5200–5300 and
  asks Data Out to stay clear of that range. Profiles that saved 5300 keep
  it. When nothing arrives, Oversteer listens on the other port for a
  second now and then and says so if a game is sending there.
- The listener takes telemetry from one source at a time (the first one
  heard, until it goes quiet), so a bridge left running next to a game
  no longer mixes two cars.
- The Telemetry tab is laid out like the other tabs, in two views.
  **Car and coaching**: the car, a one-line live status with a coloured
  dot, the shift points in a framed table (the best upshift in bold),
  coaching one row per tip with a Focus / Tip / Better tag, the last
  session with "Why Oversteer thinks so" and "Label…", recent sessions
  one row each, the setup. **Settings**: framed lists for receiving
  telemetry, the rev lights (no longer one crowded row), the web page
  and recording, each row a title with a short explanation or its status
  under it.
- The web page is a dark live dashboard for a phone or laptop next to
  the rig: shift lights, the gear huge, speed, rpm, where to change up in
  this gear and the stage by name with its progress, updated four times
  a second; then coaching, the shift points with the current gear
  highlighted, the setup and recent sessions. It fits portrait and
  landscape phones and puts the live panel beside the rest on a laptop.
  It keeps the screen on: with the browser's wake lock where allowed
  (HTTPS or the same computer), otherwise after a first tap with a tiny
  muted video made in the page. A chip at the top says whether the screen
  is being kept on.

### Fixed
- Telemetry packets arriving in a burst, or a reset after a crash, were
  taken for a teleport and split one stage into several runs.
- WRC Generations sends its stage's length where DiRT sends progress: it
  was read as progress, so no stage finished.
- DiRT Rally 2.0 (and DiRT Rally, DiRT 4): engine rpm was read 4.7 % too
  high (the game sends rad/s, not rpm / 10), and with it the shift light
  and everything learnt. Cars already learnt are corrected once when the
  telemetry database opens (a backup is kept as `telemetry.db.v0.bak`).
- Reverse in DiRT Rally and WRC Generations, and neutral in Forza, were
  read as "unknown gear"; H-pattern changes through neutral are now seen
  in Forza Horizon.
- Gear ratios are learnt only at part throttle, where the tyres barely
  slip: a first run spinning up gravel no longer leaves a car with wrong
  ratios and a false "re-tuned" note.

## 0.13.1 — 2026-09-24

### Fixed
- Plasma opened System Settings on the Shortcuts page every time Oversteer
  started. Its portal does that whenever an app declares shortcuts, so on
  Plasma a start now only reads the keys already assigned (they still
  work), and declaring waits for "Set keyboard keys…". Other desktops keep
  their shortcuts per session and still declare at start, silently once
  they know them.

## 0.13.0 — 2026-09-23

### Added
- Hotkeys tab: change settings while you drive, from a wheel button or a
  keyboard key. Shift point up/down (1 % or 100 rpm a press), rev LEDs,
  force feedback on/off, overall strength, centering spring, spring,
  damper, friction, rumble, the FFB switches, rotation range (±10°/±90°),
  sensitivity and next/previous profile. Wheel buttons are saved with the
  profile; keyboard keys go through the desktop's shortcut portal (Plasma,
  GNOME), so they work over a full-screen game and nothing reads the
  keyboard. The rev LEDs show the new level for a moment. Next/previous
  profile bindings are app-wide, so a profile with other buttons can't
  strand you.

## 0.12.4 — 2026-09-22

### Changed
- The rotation range slider shows plain ticks instead of repeating the
  degrees the preset buttons underneath already give, and a preset the
  wheel can't reach is hidden rather than silently clamping.

## 0.12.3 — 2026-09-22

### Changed
- The Controls tab shows each axis as a game receives it rather than the
  pedal's position: with Invert off a Logitech pedal sits full when
  released, which is exactly what a game reads, and ticking Invert flips
  the bar where you can see it. Hiding that behind a flipped display is
  what made a wrongly-read pedal invisible in the first place.

## 0.12.2 — 2026-09-22

### Fixed
- A profile saved before the driver could invert pedals no longer greys
  the Invert boxes out.
- Axis readings are taken from the kernel rather than the snapshot made
  when the device was opened, which a bar redraw would otherwise show.
- An error while handling one input event no longer stops Oversteer
  reading the wheel for the rest of the session.

### Changed
- **Pedals are straightened out instead of being hidden.** Logitech pedals
  report their released position at the far end of the axis; Oversteer used
  to flip that for its own display only, so the Controls tab looked right
  while games still received a pedal that reads "fully pressed" when
  released (Assetto Corsa Rally shows this). On a wheel whose driver can
  invert pedals, Oversteer now inverts the ones that rest at the far end,
  once per device per session and only while the driver's setting is
  untouched, so games get 0 released / full pressed. A profile that
  carries the setting always wins, which is how to keep the raw
  direction, as does `--invert-pedals`.
- The **Invert** boxes moved to the Controls tab, one under each pedal,
  ticked when that pedal is inverted. Each box drives the axis the driver
  associates with that pedal, which is not always the one Oversteer shows
  it as (a G29 in DFP or DFGT emulation, a G920, the T150/TMX/T248 and the
  G PRO all report their pedals on other axes), and the bars are drawn
  from where each axis really rests instead of assuming the Logitech
  convention.
- The handbrake has an **Invert** box too, overriding the direction the
  combined device gives it (the proxy sets this automatically from where
  the lever rests; the daemon now reports what it decided so the box shows
  the truth). Changing it reinstalls the combined device, so it asks for
  the administrator password.
- Toggling any Invert box redraws the bars from where the axes are right
  then, instead of waiting for the next movement, and events arriving
  while the driver catches up are already read the new way.

## 0.12.1 — 2026-09-22

### Fixed
- The Controls tab went dead (no steering, no buttons) after the combined
  device was rebuilt: restarting a proxy destroys its virtual device and
  creates a new one under the same name, and Oversteer kept reading the
  deleted node. It now notices the node it holds is gone or replaced and
  re-opens, and a read error drops the device so the next read recovers.
- Combined device around a Logitech wheel: a shifter's buttons beyond its
  gear positions were dropped, so the T500 RS / TH8A sequential plate did
  nothing. Everything the shifter reports is carried now, and for the
  T500 RS the generated spec records which code each sequential position
  got (down -> BTN_TRIGGER_HAPPY11, up -> BTN_TRIGGER_HAPPY12, buttons 26
  and 27 on the Controls tab). Wheels without gear codes already carried
  every button.

### Added
- Controls tab: a **Handbrake** column next to the pedals, shown when the
  device has a handbrake. Which axis that is comes from the proxy's own
  spec when a combined device presents the wheel, so it stays right
  whatever else is folded in; a natively connected handbrake is probed
  instead, skipping axes the wheel uses for something else (the T150, TMX
  and T248 report their clutch on ABS_THROTTLE) and correcting one that
  rests at the top of its travel.
- `scripts/probe-device.py`: name the raw events of any input device,
  including one hidden or grabbed by the proxy (`--stop-proxy`), for
  mapping new controls.

## 0.12.0 — 2026-09-21

### Added
- **Shared-memory telemetry under Proton** (Assetto Corsa, Assetto Corsa
  Competizione, Assetto Corsa Rally): `oversteer-shm-bridge.exe`, a small
  Windows helper that runs inside the game's Proton prefix, reads the
  `Local\acpmf_*` shared memory and sends RPM / redline / gear / speed to
  the rev lights over UDP (24-byte `OVST` datagram). `oversteer-run
  %command%` in the game's Steam launch options starts it alongside the
  game through the same Steam Linux Runtime and Proton; the Tools tab
  shows the exact launch options string with a Copy button. Source in
  `data/telemetry/`, rebuild with `scripts/build-shm-bridge.sh`.

- Rev lights: a per-profile **shift point**, either as % of the game's
  maximum RPM (default 97) or as an RPM figure (dropdown; the value is
  converted when the game has reported its max RPM). All five LEDs are on
  at the shift point and flash above it; the first comes on at 72 % of it.
  Rally and turbo cars shift well below the limiter, so set it per profile
  to where you change up.

- Proxy status file: `ff_effect_types` (what the game has uploaded, by
  type) and `ff_playing` (types currently playing) per proxy, refreshed
  when the set changes, so a game's use of spring / damper / friction /
  constant / periodic effects can be read off `/run/oversteer/proxies.json`.

### Fixed (pre-release review)
- OutGauge: the learnt redline sagged per packet down to the current RPM,
  so a steady cruise lit the whole bar and flashed; it now decays per
  second and never below what keeps the current RPM at "all on".
- Changing the shift point updates the running listener instead of
  restarting it (no LED blink, learnt redline kept); profiles from before
  the shift point load with the old 97 %; values are clamped to their
  unit's range on load and on unit conversion.
- Proxy status: effect bookkeeping is lock-protected and a change inside
  the half-second refresh window is written when it ends instead of
  being dropped.
- WRC Generations telemetry was ignored: it sends the Codemasters
  extradata=3 layout natively but in a longer packet than DiRT Rally 2.0's
  264 bytes. Any 4-byte-aligned length from 256 to 512 bytes is accepted
  now, and unknown packet sizes are logged once.

## 0.11.0 — 2026-09-21

### Added
- **Rev lights from game telemetry**: the wheel's rev LEDs fill with engine
  RPM and flash at the limiter, fed by the game's UDP telemetry (Forza
  Horizon / Motorsport "Data Out", BeamNG / LFS OutGauge, DiRT Rally 2.0 /
  DiRT 4 extradata 3).
  Tools tab: switch, UDP port, Test LEDs. Takes the LEDs away from the FFB
  meter while active; LEDs go out 2 s after telemetry stops.
- "Try" buttons next to every force feedback control: play that effect on
  the wheel for two seconds to feel what it does.
- Rotation range presets (270/360/540/720/900) under the range slider.
- Driver status line under the device selector: driver name and version,
  a hint when the in-kernel hid-logitech is loaded, and whether the
  combined device is active.
- "Reset to defaults" on the Force Feedback tab.
- Devices tab: the status line refreshes itself, explains which service is
  involved when it isn't running (oversteer-proxy.service, with the
  journalctl hint) and offers a Start service button.

### Changed
- The main window is resizable; sliders grow with it.
- Force feedback tooltips explain what each force does to the wheel and
  what games use it for.
- Driver status reads the version of the module actually bound to the
  wheel, and recognises new-lg4ff before its udev permissions are applied.
- Flatpak: the sandbox shares the network namespace so telemetry can reach
  the rev lights.

### Fixed (from the pre-release review)
- Loading a profile now starts or stops the rev lights as saved in it.
- The Devices tab's periodic refresh no longer discards the equipment ticks
  or interrupts an install in progress, and the Update button no longer
  stacks refresh timers.
- Start service runs pkexec off the GTK thread; cancelling it is not an error.
- Turning the FFB meter on turns the rev lights off (and vice versa) in both
  the UI and the profile.
- Try buttons are greyed while force feedback is off and report an effect
  that could not be played.

## 0.10.4 — 2026-09-21

### Fixed
- 'Combine into one device' installed nothing: the installer skipped the
  very candidate directory it was given (0.10.3 regression).

## 0.10.3 — 2026-09-21

### Fixed
- Flatpak: 'Combine into one device' installed nothing because the candidate
  spec was written to the sandbox's private /tmp, which the host-side
  installer can't see. It now lives under the config directory.

## 0.10.2 — 2026-09-21

### Fixed
- Flatpak: the Devices tab reads the installed proxy state through
  `host-etc` and a status heartbeat (Flatpak reserves /etc and hides the
  host's /proc).

## 0.10.1 — 2026-09-21

### Changed
- The proxy service runs from a root-owned copy of the daemon in
  `/usr/local/lib/oversteer-proxy` installed by the Devices tab, so it works
  the same from a source tree, a system install or the Flatpak (the host
  needs `python3-evdev`, `python3-pyudev` and polkit). `--unsafe-dev-tree`
  is gone.

### Added
- Flatpak: `flatpak/io.github.berarma.Oversteer.yaml` (derived from the
  Flathub manifest) and `scripts/build-flatpak.sh`; a single-file bundle is
  attached to each release.

## 0.10.0 — 2026-09-20

### Added
- **Devices tab**: every racing device on the computer, classified (wheel,
  shifter, pedals, handbrake, gamepad), and a single *Combine into one
  device* switch. Combining builds one virtual copy of the wheel carrying
  the ticked devices (shifter gears on the G29's own gear buttons,
  handbrake on a spare axis, force feedback passed through), hides the
  real devices from games and runs it as the `oversteer-proxy` system
  service. Fixes games that only talk to one device (Forza Horizon's
  "Device 1" force feedback). The combined device keeps the wheel's
  identity by default; a checkbox presents it as a generic "Oversteer
  Combined Wheel" instead — needed for Forza Horizon 6 under Proton, which
  drops force feedback for a recognised wheel in a custom profile but keeps
  it for a generic device (verified: full FFB, T500 RS shifter on the G29's
  gear buttons, analog handbrake; Forza won't navigate menus from an
  unknown device, so keep a gamepad or keyboard for that). Start the game
  after the device exists.
- Proxy devices under the hood: `--proxy-list`, `--proxy-run`,
  `--proxy-daemon`, `--proxy-install`, `--proxy-remove`; JSON specs in
  `~/.config/oversteer/proxies/`.
- Rumble vibration slider (`--rumble-level`) for new-lg4ff's rumble emulation; udev rule grants `rumble_level`.

### Security
- The proxy service runs as root from a root-owned copy of the daemon in
  /usr/local/lib/oversteer-proxy — never from files the user can edit,
  whether Oversteer runs from a source tree, a system install or a Flatpak.
  The unit is sandboxed (NoNewPrivileges, ProtectSystem=strict, only input
  devices and /dev/uinput allowed), files it writes are root-owned 0644,
  udev rule text is sanitised. Inside Flatpak the install goes through
  flatpak-spawn to the host.

## 0.9.0 — 2026-09-20

Logitech G29 Windows-parity features. Requires new-lg4ff 0.6.0 for the new
controls; they are greyed out on other drivers.

### Added
- Steering sensitivity slider (0–100, 50 = linear) and `--sensitivity`.
- Invert pedals: Clutch / Accelerator / Brakes toggles and `--invert-pedals`.
- Force feedback on/off switch (`--ffb` / `--no-ffb`); strength settings are
  kept while off.
- "Keep centering spring in games" (`--autocenter-persistent`).
- "Let games adjust FFB strength" (`--app-gain` / `--no-app-gain`).
- "True inertia effects" (`--inertia-mode 0|1`).
- Global feedback gain up to 150 % with the safe range marked.
- udev rule grants access to the new new-lg4ff attributes.
- `docs/g29-windows-parity.md`: the parity matrix that defines 1.0.0.
