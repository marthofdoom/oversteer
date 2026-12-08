---
name: ffb-tools
description: Countersteer FFB and seat-shaker analysis scripts (ffb-match, sim-match, force-curve, stages, new-game, tyre/lateral fits, components/settle, inventory, parity, benchmark, wheel calibration, seat-shaker check) with their arguments and log paths. Use before comparing recordings, fitting tyre or force laws, checking a new game, calibrating the wheel, or measuring force parity.
---

# FFB analysis tools

- Same-situation force, two sets of recordings: `scripts/ffb-match.py A --vs B`.
- Today's force code over recorded physics, same situations: `scripts/ffb-sim-match.py A --vs B [--class-a NAME] [--peak NM]`; log `~/.cache/ffb-sim-match/latest.log`.
- Force against what causes it (front lateral force and normalised slip, effective trail, `--set NAME=VALUE` to try a constant): `scripts/ffb-force-curve.py A --vs B`; log `~/.cache/ffb-force-curve/latest.log`.
- Where two routes to the same force differ (each stage of the chain by |ay| and speed, A/B; `--mass-a/b`, `--ratio-a/b` what-ifs; ACR's true mass): `scripts/ffb-stages.py A --vs B`; log `~/.cache/ffb-stages/latest.log`.
- One recording of any game against the tyre laws (routes, its own grip/peak slip/lock, today's trail by grip, grip use and slip/peak, flags; `--refit` rebuilds `scripts/ffb_laws.json` from ACR): `scripts/ffb-new-game.py CAPTURE [--no-rack]`; log `~/.cache/ffb-new-game/latest.log`.
- First look at a new game's recording: `scripts/new-game-check.py CAPTURE [--vs REF]` (channels, sim-match, parity); order for a new game in `docs/ffb-tools.md`.
- Front force factor against the moving mass (ACR tyres, live grip): `scripts/ffb-lateral-fit.py`; log `~/.cache/ffb-lateral-fit/latest.log`.
- Each game's grip and collapse from its recordings (mu, initial slope, peak slip per mu band; ACR validation and Mz shape): `scripts/ffb-tyre-fit.py CAPTURE [CAPTURE ...]`; log `~/.cache/ffb-tyre-fit/latest.log`.
- Wheel calibration: `scripts/ffb-wheel-model.py [--old RUN] [--weight KG SHARE]` (what the stored calibration delivers) and `scripts/calib-check.py [RUN ...]` (a saved run: pulses, run-ups, refit).
- What the played force is made of (joint fit per band on ay, yaw acceleration, pedals, steer rate, front Fx/load/Mz; yaw-settle sign flips): `scripts/ffb-components.py CAPTURE [CAPTURE ...]`; log `~/.cache/ffb-components/latest.log`.
- Held-wheel settle (`scripts/ffb-components.py --settle CAPTURE ...`) and the force inventory (origin, presence in each game's data and force, strength; `docs/ffb-force-inventory.md`): `scripts/ffb-inventory.py CAPTURE [...]`; log `~/.cache/ffb-inventory/latest.log`.
- FFB parity: `scripts/ffb-parity.py [CAPTURE] [--ref CAPTURE] [--json PATH]` compares a recorded FFB drive with a reference drive and flags gaps over 25 %; log in `~/.cache/ffb-parity/latest.log`; run `tests/test_ffb_parity.py` after editing it.
- FFB benchmark (ACR as the reference, read-only): `nice -n 15 scripts/ffb-benchmark.py build`, then `... compare CAPTURE`; log `~/.cache/ffb-benchmark/latest.log`; STALE once `ffb_engine.py`, `ffb_carprops.py` or `wheel_torque.py` change.
- Seat shaker (a pad's rumble motors under the seat; `docs/seat-shaker.md`): the synth over recordings, no device: `scripts/seat-shaker-check.py CAPTURE [...]`; log `~/.cache/seat-shaker-check/latest.log`. It also prints the protection: each motor's guard alone (`DutyGuard`), then with the load shared by a calibration (the stored one, else a stated stand-in; `--plausible` forces the stand-in, `--weak-full` sets its weak motor, by default from the bursts measured on 2026-12-08): how often a guard engages, how often the vibration is made up in full, what is missing, each motor's mean square, how often the Switch's amplitude limit holds, and the share of the playing time on the response curve's straight line (`seat_shaker.KNEE`, `KNEE_AT`). Calibration with the controllers' own motion sensors (plays the controllers: chair empty, shaker off, only when marth runs it): `scripts/seat-shaker-calibrate.py [--list]`; log `~/.cache/seat-shaker-calibrate/latest.log`.
