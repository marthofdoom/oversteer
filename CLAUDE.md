# Countersteer (Oversteer fork) — notes for coding agents

## Build, run, test
- Run from source: `scripts/run-dev.sh [--gui]` (meson build dir `build/`, then `python3 build/bin/oversteer`).
- FFB analysis tools (match, sim-match, force curve, stages, new-game, parity, benchmark, calibration, seat-shaker check): skill `ffb-tools`.
- Tests: `python3 -m pytest -q --ignore=tests/test_proxy.py` (about 2 minutes). CI adds `-k "not uinput"` and runs under xvfb.
- Release steps: `RELEASING.md`; the version lives in `meson.build`, `data/io.github.berarma.Oversteer.appdata.xml.in`,
  `CHANGELOG.md` and the oversteer module's `tag:` line in `flatpak/io.github.berarma.Oversteer.yaml`.

## Layout
- Telemetry store: SQLite in WAL mode at `~/.local/share/oversteer/telemetry.db` (`telemetry_store.py`).
- `oversteer/proxy/` is the FFB/input proxy daemon: a virtual uinput device in front of the wheel.
- `tests/conftest.py` isolates RBR installs and learnt tables.

## Conventions
- Absolute times are `m:ss.s` everywhere including coach text (`oversteer/timefmt.py`); differences are signed
  seconds (`telemetry_view.signed`).
- Before deciding how any force, vibration, rhythm or coach signal is sourced, check what every game sends in
  `docs/telemetry-channels.md` (`scripts/telemetry-channels.py` regenerates it from real captures; rerun when a decoder
  changes). Never call a channel absent from memory or from part of a capture. Use the direct channel where a game sends
  it, derive it where it doesn't, and state per game in a comment which channel drives it and the fallback.
- PBs are never deleted: PB runs, traces and history survive pruning, retention, re-analysis, merge and forget.
- No user setup required for game support: no env vars, config files or Flatpak overrides; ship recognition
  tables built from real data. `OVERSTEER_RBR_DIR` is a development aid only.
- Work on branches, merge to `master`, annotated `vX.Y.Z` tags. Match surrounding style and comment density.

## Safety rules
- Never run `tests/test_proxy.py` or restart the proxy while a game is running; never set `OVERSTEER_TEST_UINPUT`
  (virtual-device churn has crashed games).
- Never open the live telemetry DB for writing in experiments: read-only backup copies only
  (`telemetry_store._backup(db, dest)` for the copy, `open_reader(path)` for a `mode=ro` connection).
- Do not `pkill`; kill only your own PIDs. No `git stash`/`reset` in a shared tree; use worktrees.
