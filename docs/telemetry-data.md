# Telemetry > Data (web, phases 1 and 2)

The third sub-view of Telemetry (Live, Run, Data): the stored runs to browse, filter and open in Run. Read only; the
code is `oversteer/data_view.py`, served by `oversteer/telemetry_web.py`, the page is `data/telemetry/web/index.html`.

## The rule: a PB is never deleted

A PB's run, trace, corners and metrics are never deleted, by any path. A PB is, per car and stage, the best ranked run
(`coach_context.PB_CLASSES`: clean, learning, off) **and every run that was the best when it was driven** (the PB
timeline; `Store.pb_runs()`, which also keeps the PB as `stage_pb_id` ranks it on the game's clock, and a run with no class
yet). Where each path stands:

| Path | What keeps the PBs |
| --- | --- |
| `TRACES_CAP` pruning (`prune_traces`) | `pb_runs()` and `pb_keep` are never dropped; only older traces go, run rows, corners and metrics always stay; nothing is pruned while a data repair has runs queued |
| Retention | there is none for runs: the cap drops traces only, `drop_session_if_empty` refuses a session with a run |
| Re-analysis (`requeue_runs`, backfill) | a queued run keeps its class (so stays a PB); the rewrite runs in a savepoint and is rolled back on failure |
| Merging a car, moving or splitting sessions | `protect_pbs` writes `pb_keep` for both cars before runs change car |
| "Forget…" (`forget_model`) | removes the car's learnt model and tunes only; sessions, runs, traces, corners and metrics stay |
| The merge tool (`scripts/merge-telemetry-db.py`) | ports runs and traces and carries the `pb_keep` marks; ported runs' corners and metrics are worked out again from the trace (queued, class kept) |
| Phantom repair (`delete_phantoms`) | only unfinished runs of a class that cannot be a PB |

Tests: `tests/test_pb_never_deleted.py` (cap, queue, forget, merge of cars, move/split, merge tool), with the older
`tests/test_store.py`, `tests/test_rbr_fingerprint.py`, `tests/test_data_repair.py` and `tests/test_merge_db.py`.

## API (`/api/v1/`, GET only, read-only connection)

- `data`: what the filters offer (games, cars, stages with their run counts, classes, surfaces, disciplines).
- `data/runs?game=&car=&stage=&session=&class=&surface=&discipline=&from=&to=&q=&limit=&offset=`: `{total, runs}` newest
  first; per run the time, delta to the PB (signed seconds), class, offs, whether it is the PB or was one when set.
  `class` is one of clean, learning, off, partial, restart; `from`/`to` are epoch seconds; `q` searches the stage name.
- `data/runs/<id>`: the coach's calls on the run, its sectors (the game's, against the PB), the stage's sum of best and
  potential layers, its offs.
- `data/stage?stage=&car=`: the PB history (each PB when set, with its gain) and the times trend of every finished run.

- `data/stats`: the totals per game (distance, moving time, sessions, runs, stages, cars) and the driving per car.
- `data/stats/car?car=<ids>`: one car's shift points and launches.
- `data/runs/<id>/replay?vs=pb|<run id>`: the run's rows and what a live drive of it would have shown against another run.

Not stored, so not shown: per-run sum of best or potential (they belong to the stage and car), and sectors for a run with
no trace. Not yet: a GTK Data view.

## Phase 2

### Play in Live

A run's details have **Play in Live** with a speed (1x, 4x) and a reference (the PB, or any other finished run of the car on
the stage). `oversteer/replay.py` runs the stored trace through a `LiveBuffer` of its own (never the process's live one)
with the reference the live path builds (`live_buffer.reference_of`, the same as `load_reference` once the run is chosen),
so the delta, splits and sectors are a live drive's. For the PB itself the reference is the next best. The page paces the
rows and hands them to `liveIngest` and `liveShow` as the live API's, so each Live panel draws as in a drive. The Live
view is marked: a REPLAY bar (run, reference, speed, Stop, Again), a bar on the panel, "Replay · not live data" in the
connection chip. It waits while another view or tab is shown. It ends on Stop, or as soon as the live API has a game
sending (the dash or state `live`); the real data returns at once. A run with no trace (`summary only`, pruned by the
cap) has the button disabled with the reason, and the endpoint answers 404 `this run has no trace`. The shift lights and
"change up at" are blank in a replay (the learnt shift point is not in the run's rows). Deep link:
`#telemetry/live?replay=<run id>&vs=pb|<run id>&x=1|4`.

### Cars: totals, per-car stats

`#telemetry/data/cars` (the CARS switch beside RUNS). Totals per game: distance, moving time (the sessions' sums),
runs, stages, cars. Per car (most driven first): stages driven, runs, sessions, distance and time; opened, the median
revs of the flat-out upshifts per gear (the `shifts` the coach counts: `direction = 'up'`, `flat_out = 1`) with their
count, and the launches (best and median seconds to 50 km/h from the release, the `launch` events).

Left out, because the stored data does not support it: **0-100 km/h and 0-60 mph** (a run's trace begins when the car
reaches 3 m/s, so no standing start is in it; only the 0-50 km/h the launch events keep). There is no unit setting in the
web page (km/h and metres throughout, `docs/telemetry-ui-design.md`), so a mph variant would be a setting first.

### Car names

`data_view.display_name` reads underscores as spaces for display (Data lists, run rows, the car list the page loads). A
car stored under both spellings (same game) is one entry in the Data filters and stats (`ids`; the filter takes ids joined
by commas); each stored car keeps its own PBs and learnt model, and the database is not rewritten.
