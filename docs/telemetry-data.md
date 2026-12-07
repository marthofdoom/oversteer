# Telemetry > Data (web, phase 1)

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

Not stored, so not shown: per-run sum of best or potential (they belong to the stage and car), and sectors for a run with
no trace. Not in phase 1: Play in Live, a GTK Data view, per-car stats and totals.
