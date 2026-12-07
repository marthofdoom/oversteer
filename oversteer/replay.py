"""Play in Live (docs/telemetry-data.md): a stored run, played back through the Live view against its PB or another
run. The run's stored trace goes through a LiveBuffer of its own (never the process's live one) with the reference of
the live path (live_buffer.reference_of), so the delta, the splits and the sectors are the ones a live drive of it
would have shown. Only reads (a Reader); the page paces the rows."""

import math

from . import coach_context, data_view, live_buffer
from .live_buffer import LiveBuffer

ROUND = 3                         # decimals of a per-row figure on the wire
NUMBER = 1                        # the replayed run's number in its LiveBuffer


def _split_view(view):
    """A split tracker's view without its delta (the delta is per row)."""
    if view is None:
        return None
    return {k: view[k] for k in ('index', 'n', 'name', 'prev')}


def _round(x):
    return None if x is None or not math.isfinite(x) else round(x, ROUND)


def build(reader, run_id, vs='pb'):
    """The replay of run `run_id` against `vs` ('pb': the stage's PB, the next best where the run is the PB itself; or
    a run id of the same car and stage), as (body, None), or (None, reason). The body: `run` ({id, n, time, finished,
    car {id, key, name}}), `game`, `stage`, `ref` (the reference's view, None where it has none), `ref_status`,
    `channels` and `samples` (the live API's, every row of the run), `rows` (per row [delta, split delta, sector
    delta], None where unknown), `marks` ([{i, split, sector}]: from row i the split and sector views, bar their
    deltas, are those), `final` ({time, delta, split, sector} at the end of a finished run, else None)."""
    run = reader.run(run_id)
    if run is None:
        return None, 'no such run'
    trace = reader.trace(run_id) if reader.trace_runs([run_id]) else None
    rows = coach_context.stage_rows(trace, run['course'], run['finished'] == 1, run['result_time']) if trace else None
    if not rows:
        return None, 'this run has no trace'
    car = reader.car_by_id(run['car'])
    stage_key = run['stage']
    stage = reader.stage(stage_key) if stage_key else None
    session = reader.session(run['session'])
    n = next((r['n'] for r in session['runs'] if r['id'] == run_id), None) if session else None
    ref, status = None, 'none'
    if stage_key:
        if vs in (None, '', 'pb'):
            before = reader.stage_runs(stage_key, exclude=run_id, limit=60, car=run['car'], ranked=True)
            found = coach_context.reference_run([r for r in before if r['run_class'] in coach_context.PB_CLASSES])
        else:
            try:
                want = int(vs)
            except ValueError:
                return None, 'no such run to compare with'
            found = next((r for r in reader.stage_runs(stage_key, car=run['car'], limit=100000)
                          if r['id'] == want and r['id'] != run_id), None)
            if found is None or found['finished'] != 1 or not found['result_time']:
                return None, 'that run cannot be compared with'
        ref = live_buffer.reference_of(reader, stage_key, run['car'], found)
        if found is not None and ref is None:
            return None, 'the run to compare with has no trace'
        status = 'ready' if ref is not None else 'none'
    info = {'key': stage_key, 'name': (stage or {}).get('name'), 'length': (stage or {}).get('length')} \
        if stage_key else None
    buffer = LiveBuffer(capacity=len(rows) + 1, clock=lambda: 0.0)
    buffer.start_run(NUMBER, 0.0, game=(car or {}).get('game'), stage=stage_key, track=(info or {}).get('name'),
                     stage_length=(info or {}).get('length'), start_d=reader.run_start(run_id))
    buffer.offer_reference(NUMBER, ref, info, run_id)
    per, marks, last = [], [], None
    for i, row in enumerate(rows):
        buffer.push(NUMBER, 0.0, row)
        st = buffer.state
        views = (_split_view(st['split']), _split_view(st['sector']))
        if views != last:
            marks.append({'i': i, 'split': views[0], 'sector': views[1]})
            last = views
        per.append([_round(st['delta']), _round((st['split'] or {}).get('delta')),
                    _round((st['sector'] or {}).get('delta'))])
    final = None
    if run['finished'] == 1 and run['result_time']:
        buffer.finish(NUMBER, 0.0, run['result_time'], run['course'])
        st = buffer.state
        final = {'time': run['result_time'], 'delta': _round((st['final'] or {}).get('delta')),
                 'split': st['split'], 'sector': st['sector']}
    body = buffer.read(0, now=0.0, limit=len(rows))
    return {'run': {'id': run_id, 'n': n, 'time': run['result_time'], 'finished': run['finished'] == 1,
                    'car': {'id': run['car'], 'key': (car or {}).get('key'),
                            'name': data_view.display_name((car or {}).get('name'))}},
            'game': body['game'], 'stage': body['stage'], 'ref': body['ref'], 'ref_status': status,
            'channels': body['channels'], 'samples': body['samples'], 'rows': per, 'marks': marks,
            'final': final}, None
