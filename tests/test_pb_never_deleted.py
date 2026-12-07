"""A PB's run, trace, corners and metrics are never deleted (docs/telemetry-data.md): not by the trace cap, a data
repair's queue, merging or forgetting a car, moving or splitting its sessions, nor the merge tool. A PB is the best
ranked run of a car on a stage and every earlier run that was the best when it was driven (the PB timeline)."""
import os
import sys

import pytest

from oversteer.telemetry_store import open_store, TRACE_CHANNELS

STAGE = 'acr:x:y'
ROWS = [tuple(float(i + c) for c in range(len(TRACE_CHANNELS))) for i in range(100)]
TIMES = (230.0, 220.0, 225.0, 210.0, 240.0, 205.0, 250.0, 260.0)      # PBs: 230, 220, 210, 205
PBS = (0, 1, 3, 5)


def build(tmp_path, key='acr/a', times=TIMES, seed=0):
    store = open_store(str(tmp_path / 'telemetry.db'))
    car = store.car_id('p', key, 'acr')
    session = store.start_session('p', car, 'acr', 1.0)
    ids = []
    for n, result in enumerate(times, 1):
        run = store.start_run(session, n, float(n), STAGE, 'acr', 5000.0)
        store.end_run(run, ended=300.0, distance=5000.0, finished=1, result_time=result, course=4900.0,
                      run_class='clean', wet='dry')
        store.add_corners(run, [{'d': 100.0, 'section_t': 10.0}])
        store.add_metrics(session, run, [{'name': 'corner.loss', 'value': 0.1, 'count': 1}])
        store.add_trace(run, [tuple(v + seed + n for v in row) for row in ROWS])
        ids.append(run)
    store.commit()
    return store, car, session, ids


def assert_whole(store, runs):
    """Each run is there with its trace, corners and metrics."""
    for run in runs:
        assert store.run(run) is not None, run
        assert store.trace(run) is not None, run
        assert len(store.corners(run)) == 1, run
        assert store.run_metrics(run), run


def test_the_trace_cap_keeps_every_pb_of_the_timeline(tmp_path):
    store, car, session, ids = build(tmp_path)
    pbs = [ids[i] for i in PBS]
    assert store.pb_runs() == set(pbs)
    dropped = store.prune_traces(cap=1)
    assert dropped == len(ids) - len(pbs)
    assert_whole(store, pbs)
    for i, run in enumerate(ids):                                          # the others lose their trace, nothing else
        assert store.run(run) is not None and len(store.corners(run)) == 1 and store.run_metrics(run)
        assert (store.trace(run) is None) == (i not in PBS)


def test_the_cap_waits_while_a_repair_has_runs_queued(tmp_path):
    store, car, session, ids = build(tmp_path)
    store.queue_reanalysis([ids[0]])
    assert store.prune_traces(cap=1) == 0
    assert {r[0] for r in store._do('SELECT run FROM traces')} == set(ids)


def test_a_queued_pb_keeps_its_class_and_stays_a_pb(tmp_path):
    store, car, session, ids = build(tmp_path)
    store.requeue_runs([ids[i] for i in PBS])                              # a data repair's re-analysis
    assert {store.run(ids[i])['run_class'] for i in PBS} == {'clean'}
    assert store.pb_runs() == {ids[i] for i in PBS}
    assert store.prune_traces(cap=1) == 0
    for run in ids[:len(PBS)]:
        store.reanalysed(run)
    store.reanalysed(ids[5])
    store.prune_traces(cap=1)
    assert_whole(store, [ids[i] for i in PBS])


def test_a_pb_with_offs_or_a_later_pb_ranked_after_a_restart_is_kept(tmp_path):
    store, car, session, ids = build(tmp_path, times=(230.0, 220.0, 210.0))
    store._do("UPDATE runs SET run_class = 'off' WHERE id = ?", (ids[1],))
    store._do("UPDATE runs SET run_class = 'restart' WHERE id = ?", (ids[2],))     # no PB: not ranked
    assert store.pb_runs() == {ids[0], ids[1]}
    store.prune_traces(cap=1)
    assert_whole(store, [ids[0], ids[1]])
    assert store.trace(ids[2]) is None


def test_forgetting_a_car_keeps_its_pbs(tmp_path):
    store, car, session, ids = build(tmp_path)
    store.forget_model('p', 'acr/a')
    store.prune_traces(cap=1)
    assert_whole(store, [ids[i] for i in PBS])
    assert store.pb_runs() == {ids[i] for i in PBS}


def test_merging_a_car_keeps_the_pbs_of_both(tmp_path):
    store, car, session, ids = build(tmp_path)
    other = store.car_id('p', 'acr/b', 'acr')
    s2 = store.start_session('p', other, 'acr', 2.0)
    run = store.start_run(s2, 1, 50.0, STAGE, 'acr', 5000.0)
    store.end_run(run, ended=300.0, distance=5000.0, finished=1, result_time=200.0, course=4900.0, run_class='clean',
                  wet='dry')
    store.add_corners(run, [{'d': 100.0, 'section_t': 10.0}])
    store.add_metrics(s2, run, [{'name': 'corner.loss', 'value': 0.1, 'count': 1}])
    store.add_trace(run, ROWS)
    assert store.merge_car('p', 'acr/b', 'acr/a') == 1
    store.prune_traces(cap=1)
    assert_whole(store, [ids[i] for i in PBS] + [run])


def test_moving_and_splitting_sessions_keep_the_pbs(tmp_path):
    store, car, session, ids = build(tmp_path)
    other = store.car_id('p', 'acr/b', 'acr')
    new = store.split_runs([ids[5], ids[6]], other)
    assert len(new) == 1
    store.move_session(new[0], car)
    store.prune_traces(cap=1)
    assert_whole(store, [ids[i] for i in PBS])


def test_no_pruning_path_deletes_a_run(tmp_path):
    # there is no retention that removes runs: the cap only drops traces, and a session with runs is never dropped
    store, car, session, ids = build(tmp_path)
    store.prune_traces(cap=1)
    assert not store.drop_session_if_empty(session)
    assert store._do('SELECT COUNT(*) FROM runs').fetchone()[0] == len(ids)


def merge_module():
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    spec = importlib.util.spec_from_file_location('merge_db', os.path.join(here, '..', 'scripts',
                                                                           'merge-telemetry-db.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_merge_tool_keeps_both_files_pbs_whole(tmp_path):
    merge_db = merge_module()
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    ta, ia = build(tmp_path / 'a', times=(230.0, 220.0))[0::3]
    tb, ib = build(tmp_path / 'b', times=(215.0, 205.0), seed=500)[0::3]
    for s in (ta, tb):
        s._do('UPDATE runs SET started = started + ? WHERE 1', (1e6 if s is tb else 0,))
        s.commit()
        s.db.close()
    target, source = str(tmp_path / 'a' / 'telemetry.db'), str(tmp_path / 'b' / 'telemetry.db')
    merge_db.run_merge(target, source, {'p': 'p'}, dry_run=False, workdir=str(tmp_path / 'work'),
                       backup_dir=str(tmp_path / 'backup'), out=lambda line: None)
    store = open_store(target)
    pbs = store.pb_runs()
    assert len(pbs) == 4                                                  # 230, 220, then the source's 215 and 205
    # a ported run's corners and metrics are worked out again from its trace (the tool's design: it ports no derived
    # rows); its class stays and the cap waits for that, so the PB keeps its trace and is made whole again
    for run in pbs:
        assert store.run(run)['run_class'] == 'clean' and store.trace(run) is not None
    assert store.reanalysis_pending() == 2                                # the ported PBs wait for it
    assert store.prune_traces(cap=1) == 0                                 # nothing is pruned meanwhile
    assert all(store.trace(run) is not None for run in pbs)
    store.close()


def test_a_pb_replaced_by_a_richer_duplicate_in_the_merge_tool_stays_a_pb_with_its_trace(tmp_path):
    from tests.test_merge_db import drive, connect
    merge_db = merge_module()
    t, s = str(tmp_path / 't.db'), str(tmp_path / 's.db')
    for path, clock, at in ((t, False, 1000.0), (s, True, 1001.0)):       # the same drive; the source's is on the game's clock
        st = open_store(path)
        st.begin()
        drive(st, 'P', 'acr/Car', at, seed=1, clock=clock)
        st.commit()
        st.db.close()
    plan = merge_db.run_merge(t, s, {'P': 'P'}, dry_run=False, workdir=str(tmp_path / 'work'),
                              backup_dir=str(tmp_path / 'backup'), out=lambda line: None)
    assert plan.counts['runs']['replace'] == 1
    store = open_store(t)
    [(run,)] = store._do('SELECT id FROM runs').fetchall()
    assert store.run(run)['run_class'] == 'clean' and store.trace(run) is not None
    assert store.pb_runs() == {run}
    store.prune_traces(cap=1)
    assert store.trace(run) is not None
    store.close()
