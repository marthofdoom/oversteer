"""The Telemetry > Data view's API (oversteer/data_view.py, /api/v1/data...): filters, the PB history and the trend,
a run's detail, and the read-only endpoints."""
import http.client
import json

import pytest

from oversteer.telemetry_store import open_store, open_reader, TRACE_CHANNELS
from oversteer.telemetry_web import TelemetryWeb
from oversteer import data_view

STAGE = 'acr:wales:afon-bidno-severn'
OTHER = 'acr:greece:loutraki'


@pytest.fixture
def db(tmp_path):
    path = str(tmp_path / 'telemetry.db')
    store = open_store(path)
    store.upsert_stage(STAGE, 'acr', 5000.0, 'Wales - Afon Bidno')
    store.upsert_stage(OTHER, 'acr', 6000.0, 'Greece - Loutraki')
    car = store.car_id('p', 'acr/a', 'acr', 'Alpha')
    other = store.car_id('p', 'acr/b', 'acr', 'Beta')
    store.car_id('elsewhere', 'acr/c', 'acr', 'Gamma')                     # another profile's: never listed
    rows = [tuple(float(i + c) for c in range(len(TRACE_CHANNELS))) for i in range(20)]
    ids = {}

    def drive(name, session, n, started, stage, result, klass, finished=1, surface='gravel', offs=0, trace=True):
        run = store.start_run(session, n, started, stage, 'acr', 5000.0)
        store.end_run(run, ended=started + 100, distance=5000.0, finished=finished, result_time=result, course=4900.0,
                      run_class=klass, wet='dry', surface=surface, discipline='rally-stage')
        if offs:
            store.add_events(run, [{'kind': 'off', 'class': 'long', 'd0': 100.0, 'd1': 150.0}] * offs)
        if trace:
            store.add_trace(run, rows)
        ids[name] = run
    s1 = store.start_session('p', car, 'acr', 1000.0)
    drive('a1', s1, 1, 1000.0, STAGE, 200.0, 'clean')
    drive('a2', s1, 2, 2000.0, STAGE, 210.0, 'clean')                      # slower: no PB
    drive('a3', s1, 3, 3000.0, STAGE, 190.0, 'off', offs=2)                # a PB with offs
    drive('a4', s1, 4, 4000.0, STAGE, None, 'restart', finished=0)
    s2 = store.start_session('p', car, 'acr', 5000.0)
    drive('a5', s2, 1, 5000.0, OTHER, 300.0, 'clean', surface='tarmac')
    s3 = store.start_session('p', other, 'acr', 6000.0)
    drive('b1', s3, 1, 6000.0, STAGE, 195.0, 'clean', trace=False)
    store.commit()
    store.close()
    return path, ids


def runs(path, **query):
    reader = open_reader(path)
    try:
        return data_view.runs_page(reader, 'p', query)
    finally:
        reader.close()


def test_the_runs_come_newest_first_with_their_pb_and_delta(db):
    path, ids = db
    page = runs(path, car=str(1), stage=STAGE)
    by = {r['id']: r for r in page['runs']}
    assert page['total'] == 4 and [r['id'] for r in page['runs']][0] == ids['a4']
    assert by[ids['a3']]['pb'] and by[ids['a3']]['delta'] == 0.0 and by[ids['a3']]['offs'] == 2
    assert by[ids['a1']]['pb_set'] and not by[ids['a1']]['pb'] and by[ids['a1']]['delta'] == pytest.approx(10.0)
    assert not by[ids['a2']]['pb_set'] and by[ids['a2']]['delta'] == pytest.approx(20.0)
    assert by[ids['a4']]['time'] is None and by[ids['a4']]['delta'] is None and by[ids['a4']]['run_class'] == 'restart'
    assert by[ids['a3']]['stage_name'] and by[ids['a3']]['trace']


def test_the_filters(db):
    path, ids = db
    assert runs(path)['total'] == 6                                        # the profile's only
    assert {r['id'] for r in runs(path, **{'class': 'clean'})['runs']} == {ids['a1'], ids['a2'], ids['a5'], ids['b1']}
    assert [r['id'] for r in runs(path, surface='tarmac')['runs']] == [ids['a5']]
    assert runs(path, game='acr')['total'] == 6 and runs(path, game='dirt')['total'] == 0
    assert {r['id'] for r in runs(path, session=str(runs(path, car='1')['runs'][0]['session']))['runs']} == \
        {ids['a5']}
    assert runs(path, q='greece')['total'] == 1 and runs(path, q='GREECE')['total'] == 1
    assert runs(path, q='%')['total'] == 0                                 # a LIKE wildcard is text
    assert runs(path, **{'from': '4500', 'to': '5500'})['total'] == 1
    assert runs(path, discipline='rally-stage')['total'] == 6
    assert len(data_view.runs_page(open_reader(path), 'p', {}, limit=2, offset=1)['runs']) == 2
    with pytest.raises(ValueError):
        runs(path, car='x')


def test_the_pb_history_and_the_trend(db):
    path, ids = db
    reader = open_reader(path)
    found = data_view.stage_detail(reader, STAGE, 1)
    assert [h['run'] for h in found['history']] == [ids['a1'], ids['a3']]
    assert found['history'][1]['gain'] == pytest.approx(-10.0) and found['history'][0]['gain'] is None
    assert found['pb']['run'] == ids['a3'] and found['runs'] == 4
    assert [t['run'] for t in found['trend']] == [ids['a1'], ids['a2'], ids['a3']]         # a restart has no time
    assert [t['pb'] for t in found['trend']] == [True, False, True]
    index = data_view.index(reader, 'p')
    assert [c['name'] for c in index['cars']] == ['Alpha', 'Beta'] and index['surfaces'] == ['gravel', 'tarmac']
    assert {s['key'] for s in index['stages']} == {STAGE, OTHER}


@pytest.fixture
def served(db):
    path, ids = db
    web = TelemetryWeb(port=0, bind='local', reader_path=path, profile=lambda: 'p', live=lambda: {},
                       status=lambda: {}, version='x')
    assert web.start()
    yield web, ids
    web.stop()


def fetch(web, path):
    conn = http.client.HTTPConnection('127.0.0.1', web.port, timeout=5)
    conn.request('GET', path)
    response = conn.getresponse()
    body = response.read()
    conn.close()
    return response.status, json.loads(body)


def test_the_endpoints(served):
    web, ids = served
    status, body = fetch(web, '/api/v1/data')
    assert status == 200 and body['classes'][0] == 'clean'
    status, body = fetch(web, '/api/v1/data/runs?class=off')
    assert status == 200 and [r['id'] for r in body['runs']] == [ids['a3']]
    assert fetch(web, '/api/v1/data/runs?car=zz')[0] == 400
    status, body = fetch(web, '/api/v1/data/runs/{}'.format(ids['b1']))          # no trace: no sectors, no failure
    assert status == 200 and body['sectors'] is None and body['advice'] == []
    assert fetch(web, '/api/v1/data/runs/9999')[0] == 404
    status, body = fetch(web, '/api/v1/data/stage?stage={}&car=1'.format(STAGE))
    assert status == 200 and len(body['history']) == 2
    assert fetch(web, '/api/v1/data/stage?stage={}'.format(STAGE))[0] == 404
    assert fetch(web, '/api/v1/data/nothing')[0] == 404


def test_absurd_numbers_are_a_400_not_a_failure(served):
    web, ids = served
    assert fetch(web, '/api/v1/data/runs?car=99999999999999999999999')[0] == 400
    assert fetch(web, '/api/v1/data/runs?offset=99999999999999999999999')[0] == 400
    assert fetch(web, '/api/v1/data/runs/99999999999999999999999')[0] == 400
    assert fetch(web, '/api/v1/data/stage?stage=x&car=99999999999999999999999')[0] == 400


def test_no_delta_between_the_games_clock_and_ours(db):
    path, ids = db
    store = open_store(path)
    store.set_run_clock(ids['a2'], 'game')                               # then only the clock runs rank: a2 is the PB
    store.commit()
    store.close()
    by = {r['id']: r for r in runs(path, car='1', stage=STAGE)['runs']}
    assert by[ids['a3']]['delta'] is None and by[ids['a1']]['delta'] is None and by[ids['a2']]['delta'] == 0.0


# -- phase 2: car names, stats, totals, Play in Live --

def test_underscored_names_are_cleaned_for_display_only():
    assert data_view.display_name('Alpine_A110') == 'Alpine A110'
    assert data_view.display_name('  Alpine__A110 ') == 'Alpine A110' and data_view.display_name(None) is None


@pytest.fixture
def twins(tmp_path):
    path = str(tmp_path / 'telemetry.db')
    store = open_store(path)
    store.upsert_stage(STAGE, 'acr', 5000.0, 'Wales - Afon Bidno')
    a = store.car_id('p', 'acr/Alpine_A110', 'acr', 'Alpine_A110')
    b = store.car_id('p', 'acr/Alpine A110', 'acr', 'Alpine A110')
    other = store.car_id('p', 'dirt/x', 'dirt', 'Beta')
    for n, car in enumerate((a, b, other)):
        s = store.start_session('p', car, 'acr' if car != other else 'dirt', 1000.0 * (n + 1))
        store.update_session(s, distance=10000.0 * (n + 1), moving_time=1800.0 * (n + 1))
        run = store.start_run(s, 1, 1000.0 * (n + 1), STAGE, 'acr', 5000.0)
        store.end_run(run, ended=1100.0 * (n + 1), distance=5000.0, finished=1, result_time=200.0 + n, course=4900.0,
                      run_class='clean', wet='dry', surface='gravel', discipline='rally-stage')
        for gear, rpm in ((1, 6000.0), (1, 6400.0), (1, 7000.0), (2, 6500.0)):
            store.add_shift(s, run, {'at': 1.0, 'gear': gear, 'gear_to': gear + 1, 'direction': 'up', 'rpm': rpm,
                                     'flat_out': 1})
        store.add_shift(s, run, {'at': 1.5, 'gear': 1, 'gear_to': 2, 'direction': 'up', 'rpm': 3000.0, 'flat_out': 1,
                                 'flags': 'launch'})                                   # the launch's own change
        store.add_shift(s, run, {'at': 1.6, 'gear': 2, 'gear_to': 4, 'direction': 'up', 'rpm': 3000.0, 'flat_out': 1})  # a skip
        store.add_shift(s, run, {'at': 2.0, 'gear': 3, 'gear_to': 4, 'direction': 'up', 'rpm': 5000.0, 'flat_out': 0})
        store.add_events(run, [{'kind': 'launch', 'class': 'driver', 'value': 2.0 + n}])
    store.commit()
    store.close()
    return path


def test_one_car_under_two_spellings_is_one_in_the_lists(twins):
    reader = open_reader(twins)
    cars = data_view.index(reader, 'p')['cars']
    assert [(c['name'], c['ids']) for c in cars] == [('Alpine A110', [1, 2]), ('Beta', [3])]
    page = data_view.runs_page(reader, 'p', {'car': '1,2'})
    assert page['total'] == 2 and {r['car_name'] for r in page['runs']} == {'Alpine A110'}
    assert data_view.runs_page(reader, 'p', {'car': '3'})['total'] == 1
    assert data_view.stage_detail(reader, STAGE, 1)['car_name'] == 'Alpine A110'
    assert 'Alpine_A110' in {c['name'] for c in reader.car_list('p')}                # the database keeps its own spelling


def test_totals_per_game_and_the_stats_per_car(twins):
    reader = open_reader(twins)
    found = data_view.stats(reader, 'p')
    games = {g['game']: g for g in found['games']}
    assert games['acr']['distance'] == 30000.0 and games['acr']['moving_time'] == 5400.0 and games['acr']['cars'] == 1
    assert games['acr']['runs'] == 2 and games['acr']['stages'] == 1 and games['dirt']['distance'] == 30000.0
    cars = {c['name']: c for c in found['cars']}
    assert cars['Alpine A110']['ids'] == [1, 2] and cars['Alpine A110']['sessions'] == 2
    assert cars['Alpine A110']['finished'] == 2 and [c['name'] for c in found['cars']] == ['Alpine A110', 'Beta']   # a tie: by name
    stats = data_view.car_stats(reader, 'p', [1, 2])
    assert stats['name'] == 'Alpine A110'
    assert stats['shifts'] == [{'gear': 1, 'rpm': 6400.0, 'n': 6}, {'gear': 2, 'rpm': 6500.0, 'n': 2}]   # flat-out up only
    assert stats['launch'] == {'n': 2, 'best': 2.0, 'median': 2.5}
    assert data_view.car_stats(reader, 'p', [99]) is None and data_view.car_stats(reader, 'other', [1]) is None


def test_the_stats_endpoints(twins):
    web = TelemetryWeb(port=0, bind='local', reader_path=twins, profile=lambda: 'p', live=lambda: {},
                       status=lambda: {}, version='x')
    assert web.start()
    try:
        status, body = fetch(web, '/api/v1/data/stats')
        assert status == 200 and len(body['games']) == 2
        status, body = fetch(web, '/api/v1/data/stats/car?car=1,2')
        assert status == 200 and body['launch']['n'] == 2
        assert fetch(web, '/api/v1/data/stats/car?car=99')[0] == 404
        assert fetch(web, '/api/v1/data/stats/car?car=x')[0] == 400
        assert fetch(web, '/api/v1/data/stats/car?car=99999999999999999999999')[0] == 404
        assert fetch(web, '/api/v1/cars')[1][0]['name'] == 'Alpine A110'
    finally:
        web.stop()


def test_play_in_live_runs_a_stored_run_through_a_live_buffer(served):
    web, ids = served
    status, body = fetch(web, '/api/v1/data/runs/{}/replay'.format(ids['a3']))        # the PB: against the next best
    assert status == 200 and body['run']['id'] == ids['a3'] and body['run']['car']['name'] == 'Alpha'
    assert len(body['samples']) == len(body['rows']) == 20 and body['channels'][0] == 't'
    assert body['ref']['run'] == ids['a1'] and body['ref']['pb'] is False and body['ref_status'] == 'ready'
    assert body['final']['time'] == 190.0 and body['final']['delta'] == pytest.approx(-10.0)
    assert body['rows'][5][0] is not None and body['marks'][0]['i'] == 0
    status, body = fetch(web, '/api/v1/data/runs/{}/replay?vs={}'.format(ids['a1'], ids['a2']))     # against a chosen run
    assert status == 200 and body['ref']['run'] == ids['a2'] and body['final']['delta'] == pytest.approx(-10.0)
    status, body = fetch(web, '/api/v1/data/runs/{}/replay'.format(ids['a1']))        # the PB is another run
    assert body['ref']['run'] == ids['a3'] and body['ref']['pb'] is True
    status, body = fetch(web, '/api/v1/data/runs/{}/replay'.format(ids['a4']))        # not finished: no final
    assert status == 200 and body['final'] is None


def test_play_in_live_refuses_what_it_cannot_play(served):
    web, ids = served
    status, body = fetch(web, '/api/v1/data/runs/{}/replay'.format(ids['b1']))        # its trace was dropped
    assert status == 404 and 'no trace' in body['error']
    assert fetch(web, '/api/v1/data/runs/9999/replay')[0] == 404
    assert fetch(web, '/api/v1/data/runs/{}/replay?vs={}'.format(ids['a1'], ids['a4']))[0] == 404    # unfinished
    assert fetch(web, '/api/v1/data/runs/{}/replay?vs={}'.format(ids['a1'], ids['b1']))[0] == 404    # its car is another
    assert fetch(web, '/api/v1/data/runs/{}/replay?vs=zz'.format(ids['a1']))[0] == 404
    assert fetch(web, '/api/v1/data/runs/99999999999999999999999/replay')[0] == 400
