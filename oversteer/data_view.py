"""The Telemetry > Data view's API (docs/telemetry-ui-design.md, "Data"): the stored runs to browse and filter, one
run's coach calls, sectors and potential, and a stage's PB history and times trend. Only reads (a Reader), and only
what the store holds: nothing is worked out here that the Run view and the coach do not already show."""

import logging
import re
import statistics

from . import coach, coach_context, run_analysis

CLASSES = ('clean', 'learning', 'off', 'partial', 'restart')
MAX_PAGE = 200
SEARCH_MAX = 60


def display_name(name):
    """A stored car name for display: underscores read as spaces ('Alpine_A110' is 'Alpine A110'). The database keeps
    its own spelling."""
    return name if not name else re.sub(r'\s+', ' ', name.replace('_', ' ')).strip()


def _stage_name(stage, name):
    return coach._stage_name(stage, {'name': name}) if stage else None


def index(reader, profile):
    """What the filters offer: games, cars (id, ids, name, game: one per displayed name), stages (key, name, game, runs), surfaces and disciplines, the profile's."""
    cars = reader.car_list(profile)
    rows = reader._rows(
        'SELECT r.stage, st.name, c.game, COUNT(*) FROM runs r JOIN sessions s ON r.session = s.id '
        'JOIN cars c ON c.id = s.car LEFT JOIN stages st ON st.key = r.stage '
        'WHERE c.profile = ? AND r.stage IS NOT NULL AND r.ended IS NOT NULL GROUP BY r.stage ORDER BY st.name, r.stage',
        (profile,))
    def distinct(column):
        return [r[0] for r in reader._rows(
            'SELECT DISTINCT r.{0} FROM runs r JOIN sessions s ON r.session = s.id JOIN cars c ON c.id = s.car '
            'WHERE c.profile = ? AND r.{0} IS NOT NULL ORDER BY r.{0}'.format(column), (profile,))]
    return {'surfaces': distinct('surface'), 'disciplines': distinct('discipline'), 'games': sorted({c['game'] for c in cars if c['game']}),
            'cars': _car_groups(cars),
            'stages': [{'key': k, 'name': _stage_name(k, n), 'game': g, 'runs': n_} for k, n, g, n_ in rows],
            'classes': list(CLASSES)}


def _car_groups(cars):
    """The cars as the filters list them: one per game and displayed name, so a car stored under two spellings is one
    ({id (the first), ids, name, game}); each car keeps its own PBs, only the lists and the stats join them."""
    groups = {}
    for c in sorted(cars, key=lambda c: c['id']):
        name = display_name(c['name'])
        g = groups.setdefault((c['game'], name.casefold()), {'id': c['id'], 'ids': [], 'name': name, 'game': c['game']})
        g['ids'].append(c['id'])
    return sorted(groups.values(), key=lambda g: (g['name'].casefold(), g['id']))


def pb_history(reader, stage, car):
    """The PB timeline of a car on a stage, oldest first: [{run, time, started, gain, run_class}], each ranked finished run
    (PB_CLASSES) quicker than all before it (the runs pb_runs() keeps whatever happens: PBs are never deleted). The
    last is the PB; a car with a run on the game's own clock there is ranked on those runs only."""
    runs = reader.stage_runs(stage, car=car, limit=100000, ranked=True)
    out, best = [], None
    for r in sorted(runs, key=lambda r: (r['started'] or 0, r['id'])):
        if r['finished'] != 1 or not r['result_time'] or r['run_class'] not in coach_context.PB_CLASSES:
            continue
        if best is None or r['result_time'] < best:
            out.append({'run': r['id'], 'time': r['result_time'], 'started': r['started'], 'run_class': r['run_class'],
                        'gain': None if best is None else r['result_time'] - best})
            best = r['result_time']
    return out


def stage_detail(reader, stage, car_id):
    """`data/stage`: the PB history and the times trend of a car on a stage, with its sum of best and potential layers:
    {stage, name, car, car_name, pb ({run, time}), history, trend ([{run, started, time, run_class, pb}], every finished
    run, oldest first), sob, potential ({user, grip, car}), runs}."""
    car = reader.car_by_id(car_id)
    row = reader.stage(stage)
    history = pb_history(reader, stage, car_id)
    pbs = {h['run'] for h in history}
    all_runs = sorted(reader.stage_runs(stage, car=car_id, limit=100000), key=lambda r: (r['started'] or 0, r['id']))
    trend = [{'run': r['id'], 'started': r['started'], 'time': r['result_time'], 'run_class': r['run_class'],
              'pb': r['id'] in pbs} for r in all_runs if r['finished'] == 1 and r['result_time']]
    pb = reader.stage_pb_builds(stage, car_id)['pb']
    pot = None
    try:
        pot = run_analysis.stage_potential(reader, {'stage': stage, 'car': car_id})
    except Exception:
        logging.exception("data view: potential of %s", stage)
    return {'stage': stage, 'name': _stage_name(stage, (row or {}).get('name')), 'car': car_id,
            'car_name': display_name((car or {}).get('name') or (car or {}).get('key')),
            'pb': {'run': pb['run'], 'time': pb['time']} if pb else None, 'history': history, 'trend': trend,
            'sob': (pot or {}).get('user'), 'potential': None if pot is None else {k: pot[k] for k in ('user', 'grip', 'car')},
            'runs': len(all_runs)}


def runs_page(reader, profile, query, limit=50, offset=0):
    """`data/runs`: {total, runs: [...]} newest first, filtered by `query` (strings): game, car (id, or ids joined by commas), stage (key),
    session (id), class (one of CLASSES), surface, discipline, from and to (dates as epoch seconds), q (a text in the stage
    name or key). Each run: id, n, session, session_started, started, game, car, car_name, stage, stage_name, time (None
    unless finished), finished, run_class, surface, discipline, wet, offs (events of kind 'off'), pb (the PB now),
    pb_set (it was a PB when it was set), delta (its time less the PB's; None between the game's clock and ours), trace."""
    where, args = ['c.profile = ?', 'r.ended IS NOT NULL'], [profile]

    def add(sql, *values):
        where.append(sql)
        args.extend(values)
    if query.get('game'):
        add('c.game = ?', query['game'])
    if query.get('car'):
        ids = [_num(i) for i in query['car'].split(',')[:50]]            # one car, or the ids of one car stored twice
        add('s.car IN ({})'.format(', '.join('?' * len(ids))), *ids)
    if query.get('stage'):
        add('r.stage = ?', query['stage'])
    if query.get('session'):
        add('r.session = ?', _num(query['session']))
    if query.get('class'):
        if query['class'] == 'unclassified':
            add('r.run_class IS NULL')
        else:
            add('r.run_class = ?', query['class'])
    if query.get('surface'):
        add('r.surface = ?', query['surface'])
    if query.get('discipline'):
        add('r.discipline = ?', query['discipline'])
    if query.get('from'):
        add('r.started >= ?', float(_num(query['from'])))
    if query.get('to'):
        add('r.started < ?', float(_num(query['to'])))
    if query.get('q'):
        text = '%' + query['q'].strip()[:SEARCH_MAX].replace('\\', '\\\\').replace('%', '\\%').replace('_', '\\_') + '%'
        add("(st.name LIKE ? ESCAPE '\\' OR r.stage LIKE ? ESCAPE '\\')", text, text)
    base = ('FROM runs r JOIN sessions s ON r.session = s.id JOIN cars c ON c.id = s.car '
            'LEFT JOIN stages st ON st.key = r.stage WHERE ' + ' AND '.join(where))
    total = reader._rows('SELECT COUNT(*) ' + base, tuple(args))[0][0]
    limit = max(1, min(MAX_PAGE, limit))
    rows = reader._rows(
        'SELECT r.id, r.n, r.session, s.started, r.started, c.game, s.car, COALESCE(c.name, c.key), r.stage, st.name, '
        'r.result_time, r.finished, r.run_class, r.surface, r.discipline, r.wet, '
        "(SELECT COUNT(*) FROM events e WHERE e.run = r.id AND e.kind = 'off') " + base +
        ' ORDER BY r.started DESC, r.id DESC LIMIT ? OFFSET ?', tuple(args) + (limit, max(0, offset)))
    out, pbs, histories = [], {}, {}
    names = ('id', 'n', 'session', 'session_started', 'started', 'game', 'car', 'car_name', 'stage', 'stage_name_raw',
             'time', 'finished', 'run_class', 'surface', 'discipline', 'wet', 'offs')
    traces = reader.trace_runs([r[0] for r in rows])
    for row in rows:
        run = dict(zip(names, row))
        stage, car = run['stage'], run['car']
        run['stage_name'] = _stage_name(stage, run.pop('stage_name_raw'))
        run['car_name'] = display_name(run['car_name'])
        if run['finished'] != 1:
            run['time'] = None
        if stage and (stage, car) not in pbs:
            pbs[(stage, car)] = reader.stage_pb_builds(stage, car)['pb']
            histories[(stage, car)] = {h['run'] for h in pb_history(reader, stage, car)}
        pb = pbs.get((stage, car))
        run['pb'] = bool(pb) and pb['run'] == run['id']
        run['pb_set'] = run['id'] in histories.get((stage, car), ())
        # (a run timed on the game's clock and one on our own are not on one scale: no delta between them)
        same = bool(pb) and (reader.run_clock(run['id']) == 'game') == (reader.run_clock(pb['run']) == 'game')
        run['delta'] = None if run['time'] is None or not pb or not same or run['run_class'] == 'partial' \
            else run['time'] - pb['time']
        run['trace'] = run['id'] in traces
        out.append(run)
    return {'total': total, 'runs': out}


def run_detail(reader, profile, run_id, path=None):
    """`data/runs/<id>`: one run's coach calls (the coach's tips placed on it, as the Run view has them), its sectors
    and sections against the PB (None without a trace), the stage's sum of best and potential layers, and its offs."""
    run = reader.run(run_id)
    if run is None:
        return None
    tips = run_analysis.car_tips(reader, profile, run['car'], path) if run['car'] is not None else []
    head = run_analysis.head(reader, run_id, tips)
    sectors = sections = None
    if run['stage'] and reader.trace_runs([run_id]):
        try:
            found = run_analysis.analysis(reader, run_id, 'pb', run_analysis.STEP, path)
        except Exception:
            logging.exception("data view: analysis of run %s", run_id)
            found = None
        if found:
            sectors = found['sectors']
            sections = [{k: s[k] for k in ('i', 'name', 'time', 'ref_time', 'loss', 'off')} for s in found['sections'] or []]
    pot = head['potential']
    return {'id': run_id, 'advice': head['advice'], 'compare': head['compare'], 'delta_pb': head['delta_pb'],
            'sectors': sectors, 'sections': sections,
            'sob': (pot or {}).get('user'), 'potential': None if pot is None else {k: pot[k] for k in ('user', 'grip', 'car')},
            'offs': [{'class': e['class'], 'd0': e['d0'], 'd1': e['d1'], 't0': e['t0']} for e in reader.events(run_id, 'off')]}


def stats(reader, profile):
    """`data/stats`: the totals per game and the driving per car, from the sessions and runs the store holds.
    {games: [{game, distance (m), moving_time (s), sessions, runs, stages, cars}], cars: [{name, game, ids, sessions,
    runs, finished, stages, distance, moving_time}] (a car stored under two spellings is one, as in the filters;
    most driven first)}. The time is the sessions' moving time (the car going), the distance the sessions'."""
    cars = reader.car_list(profile)
    groups = {c['id']: g for g in _car_groups(cars) for c in cars if c['id'] in g['ids']}
    out = {}
    for g in _car_groups(cars):
        out[g['id']] = dict(g, sessions=0, runs=0, finished=0, distance=0.0, moving_time=0.0, _stages=set())
    for car, n, dist, moving in reader._rows(
            'SELECT s.car, COUNT(*), SUM(s.distance), SUM(s.moving_time) FROM sessions s JOIN cars c ON c.id = s.car '
            'WHERE c.profile = ? GROUP BY s.car', (profile,)):
        row = out[groups[car]['id']]
        row['sessions'] += n
        row['distance'] += dist or 0.0
        row['moving_time'] += moving or 0.0
    for car, stage, n, done in reader._rows(
            'SELECT s.car, r.stage, COUNT(*), SUM(r.finished = 1) FROM runs r JOIN sessions s ON r.session = s.id '
            'JOIN cars c ON c.id = s.car WHERE c.profile = ? AND r.ended IS NOT NULL GROUP BY s.car, r.stage',
            (profile,)):
        row = out[groups[car]['id']]
        row['runs'] += n
        row['finished'] += done or 0
        if stage:
            row['_stages'].add(stage)
    per_game = {}
    for row in out.values():
        g = per_game.setdefault(row['game'], {'game': row['game'], 'distance': 0.0, 'moving_time': 0.0, 'sessions': 0,
                                              'runs': 0, 'stages': set(), 'cars': 0})
        g['distance'] += row['distance']
        g['moving_time'] += row['moving_time']
        g['sessions'] += row['sessions']
        g['runs'] += row['runs']
        g['stages'] |= row['_stages']
        g['cars'] += 1
    for g in per_game.values():
        g['stages'] = len(g['stages'])
    cars_out = []
    for row in sorted(out.values(), key=lambda r: (-r['moving_time'], r['name'].casefold())):
        row['stages'] = len(row.pop('_stages'))
        cars_out.append(row)
    return {'games': sorted(per_game.values(), key=lambda g: (-g['moving_time'], g['game'] or '')), 'cars': cars_out}


def car_stats(reader, profile, ids):
    """`data/stats/car?car=<ids>`: one car's (its ids') driving in numbers, or None where none is the profile's.
    {name, game, shifts: [{gear, rpm (median), n}] (the flat-out changes up one gear, the launch's first change left out),
    launch: {n, best, median} (seconds to 50 km/h from the release, the launch events of the runs that began standing:
    the runs' traces begin at 3 m/s, so no 0-100 km/h or 0-60 mph can be read; None without one)}."""
    cars = {c['id']: c for c in reader.car_list(profile)}
    ids = [i for i in ids if i in cars]
    if not ids:
        return None
    marks = ', '.join('?' * len(ids))
    by_gear = {}
    for gear, rpm in reader._rows(
            'SELECT h.gear, h.rpm FROM shifts h JOIN sessions s ON h.session = s.id WHERE s.car IN ({}) '
            "AND h.direction = 'up' AND h.flat_out = 1 AND h.rpm > 0 AND h.gear > 0 AND h.gear_to = h.gear + 1 "
            "AND (h.flags IS NULL OR h.flags NOT LIKE '%launch%')".format(marks), tuple(ids)):
        by_gear.setdefault(gear, []).append(rpm)
    times = [t for (t,) in reader._rows(
        'SELECT e.value FROM events e JOIN runs r ON e.run = r.id JOIN sessions s ON r.session = s.id '
        "WHERE s.car IN ({}) AND e.kind = 'launch' AND e.value IS NOT NULL AND e.value > 0".format(marks), tuple(ids))]
    first = cars[ids[0]]
    return {'name': display_name(first['name']), 'game': first['game'],
            'shifts': [{'gear': g, 'rpm': statistics.median(v), 'n': len(v)} for g, v in sorted(by_gear.items())],
            'launch': {'n': len(times), 'best': min(times), 'median': statistics.median(times)} if times else None}


def _num(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return float(text) if text not in (None, '') else -1
