"""What each game's telemetry shows at a gear change, built from recordings by scripts/seat-shaker-table.py (do not edit by
hand).

jolt: the longitudinal acceleration jolts at the game's shifts (the median step over 0.3 s from the gear change is twice
or more that of random 0.3 s stretches, and a shuffle test says so): the clunk is fired when the step crosses `trigger` (m/s2,
the random stretches' median) and sized by it. rings: whether the 1.5 to 7 Hz band of the acceleration rings after the
event more often than at random stretches, per kind of event ('shift', 'lash'): where it does, the surge and the lash clunk
play. A game not here shows nothing: a fixed small clunk at the gear change."""

GAMES = {
    'acr': {'jolt': True, 'trigger': 1.86, 'rings': {}},
    'forza-fh': {'jolt': True, 'trigger': 0.92, 'rings': {}},
    'rbr': {'jolt': False, 'trigger': 2.57, 'rings': {}},
}

DEFAULT = {'jolt': False, 'trigger': 1.0, 'rings': {}}


def game_entry(game):
    return GAMES.get(game, DEFAULT)
