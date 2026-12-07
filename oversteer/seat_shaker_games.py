"""What each game's telemetry shows at a gear change, built from recordings by scripts/seat-shaker-table.py (do not edit by
hand).

Every gear change clunks, at the gear change. size: which causal estimate sizes it ('accel': the longitudinal acceleration's
step 20 ms on; 'drive': the drive torque before the change; 'mismatch': the rpm the new gear forces against the engine's), the
one whose correlation r with the game's real jolt (its peak step within 0.3 s) is at least 0.7; None: a fixed small clunk.
The estimate is normalised by the car's own median live. rings: whether the 1.5 to 7 Hz band of the acceleration rings after the
event more often than at random stretches, per kind of event ('shift', 'lash'): where it does, the surge and the lash clunk
play. A game not here shows nothing: a fixed small clunk at the gear change."""

GAMES = {
    'acr': {'size': None, 'r': {'accel': 0.1, 'drive': 0.11, 'mismatch': 0.0}, 'rings': {}},
    'forza-fh': {'size': 'accel', 'r': {'accel': 0.86, 'drive': 0.32, 'mismatch': -0.07}, 'rings': {}},
    'rbr': {'size': 'accel', 'r': {'accel': 0.74, 'drive': -0.14, 'mismatch': -0.21}, 'rings': {}},
}

DEFAULT = {'size': None, 'r': {}, 'rings': {}}


def game_entry(game):
    return GAMES.get(game, DEFAULT)
