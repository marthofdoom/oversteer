"""Match the car's steering rotation: the wheel's range (lock to lock, degrees) set to the car's own.

RBR is exact: the wheel's whole range maps to the car's full lock, twice the car's steering_wheel_lock_deg (rbr_fingerprint.steering_range).
ACR and Forza Horizon send no steering wheel angle and have no table of it: the estimate is lock to lock = 2 x the learnt road-wheel lock x
an ASSUMED overall ratio (ffb_carprops.STEER_RATIO 13 for ACR, Forza's constant 14), so it is labelled estimated. (The learnt ratio is
not used: it is read from the wheel's own range, so matching to it would only confirm the current range.)

A change of range under a playing force would be a jump of the game's steering for the same wheel angle, so RangeGlide takes the range
there at a bounded rate."""
import math

RANGE_MIN = 180                  # degrees: no estimate below this
RATE = 60.0                      # deg/s the range glides at (900 to 540 in 6 s)
MIN_STEP = 1                     # degrees: a smaller step is not written
APPLY_BELOW = 0.05               # share the estimate must differ from the applied range by before it is followed (no hunting)


def estimate_deg(lock_rad, ratio):
    """Lock to lock in degrees from the road-wheel lock (rad, one side) and an overall steering ratio, None where either is unusable."""
    if not (isinstance(lock_rad, (int, float)) and isinstance(ratio, (int, float)) and math.isfinite(lock_rad) and math.isfinite(ratio)
            and lock_rad > 0.0 and ratio > 0.0):
        return None
    return 2.0 * math.degrees(lock_rad) * ratio


def clamp(deg, max_range):
    """The range to ask the wheel for: whole degrees within RANGE_MIN..max_range."""
    return int(round(min(max(deg, RANGE_MIN), max_range)))


class RangeGlide:
    """The range taken to a target at RATE deg/s: step(dt) gives the next range to write (whole degrees) or None when there is nothing to write."""

    def __init__(self, rate=RATE):
        self.rate = rate
        self.target = None
        self._at = None              # the range as the glide has it, a float

    def start(self, current, target):
        """Glide from `current` to `target` (both degrees)."""
        self._at, self.target = float(current), float(target)

    @property
    def active(self):
        return self.target is not None and self._at is not None and abs(self.target - self._at) >= MIN_STEP

    def step(self, dt):
        if not self.active:
            self.target = None
            return None
        move = min(abs(self.target - self._at), self.rate * dt)
        self._at += math.copysign(move, self.target - self._at)
        return int(round(self._at))
