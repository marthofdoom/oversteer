"""Match the car's steering rotation: the wheel's range (lock to lock, degrees) set to the car's own.

RBR is exact: the wheel's whole range maps to the car's full lock, twice the car's steering_wheel_lock_deg (rbr_fingerprint.steering_range).
ACR and Forza Horizon send no steering wheel angle and have no table of it: the estimate is lock to lock = 2 x the learnt road-wheel lock x
an ASSUMED overall ratio (ffb_carprops.STEER_RATIO 13 for ACR, Forza's constant 14), so it is labelled estimated. (The learnt ratio is
not used: it is read from the wheel's own range, so matching to it would only confirm the current range.)

A change of range under a playing force would be a jump of the game's steering for the same wheel angle, and each write makes the driver reset
its dynamics (a 100 ms fade), so the estimated range is written once per car, stationary and centred (may_apply), and the profile's is put back
when the switch goes off."""
import math

RANGE_MIN = 180                  # degrees: no estimate below this


def estimate_deg(lock_rad, ratio):
    """Lock to lock in degrees from the road-wheel lock (rad, one side) and an overall steering ratio, None where either is unusable."""
    if not (isinstance(lock_rad, (int, float)) and isinstance(ratio, (int, float)) and math.isfinite(lock_rad) and math.isfinite(ratio)
            and lock_rad > 0.0 and ratio > 0.0):
        return None
    return 2.0 * math.degrees(lock_rad) * ratio


def clamp(deg, max_range):
    """The range to ask the wheel for: whole degrees within RANGE_MIN..max_range."""
    return int(round(min(max(deg, RANGE_MIN), max_range)))


CENTRED_DEG = 10.0               # the wheel within this of the centre
STILL_MS = 1.0                   # the car slower than this (m/s)


def may_apply(speed, axis_raw, range_deg):
    """Whether the range may be changed now: the car stationary (speed < STILL_MS) and the wheel within CENTRED_DEG of the centre. A range write
    makes the driver reset its dynamics stage (a 100 ms fade of damping and friction), so it is made once, then, never while driving."""
    if speed is None or axis_raw is None or not range_deg or speed >= STILL_MS:
        return False
    return abs((axis_raw - 32768) / 32768.0 * range_deg / 2.0) < CENTRED_DEG
