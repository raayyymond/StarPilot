"""The limits of the calibration that are set by decision, each defined here once."""

STATIC_LEAN_LIMIT_DEG = 20.0      # true mounting lean, compared with abs(estimate) + sigma (mount.py).  The "moved" checks do not read it.
TRUSTED_RANGE_CEILING_M = 8.5     # trustedRangeM is never above this; only ever a minimum over what the formula gives
