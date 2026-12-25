"""The limits of the calibration that are set by decision, each defined here once."""

STATIC_LEAN_LIMIT_DEG = 20.0      # true mounting lean, compared with abs(estimate) + sigma (mount.py).  The "moved" checks do not read it.
