"""The lane-change hook of the side pods (design 7.4, revised): modeld reads `podTracks`, this module turns it into the
`(left, right)` booleans that `DesireHelper.update(..., pod_blindspot=...)` ORs into its own blind-spot test.

Rules: the pod can only ADD a block.  `None` (preference off, message missing, stale, malformed) means "no input" and leaves
`DesireHelper` bit-identical to the unmodified function.  A side is True only when the message is younger than STALE_NS and that
side's zone state is `occupied` and its calibration is flagged `calibrationMeasured`; `free`, `unknown` and a zone from a
calibration that is not "measured" (nominal / example: published for inspection only) are False, so an unmeasured calibration
can neither add nor remove a block.  The preference is `blockLaneChange` of the side-pod preferences (default false) and is
re-read at most once per PREFERENCE_PERIOD_NS.

Clock: `podTracks` is published by a Python process through `messaging.new_message`, which stamps `logMonoTime` with
time.monotonic() (CLOCK_MONOTONIC), not the boot clock that C++ publishers use.  `now_ns` must be the same clock (modeld's
`mono_now_ns`); with the boot clock the age would be wrong by (boot - monotonic) and above 300 ms the pod would never block.
"""
from openpilot.starpilot.sidepod import preferences

STALE_NS = 300_000_000
PREFERENCE_PERIOD_NS = 1_000_000_000
OCCUPIED = "occupied"


def pod_zone_blocks(msg, log_mono_time_ns, now_ns):
  """(left, right) from one podTracks reader; (False, False) when stale or malformed.  Both times on the monotonic clock."""
  try:
    if msg is None or log_mono_time_ns <= 0 or now_ns - log_mono_time_ns > STALE_NS or now_ns < log_mono_time_ns - STALE_NS:
      return (False, False)
    return tuple(str(z.state) == OCCUPIED and bool(z.calibrationMeasured) for z in (msg.left, msg.right))
  except Exception:
    return (False, False)


class PodBlindspot:
  def __init__(self, params, read=preferences.block_lane_change):
    self.params = params
    self.read = read
    self.enabled = False
    self.checked_ns = None

  def sample(self, sm, now_ns):
    """-> (left, right) or None; `now_ns` and `sm.logMonoTime` are on the same clock: CLOCK_MONOTONIC (see the module docstring)."""
    if self.checked_ns is None or now_ns - self.checked_ns >= PREFERENCE_PERIOD_NS or now_ns < self.checked_ns:
      self.checked_ns = now_ns
      try:
        self.enabled = bool(self.read(self.params))
      except Exception:
        self.enabled = False
    if not self.enabled:
      return None
    try:
      return pod_zone_blocks(sm['podTracks'], int(sm.logMonoTime['podTracks']), now_ns)
    except Exception:
      return (False, False)
