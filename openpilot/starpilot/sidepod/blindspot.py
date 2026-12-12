"""The lane-change hook of the side pods (design 7.4, revised): modeld reads `podTracks`, this module turns it into the
`(left, right)` booleans that `DesireHelper.update(..., pod_blindspot=...)` ORs into its own blind-spot test.

Rules: the pod can only ADD a block.  `None` (preference off, message missing, stale, malformed) means "no input" and leaves
`DesireHelper` bit-identical to the unmodified function.  A side is True only when the message is younger than STALE_NS (by
`logMonoTime`, the comma boot clock) and that side's zone state is `occupied`; `free` and `unknown` are False.  The preference is
`blockLaneChange` of the side-pod preferences (default false) and is re-read at most once per PREFERENCE_PERIOD_NS.
"""
from openpilot.starpilot.sidepod import preferences

STALE_NS = 300_000_000
PREFERENCE_PERIOD_NS = 1_000_000_000
OCCUPIED = "occupied"


def pod_zone_blocks(msg, log_mono_time_ns, now_ns):
  """(left, right) from one podTracks reader; (False, False) when stale or malformed."""
  try:
    if msg is None or log_mono_time_ns <= 0 or now_ns - log_mono_time_ns > STALE_NS or now_ns < log_mono_time_ns - STALE_NS:
      return (False, False)
    return (str(msg.left.state) == OCCUPIED, str(msg.right.state) == OCCUPIED)
  except Exception:
    return (False, False)


class PodBlindspot:
  def __init__(self, params, read=preferences.block_lane_change):
    self.params = params
    self.read = read
    self.enabled = False
    self.checked_ns = None

  def sample(self, sm, now_ns):
    """-> (left, right) or None; `now_ns` and `sm.logMonoTime` are on the comma boot clock."""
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
