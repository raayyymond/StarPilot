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

Verdict time (delay compensation): a zone carries `verdictTimeNs`, the boot-clock time its verdict refers to.  When it is stated (non-zero) and the
boot clock is known, a verdict older than VERDICT_MAX_NS (or further ahead than STALE_NS) is not used: that side reads False, like a stale message.
0 (an old message, an unknown zone) = not stated: judged by the message age alone, as before.  Only `occupied` can ever add a block, so ignoring a
verdict never reads as `free`.
"""
import time

from openpilot.starpilot.sidepod import preferences
from openpilot.starpilot.sidepod.limits import latency_budget_ns, verdict_max_ns

STALE_NS = 300_000_000
VERDICT_MAX_NS = verdict_max_ns(latency_budget_ns())     # the daemon's own limit (CYCLE + D + 2 x PUBLISH_PERIOD, same constants and the same
# PODTRACKD_LATENCY_BUDGET_MS setting: limits.py) plus a 100 ms allowance: 400 ms at the default budget, 550 ms at D = 250 ms
PREFERENCE_PERIOD_NS = 1_000_000_000
OCCUPIED = "occupied"


def verdict_fresh(zone, boot_now_ns):
  """False for a zone whose stated verdict time is too old (or too far ahead) against the boot clock; True when not stated or no clock."""
  try:
    v = int(zone.verdictTimeNs)
  except Exception:
    return True
  if v <= 0 or boot_now_ns is None:
    return True
  return -STALE_NS <= boot_now_ns - v <= VERDICT_MAX_NS


def pod_zone_blocks(msg, log_mono_time_ns, now_ns, boot_now_ns=None):
  """(left, right) from one podTracks reader; (False, False) when stale or malformed.  `now_ns` and `log_mono_time_ns` on the monotonic clock,
  `boot_now_ns` (optional) on the boot clock of `verdictTimeNs`."""
  try:
    if msg is None or log_mono_time_ns <= 0 or now_ns - log_mono_time_ns > STALE_NS or now_ns < log_mono_time_ns - STALE_NS:
      return (False, False)
    return tuple(str(z.state) == OCCUPIED and bool(z.calibrationMeasured) and verdict_fresh(z, boot_now_ns) for z in (msg.left, msg.right))
  except Exception:
    return (False, False)


def boot_ns():
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except Exception:
    return None


class PodBlindspot:
  def __init__(self, params, read=preferences.block_lane_change, boot_clock=boot_ns):
    self.params = params
    self.read = read
    self.boot_clock = boot_clock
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
      return pod_zone_blocks(sm['podTracks'], int(sm.logMonoTime['podTracks']), now_ns, self.boot_clock())
    except Exception:
      return (False, False)
