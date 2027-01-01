"""The lane-change hook of the side pods (design 7.4, revised): modeld reads `podTracks`, this module turns it into the
`(left, right)` booleans that `DesireHelper.update(..., pod_blindspot=...)` ORs into its own blind-spot test.

Rules: the pod can only ADD a block.  `None` (preference off) means "no input" and leaves `DesireHelper` bit-identical to the
unmodified function.  Each side is False (no block), True (`occupied`, or `unknown` for the reason `hidden`: a car is there, no lane change starts) or NO_VIEW (the side
cannot be checked: no AUTOMATIC change; one the driver starts by steering goes ahead as without pods).  A measured side is NO_VIEW
unless a fresh message says `free` with a current verdict AND `sight` is `alive` (the side's cameras are shown to see, sight.py), so
lost frames, a silent or dead daemon, `unknown` and a `free` that is only `assumed` never release the automatic change
(track-hold/REPORT.md, TH-5).  `occupied` does not ask for `sight`.  Until the pods send view statements no `free` is `alive`, so no
automatic change starts on a side with a pod.  A side whose pod is there but whose calibration is not flagged `calibrationMeasured`
(not calibrated yet, nominal / example) is NO_VIEW whatever its zone says; a side without a pod never blocks (`pod_present`).  A side that
has had a pod since the hook started stays watched, also when an uncalibrated pod is unplugged.  When the message itself is stale, missing or
malformed, the watched sides read NO_VIEW; before any usable message (also after a modeld restart with the pod daemon dead) both sides are
watched: nothing is known to be free.  The preference is `blockLaneChange`
of the side-pod preferences (default false) and is re-read at most once per PREFERENCE_PERIOD_NS.  A preference that cannot be read holds
(one log line) and never reads as "off" while the stored one says on.

Clock: `podTracks` is published by a Python process through `messaging.new_message`, which stamps `logMonoTime` with
time.monotonic() (CLOCK_MONOTONIC), not the boot clock that C++ publishers use.  `now_ns` must be the same clock (modeld's
`mono_now_ns`); with the boot clock the age would be wrong by (boot - monotonic) and above 300 ms the pod would never block.

Verdict time (delay compensation): a zone carries `verdictTimeNs`, the boot-clock time its verdict refers to.  When it is stated (non-zero) and the
boot clock is known, a verdict older than VERDICT_MAX_NS (or further ahead than STALE_NS) is not used: a measured side then reads NO_VIEW.
A `free` whose age cannot be judged (no time, 0, not a finite number, no boot clock) is stale: NO_VIEW.  An `occupied` without a judgeable time
still blocks (judged by the message age alone).  Ignoring a verdict never reads as `free`.
"""
from dataclasses import dataclass
import time

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import preferences
from openpilot.starpilot.sidepod.limits import ZONE_MESSAGE_MAX_AGE_NS, latency_budget_ns, verdict_max_ns

STALE_NS = ZONE_MESSAGE_MAX_AGE_NS
VERDICT_MAX_NS = verdict_max_ns(latency_budget_ns())     # the daemon's own limit (CYCLE + D + 2 x PUBLISH_PERIOD, same constants and the same
# PODTRACKD_LATENCY_BUDGET_MS setting: limits.py) plus a 100 ms allowance: 400 ms at the default budget, 550 ms at D = 250 ms
PREFERENCE_PERIOD_NS = 1_000_000_000
OCCUPIED = "occupied"
HIDDEN = "hidden"        # podTracks reason (track/zone.py); not imported: this module runs in modeld
FREE = "free"
ALIVE = "alive"          # podTracks sight (sight.py); not imported, for the same reason
NO_VIEW = "unknown"      # DesireHelper holds back the AUTOMATIC change on it (worded "unavailable"); a change the driver steers goes ahead


@dataclass(frozen=True)
class HookRules:
  uncalibrated_no_view: bool = True       # a pod that is there but has no measured calibration: NO_VIEW (no automatic change); no pod on the side: no block
  unknown_blocks_steered: bool = False    # NO_VIEW also stops the change the driver steers, exactly like `occupied` (HR-02 to the letter; not used)


def pod_present(zone, before=False):
  """is there a pod on this side?  podtrackd says `disconnected` when none is set up (or a never calibrated one is unplugged).  `fault` can be the whole
  daemon and says nothing about the side: what was known `before` stays.  A zone whose reason was never set reads `none` (the schema's first value): a pod."""
  if bool(zone.calibrationMeasured):
    return True
  reason = str(getattr(zone, "reason", ""))
  return before if reason == "fault" else reason not in ("", "disconnected")


def verdict_fresh(zone, boot_now_ns):
  """False for a zone whose stated verdict time is too old (or too far ahead) against the boot clock; True when not stated or no clock."""
  try:
    v = int(zone.verdictTimeNs)
  except Exception:
    return True
  if v <= 0 or boot_now_ns is None:
    return True
  return -STALE_NS <= boot_now_ns - v <= VERDICT_MAX_NS


def verdict_proven_fresh(zone, boot_now_ns):
  """True only for a stated verdict time that is current: what a `free` needs (`verdict_fresh` also passes a time it cannot judge)."""
  try:
    v = int(zone.verdictTimeNs)        # NaN, infinity, absent: raises
  except Exception:
    return False
  return v > 0 and boot_now_ns is not None and verdict_fresh(zone, boot_now_ns)


def sees(zone):
  """True only when the zone states `sight` alive: absent (an old message reads `none`), `assumed`, `none` or unreadable does not."""
  try:
    return str(zone.sight) == ALIVE
  except Exception:
    return False


def side_block(zone, boot_now_ns, rules=HookRules(), before=False):
  """False / True (`occupied`) / NO_VIEW for one zone of a fresh message.  before: a pod was known on this side (see pod_present)."""
  no_view = True if rules.unknown_blocks_steered else NO_VIEW
  if not bool(zone.calibrationMeasured):
    return no_view if rules.uncalibrated_no_view and (before or pod_present(zone)) else False
  state = str(zone.state)
  if state == "unknown" and str(getattr(zone, "reason", "")) == HIDDEN:
    return True        # a car is predicted in the zone, not detected for at most UNSEEN_IN_S: stops a steered change too, like `occupied`
  if state == OCCUPIED and verdict_fresh(zone, boot_now_ns):
    return True
  if state == FREE and verdict_proven_fresh(zone, boot_now_ns) and sees(zone):
    return False
  return no_view


def usable(msg, log_mono_time_ns, now_ns):
  return msg is not None and log_mono_time_ns > 0 and -STALE_NS <= now_ns - log_mono_time_ns <= STALE_NS


def pod_zone_blocks(msg, log_mono_time_ns, now_ns, boot_now_ns=None):
  """(left, right) from one podTracks reader; (False, False) when stale or malformed (`PodBlindspot` keeps the block of a measured side then).
  `now_ns` and `log_mono_time_ns` on the monotonic clock, `boot_now_ns` (optional) on the boot clock of `verdictTimeNs`."""
  try:
    if not usable(msg, log_mono_time_ns, now_ns):
      return (False, False)
    return tuple(side_block(z, boot_now_ns) for z in (msg.left, msg.right))
  except Exception:
    return (False, False)


def boot_ns():
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except Exception:
    return None


_unreadable = pod_isolation.Throttle(1e12)      # "once"


def stored_block(params):
  """blockLaneChange in force as the stock side reads the stored document: True / False / None (cannot be read)."""
  try:
    got = pod_isolation.stored_switches(params.get_param_path(preferences.KEY))
  except Exception:
    got = None
  if got is None:
    _unreadable.report("side-pod preference unreadable: automatic lane changes are held")
    return None
  return got[0] and got[1]


def read_block_preference(params):
  """`preferences.block_lane_change`, except that "off" is only taken from a preference that can be read and says so."""
  return preferences.block_lane_change(params) or stored_block(params) is not False


class PodBlindspot:
  def __init__(self, params, read=read_block_preference, boot_clock=boot_ns, rules=HookRules()):
    self.params = params
    self.rules = rules
    self.read = read
    self.boot_clock = boot_clock
    self.enabled = False
    self.checked_ns = None
    self.known = [None, None]           # per side: True a pod has been seen, False a usable message said none, None nothing known yet

  @property
  def watched(self):
    """per side: its silence must not release the automatic change"""
    return tuple(k is not False for k in self.known)

  def sample(self, sm, now_ns):
    """-> (left, right) or None; `now_ns` and `sm.logMonoTime` are on the same clock: CLOCK_MONOTONIC (see the module docstring)."""
    if self.checked_ns is None or now_ns - self.checked_ns >= PREFERENCE_PERIOD_NS or now_ns < self.checked_ns:
      self.checked_ns = now_ns
      try:
        self.enabled = bool(self.read(self.params))
      except Exception:
        self.enabled = stored_block(self.params) is not False
      if not self.enabled:
        self.known = [None, None]
    if not self.enabled:
      return None
    try:
      msg = sm['podTracks']
      if usable(msg, int(sm.logMonoTime['podTracks']), now_ns):
        boot_now = self.boot_clock()
        known, blocks = list(self.known), []
        for i, zone in enumerate((msg.left, msg.right)):
          if not self.rules.uncalibrated_no_view:
            known[i] = bool(zone.calibrationMeasured)
          elif pod_present(zone):
            known[i] = True
          elif known[i] is None and str(getattr(zone, "reason", "")) != "fault":      # `fault` can be the whole daemon: says nothing
            known[i] = False
          blocks.append(side_block(zone, boot_now, self.rules, known[i] is not False and self.rules.uncalibrated_no_view))
        self.known = known
        return tuple(blocks)
    except Exception:
      pass
    no_view = True if self.rules.unknown_blocks_steered else NO_VIEW
    return tuple(no_view if w else False for w in self.watched)
