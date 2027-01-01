"""The timing constants the daemon (`podtrackd`) and its consumer (`blindspot`, imported by modeld) must share.  No numpy, no tracker import: the
consumer process stays light.  One definition: the consumer's freshness limit for a verdict is the daemon's own `VALID_AGE_MAX` (a verdict older than
the daemon itself tolerates is not used), so a change of the latency budget D (development override `PODTRACKD_LATENCY_BUDGET_MS`) moves both."""
import math

from openpilot.starpilot.sidepod.release import dev_environ

CYCLE_NS = 100_000_000
LATENCY_BUDGET_S = 0.100   # D: a window closes this long after its end (TIMING A.2: budget - p99 of the product-like link >= 30 ms)
LATENCY_BUDGET_ENV = "PODTRACKD_LATENCY_BUDGET_MS"     # development override (4K boards with video: 150), read once at start
LATENCY_BUDGET_MIN_MS, LATENCY_BUDGET_MAX_MS = 60.0, 250.0
PUBLISH_PERIOD_NS = 50_000_000
ZONE_MESSAGE_MAX_AGE_NS = 300_000_000   # a `podTracks` message older than this is believed by no one: lane-change hook and screen alike


def latency_budget_ns(env=None):
  """the latency budget D in ns: LATENCY_BUDGET_S, or the environment override in ms clamped to 60..250 (an unreadable value is
  ignored).  Read once when the daemon starts."""
  env = dev_environ() if env is None else env     # a release ignores the environment (release.py)
  raw = env.get(LATENCY_BUDGET_ENV)
  try:
    ms = float(raw) if raw not in (None, "") else None
  except ValueError:
    ms = None
  if ms is None or not math.isfinite(ms):
    return int(round(LATENCY_BUDGET_S * 1e9))
  return int(round(min(max(ms, LATENCY_BUDGET_MIN_MS), LATENCY_BUDGET_MAX_MS) * 1e6))


def valid_age_max_ns(budget_ns):
  """the daemon's liveness limit: its newest output may be this old (CYCLE + D + 2 x PUBLISH_PERIOD) before a side reads stale."""
  return CYCLE_NS + budget_ns + 2 * PUBLISH_PERIOD_NS


VERDICT_SLACK_NS = 100_000_000      # NOT APPROVED BY THE OWNER: transit and scheduling allowance of the consumer on top of the daemon's limit (it keeps the old 400 ms at the default budget)


def verdict_max_ns(budget_ns):
  """the consumer's freshness limit of a verdict: the daemon's own limit plus VERDICT_SLACK_NS, so a verdict the daemon still publishes is never ignored
  for its age alone (the consumer reads `occupied` only: ignoring one reads like free)."""
  return valid_age_max_ns(budget_ns) + VERDICT_SLACK_NS
