"""May a side that the tracker calls `free` be believed: do its cameras see?  Plain logic, no messaging.

Statements about single cameras go in (from the pod's picture monitor, later also from a model); out comes the sight state of a side and whether
`free` has to be withheld.  It only ever turns `free` into unknown/noView: it never makes `free`, never touches `occupied` and resets nothing.

No pod sends statements yet.  STRICT (every release) then reads `none`: no side is `free`.  LENIENT (the default of a development tree,
`PODTRACKD_SIGHT`) reads `assumed`: `free` as before, marked, and the lane-change hook must not start an automatic change on it.  Lenient excuses
only the missing ability: a camera that has made a statement once is judged by its statements from then on.
"""
from dataclasses import dataclass

from openpilot.starpilot.sidepod import release

NONE, ALIVE, ASSUMED = "none", "alive", "assumed"
BASIC, ML = "basic", "ml"
SOURCES = (BASIC, ML)
REQUIRED = (BASIC,)                  # every required source must say `ok`; any source that says `blind` wins
OK, BLIND, UNJUDGED = "ok", "blind", "unjudged"
PARTS = 3                            # ahead of, beside and behind the pod
LIFE_NS = 2_000_000_000              # a statement lives this long, in picture time
FUTURE_NS = 100_000_000              # a picture time further ahead than this is not believed
VANISH_SEEN_NS = 3_000_000_000       # after a road user vanished in the zone: `free` needs this much good view after its last sighting
# The hold after a vanished road user without statements (lenient), from its last sighting.  THE one place: both tracker cores only report the
# sighting (`vanished_t`), this module applies the length.  4 s: ruling of 2026-12-31; a release is strict and never reads `free` without `alive`.
VANISH_UNSEEN_NS = 4_000_000_000


@dataclass(frozen=True)
class Statement:
  side: str                          # "left" | "right"
  cam: int
  picture_ns: int                    # boot clock
  source: str = BASIC
  parts: tuple = (OK, OK, OK)
  cause: str = ""                    # covered, frozen, dark, ...: for the record and the debug line
  suspect: bool = False              # one odd picture: blinds nothing, but the good view starts again


def strict_mode(root=None, env=None) -> bool:
  """a release is always strict (its switches are ignored); a development tree is lenient unless told otherwise."""
  return release.release_file_present(root) or release.dev_env("PODTRACKD_SIGHT", "lenient", root, env) != "lenient"


class Sight:
  def __init__(self, strict: bool):
    self.strict = bool(strict)
    self.able = set()                # (side, cam) that can make statements
    self.latest = {}                 # (side, cam, source) -> Statement
    self.good_since = {}             # (side, cam) -> picture time from which the required statements have been `ok` without a break

  def declare(self, side, cam) -> None:
    """the pod of this camera can make statements: from now on silence is not excused."""
    self.able.add((side, cam))

  def add(self, st) -> bool:
    """-> taken.  Anything that is not a well-formed statement counts as none."""
    try:
      if not (st.side in ("left", "right") and isinstance(st.cam, int) and isinstance(st.picture_ns, int) and st.picture_ns > 0
              and st.source in SOURCES and len(st.parts) == PARTS and all(p in (OK, BLIND, UNJUDGED) for p in st.parts)):
        return False
      camera, key = (st.side, st.cam), (st.side, st.cam, st.source)
      old = self.latest.get(key)
      if old is not None and st.picture_ns <= old.picture_ns:
        return False
      self.declare(*camera)
      self.latest[key] = st
      if BLIND in st.parts or (st.source in REQUIRED and st.parts != (OK,) * PARTS):
        self.good_since.pop(camera, None)
      elif st.suspect:
        self.good_since[camera] = st.picture_ns
      elif st.source in REQUIRED:
        if camera not in self.good_since or old is None or st.picture_ns - old.picture_ns > LIFE_NS:
          self.good_since[camera] = st.picture_ns
      return True
    except (AttributeError, TypeError):
      return False

  def _camera(self, side, cam, now_ns) -> str:
    if (side, cam) not in self.able:
      return NONE if self.strict else ASSUMED
    for source in SOURCES:
      st = self.latest.get((side, cam, source))
      if st is None or not -FUTURE_NS <= now_ns - st.picture_ns <= LIFE_NS:
        if source in REQUIRED:
          return NONE
        continue
      if BLIND in st.parts or (source in REQUIRED and st.parts != (OK,) * PARTS):
        return NONE
    return ALIVE

  def side(self, side, cams, now_ns) -> str:
    """the sight of a side with the cameras `cams`: one blind camera makes the whole side blind."""
    states = [self._camera(side, c, now_ns) for c in cams]
    if not states or NONE in states:
      return NONE
    return ASSUMED if ASSUMED in states else ALIVE

  def withholds_free(self, side, cams, now_ns, ref_ns, vanished_ns, outside_range=False) -> tuple[str, bool]:
    """-> (sight state, `free` must read unknown/noView).  ref_ns: the time the verdict refers to; vanished_ns: the last sighting of a road user
    that vanished in the zone, or None.  outside_range: the side's pod is mounted outside its lane model's proven range (`laneMount`).  It is not
    believed to be more than `assumed`, so no automatic lane change starts on it (blindspot.side_block); a strict tree has no `assumed`, there
    it reads `none` (no `free`).  `occupied` is not affected.

    After a vanished road user: a camera that makes statements owes VANISH_SEEN_NS of good view since; a side that is only `assumed` also owes
    VANISH_UNSEEN_NS from the sighting."""
    seen = self.side(side, cams, now_ns)
    state = seen
    if outside_range and seen == ALIVE:
      state = NONE if self.strict else ASSUMED
    if state == NONE:
      return state, True
    if vanished_ns is None:
      return state, False
    waits = state == ASSUMED and ref_ns - vanished_ns < VANISH_UNSEEN_NS
    able = [c for c in cams if (side, c) in self.able]
    if able:
      since = max([vanished_ns] + [self.good_since.get((side, c), ref_ns) for c in able])
      waits = waits or ref_ns - since < VANISH_SEEN_NS
    return state, waits
