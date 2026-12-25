"""Safety rules of the side zone that go beyond the frozen reference, one switch each.  `ZoneRules()` = every rule off = the frozen behaviour the
C++ port matches; `ZoneRules.recommended()` = the set proposed for the next C++ package.

`free` is the only dangerous answer, so every rule here can only turn `free` into `unknown` or keep a hold longer; none can produce `free`.
A shorter evidence window and a higher share are stricter; values looser than WorldConfig's are not meant to be used here."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ZoneRules:
  # ---- 1  "seen empty": the answer free, and separately the release of a held vehicle (None: WorldConfig.clear_share / clear_window_s)
  free_share: float | None = None        # share of the sample points that must be seen empty ...
  free_window_s: float | None = None     # ... within this long
  release_share: float | None = None     # the same for the release of a hold
  release_window_s: float | None = None
  release_dwell_s: float = 0.0           # the release condition must have held at every picture for this long (0.1 = two consecutive 10 Hz cycles)
  expired_unknown: bool = False          # a hold that ends by the time cap, without the release condition, leaves `unknown` until that condition holds
  # ---- 2  a road edge never removes sample points from the question
  free_all_cells: bool = False
  # ---- 3a a track that is not confirmed, or a confirmed one that perhaps touches the zone, blocks free
  tentative_p: float | None = None       # overlap probability of an unconfirmed track from which it blocks
  tentative_seen_s: float = 0.3          # ... while it was seen this recently
  maybe_p: float | None = None           # overlap probability (below p_on) from which a confirmed track blocks
  # ---- 3b raw boxes that reach into the zone, whatever the tracks say
  weak_n: int = 0                        # this many boxes (0: rule off) ...
  weak_score: float = 0.2                # ... of at least this score ...
  weak_window_s: float = 0.5             # ... within this long
  # ---- 3c boxes the own-car filter withheld that reach into the zone
  withheld_n: int = 0
  withheld_score: float = 0.3
  withheld_window_s: float = 0.5
  inside_margin: float | None = None     # own-car rule "a vehicle cannot stand in our car": margin beyond our side, m (None: ownmask.Footprint).
                                         # Not in the recommended set: 0.30 costs false `occupied` at night; the withheld rule covers the hole with `unknown`
  # ---- 4  large vehicles: the lens sees the road under a high body
  large_p: float | None = None           # a large vehicle whose rectangle, made longer and wider by the margins, overlaps this much blocks free ...
  large_along: float = 3.0
  large_across: float = 0.5
  large_seen_s: float = 2.0              # ... while it was seen this recently
  large_no_release: bool = False         # a held large vehicle is never released by "seen empty", only by being tracked elsewhere or the cap
  # ---- 5  a box near the zone is no proof that something nearer is absent
  box_clear_margin: float | None = None  # a box whose road outline comes this close to the zone clears no point
  # ---- 6  free only after the conditions have held this long; no free from an old state
  free_dwell_s: float = 0.0              # 0.2 = three consecutive 10 Hz cycles (SR-01)
  free_max_age_s: float | None = None    # publish(): newest picture older than this against the reference time: no free

  @staticmethod
  def recommended():
    return ZoneRules(free_share=1.0, free_window_s=0.5, release_share=1.0, release_window_s=0.5, release_dwell_s=0.1, expired_unknown=True,
                     free_all_cells=True, tentative_p=0.15, maybe_p=0.15, weak_n=3, weak_score=0.2, withheld_n=3, withheld_score=0.3,
                     large_p=0.3, large_no_release=True, free_dwell_s=0.2, free_max_age_s=0.3)
