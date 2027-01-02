"""Safety rules of the side zone, one switch each.  `ZoneRules()` = the agreed set = the default of the Python reference and of the C++ core;
`ZoneRules.as_ported()` = every rule off, the zone as it was first ported.

`free` is the only dangerous answer, so every rule here can only turn `free` into `unknown` or keep a hold longer; none can produce `free`.
A shorter evidence window and a higher share are stricter; values looser than WorldConfig's are not meant to be used here."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ZoneRules:
  # ---- 1  "seen empty": the answer free, and separately the release of a held vehicle (None: WorldConfig.clear_share / clear_window_s)
  free_share: float | None = 1.0         # share of the sample points that must be seen empty ...
  free_window_s: float | None = 0.5      # ... within this long
  release_share: float | None = 1.0      # the same for the release of a hold
  release_window_s: float | None = 0.5
  release_dwell_s: float = 0.1           # the release condition must have held at every picture for this long (0.1 = two consecutive 10 Hz cycles)
  expired_unknown: bool = True           # a hold that ends by the time cap, without the release condition, leaves `unknown` until that condition holds
  # ---- 2  a road edge never removes sample points from the question
  free_all_cells: bool = True
  # ---- 3a a track that is not confirmed, or a confirmed one that perhaps touches the zone, blocks free
  tentative_p: float | None = 0.15       # overlap probability of an unconfirmed track from which it blocks
  tentative_seen_s: float = 0.3          # ... while it was seen this recently
  maybe_p: float | None = 0.15           # overlap probability (below p_on) from which a confirmed track blocks
  # ---- 3b raw boxes that reach into the zone, whatever the tracks say
  weak_n: int = 3                        # this many boxes (0: rule off) ...
  weak_score: float = 0.2                # ... of at least this score ...
  weak_window_s: float = 0.5             # ... within this long
  # ---- 3c boxes the own-car filter withheld that reach into the zone
  withheld_n: int = 3
  withheld_score: float = 0.3
  withheld_window_s: float = 0.5
  inside_margin: float | None = None     # own-car rule "a vehicle cannot stand in our car": margin beyond our side, m (None: ownmask.Footprint).
                                         # Not in the recommended set: 0.30 costs false `occupied` at night; the withheld rule covers the hole with `unknown`
  # ---- 4  large vehicles: the lens sees the road under a high body
  large_p: float | None = 0.3            # a large vehicle whose rectangle, made longer and wider by the margins, overlaps this much blocks free ...
  large_along: float = 3.0
  large_across: float = 0.5
  large_seen_s: float = 2.0              # ... while it was seen this recently
  large_no_release: bool = True          # a held large vehicle is never released by "seen empty", only by being tracked elsewhere or the cap
  # ---- 5  a box near the zone is no proof that something nearer is absent
  box_clear_margin: float | None = None  # a box whose road outline comes this close to the zone clears no point
  # ---- 6  free only after the conditions have held this long; no free from an old state
  free_dwell_s: float = 0.2              # 0.2 = three consecutive 10 Hz cycles (SR-01)
  free_max_age_s: float | None = 0.3     # publish(): newest picture older than this against the reference time: no free
  # ---- 7  a long vehicle that is held is not let go just because its track went elsewhere (off in both sets; vehicle class is not asked)
  long_hold: bool = False
  long_hold_length: float = 5.5          # long: a tracked rectangle of at least this length, m ...
  long_hold_both_s: float = 0.5          # ... or seen by both cameras of one pod within this long
  long_hold_share: float = 0.7           # it is let go once this share of the sample points (whatever an edge says) was seen empty ...
  long_hold_window_s: float = 1.0        # ... within this long, and after its last moment in the zone
  # ---- 8  a hold that only boxes partly on our own body carry is not `occupied` for ever (off in both sets)
  body_cap: bool = False
  body_cap_s: float = 30.0               # after this much body-only renewal time, counted only while we move, the hold answers `unknown` instead ...
  body_cap_speed: float = 1.0            # ... moving: faster than this, m/s.  Standing time is not counted and clears nothing
  # ---- 9  a confirmed track that disagrees with its own sightings: the zone its car may be in is not free
  mismatch_m: float | None = 2.0         # a sighting is off when its place is farther than this from the track's ... (None: rule off)
  mismatch_rel: float = 0.25             # ... and than this share of its range
  mismatch_s: float = 0.5                # it blocks once the sightings have been off for this long, without one that agrees
  mismatch_last_s: float = 0.3           # ... while the last of them is no older than this
  mismatch_gap_s: float = 0.5            # a longer pause between two sightings starts the count again
  mismatch_margin: float = 0.5           # either place (the sighting's, the track's) this close to the zone, m

  @staticmethod
  def as_ported():
    """every rule off: the zone as first ported to C++ (the native parity tests run this and the default)."""
    return ZoneRules(free_share=None, free_window_s=None, release_share=None, release_window_s=None, release_dwell_s=0.0, expired_unknown=False,
                     free_all_cells=False, tentative_p=None, maybe_p=None, weak_n=0, withheld_n=0, large_p=None, large_no_release=False,
                     free_dwell_s=0.0, free_max_age_s=None, mismatch_m=None)

  @staticmethod
  def recommended():
    """the default, by name."""
    return ZoneRules()
