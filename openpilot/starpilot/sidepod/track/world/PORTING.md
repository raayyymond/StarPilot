# Porting the reference tracker (track/world) to C++

The Python here is the reference.  Port it rule for rule; do not re-tune.  Constants: `config.py` (every tuning number with its source; a test checks
that each has one), `measure.MeasureConfig`, the class sizes `shape.PRIOR`.  Numeric guards (floors against division by zero such as
`max(r, 0.3)`) and sample resolutions (`shape.GRID`) stay in the code.  The old tracker stays switchable until a new drive has passed.

## Modules
| file | holds | replaces in the native core |
|---|---|---|
| `../measure.py` | box -> direction, log range, sigmas, corner placement | `measure.cpp`, `geometry.cpp` |
| `../../ownmask.py` `OwnCarFilter` | own-car level of a box, line clipping | `ownmask` part of `measure.cpp` |
| `adapter.py` | one pod's front end: filter + measurement + view + rays | `pod_tracker.cpp` input side |
| `views.py` | "can this camera see a car there", line rays on the road | `views` in `pod_tracker.cpp` |
| `filters.py` | standing state (3), moving state (5), innovation, robust Joseph update, scalar update | `tracker.cpp`, `kalman` |
| `shape.py` | heading histogram (72), length / width, rectangle overlap, keep-off-ego | `rect_tracker.cpp`, `rect_fit.cpp` |
| `tracker.py` | time guard, the track list: association, re-attach, twins, exclusion, births, ends, publish, reconfiguration | `tracker.cpp`, `rect_tracker.cpp`, `pod_tracker.cpp` |
| `edge.py` | NearEdge (line-design's shape) and the adapter over today's edge slot | new |
| `zone.py` | decision table, latch, seen-empty cells | `zone.cpp` |
| `hook.py` | zone state -> lane-change rule | (blindspot.py, Python) |
| `wiring.py` | the old / shadow / new switch of podtrackd (Python only, not ported) | |

## State
Per track: id (u32), t0, t_seen, t_clear (last box not partly on our body), t_body (last box partly on our body that belongs to it), class votes (5),
standing flag, p_stand, xS (3) + PS (3x3), xM (5) + PM (5x5), az_last, last camera, last picture time per camera, log-odds l, hits, confirmed,
sighting rate, n_opp, mean score, overlap start per other track, twin counter per other track, "seen together" count per other track,
heading histogram (72), L, vL, W, vW, h, n_shape, in_view, occluded.
The three per-pair maps hold LIVE ids only (dead ids are removed at the end of every picture; an overlap timer is removed when the pair no longer
overlaps), so each is bounded by the number of tracks (max_tracks 64).
Per tracker: next id (never reused, also not by reset), time t, our pose and speed at t, "standing since", the external reasons of the newest picture,
the last state of every held id (published even when its track is gone), the line map's newest edge per side, the two time-guard marks.
Per side: latch (track id -> time last seen in the zone), body (latched id -> last partly-hidden box), release time, first step time,
window of (time, camera, 33-bit cell mask) for clear_window_s, edge filter (since, last), noLane condition (since, last).
Positions are in the road-fixed dead-reckoned frame: use double.

## Time
Refused: not finite; later than the arrival time + future_s (when the arrival time is given); more than jump_ahead_s ahead of t unless the previous
picture was too; older than t by more than late_s.  Restart (every track goes; holds stay, counted from the new time; evidence, edges and the
warm-up start again): the second of two pictures far ahead that agree, or older pictures only, nothing accepted, for jump_back_s.
`reset()` forgets everything.

## Order per picture (`WorldTracker.frame`)
Time guard, then the steps of the module text of `tracker.py`.  After the updates a box that lies partly on our body and was not paired is matched
(chi-square gate, smallest d2, then lower id) to a confirmed track without a box: it sets t_body and the picture does not count as a miss; the state
is not updated.  Ties: pairing sorts by (cost, track id, box index); boxes by (-score, index); exclusion by (confirmed, min(hits, 60), older, lower
id); twins keep (confirmed, hits, lower id); class vote ties: lowest class number; heading ties: the bin nearest the shown heading.
Left and right: the body mask is read at the nearest mask cell centre; the zone overlap of the right side is computed as the mirrored left side;
box rays are sampled with both ends included.  A mirrored recording must give the mirrored zone answers.
Late picture (older than t by <= late_s): the moving state is compared moved back by the lag (H for v = -lag * H for position); no prediction, no
misses, no zone answer.  An approximation, not an exact replay.
`publish(t_ref, pose)`: positions predicted with constant velocity to t_ref (at most lead_max_s); the zones are answered for those positions on a
COPY of their state (`published`); the tracker does not change.  Every id of those answers is in the returned list (held ones as `coasting`).

## Zone
Order of the answer: external reason, warm-up, vehicle, hold, noLane, free, unknown (`zone.py`).  A vehicle seen only by boxes partly on our body
renews its hold and cannot be released as seen empty until clear_window_s after the last one.  The release of a hold asks for ALL 33 cells;
only the answer `free` leaves out the cells behind a valid edge.
noLane is OFF (`no_lane`).  When on: today's edge slot only (NearEdge.source "slot"), never the line map; dist + edge_sigma_k * sigma <
edge_no_lane, steady for edge_no_lane_steady_s.

### Safety rules (`rules.py`, NOT in the C++ yet)
`ZoneRules()` = the agreed set = the default of the reference; `ZoneRules.as_ported()` = every rule off = what the C++ does today.  The C++ pipe takes no
rules, so mode `new` with the C++ core runs WITHOUT them: do not switch it on before they are ported.  Tests that compare the two give the reference
`ZoneRules.as_ported()`; `world_state.py` does not carry the state below, so it works with the rules off only.  They only turn `free` into `unknown` (`ZoneAnswer.block` names the rule) or keep a hold longer.  More state per side:
- `window` kept for the longest of the three windows; `against`: (time, camera, "weak" / "withheld", count) for 0.5 s, dropped with its camera;
- per held id its class (`kind`) and since when the release condition holds (`empty_since`); `expired`: last sighting of a hold ended by the cap;
- `ok_since` (rule `free_dwell_s`): since when every condition of `free` has held.
Per picture, before `step`: count the vehicle boxes (own-car level not OWN, score) whose road outline reaches into the zone (`quad_in_rect`), and take
the front end's count of withheld ones.  Order inside `step`: expired, tentative, maybe, weakBox, withheld, large, dwell.  `publish` works on the copy,
so it must copy all of the above; it also applies `free_max_age_s` against the unclipped reference time.

## Outputs not yet in the message (PROPOSAL only: custom.capnp is the other session's code; it has only the reason `noEvidence` added)
Per side: `cause @n :Text or enum` (vehicle / hold / noLane / noEvidence), `narrow @n :Bool`, and
`nearEdge @n :{valid, dist, sigma, xFrom, xTo, ageS, lineId}` (distances from our body side, m).
The podTracks `reason` carries `noEvidence` when the state is unknown because the zone was not seen empty; it must not be mapped to `warmup`.

## Wiring (podtrackd)
`PODTRACKD_TRACKER` = old (default) / shadow / new; development only (a release ignores it).  See `wiring.py`.  Cycle path only.  The new tracker
needs a body outline file (`body_outlines.json` in the calibration folder) for the side; without it that side is not run.  With `new` the lane
boundaries and edges still come from the old core; a side the new tracker gives no answer for, whatever the cause, is published as `unknown`
(`noEvidence`), never with the old tracker's zone.

## Cost
Python reference: median 2-7 ms, 99th percentile 20-50 ms per picture on a shared PC core (single worst pictures up to 1.6 s on a loaded PC); at
40 pictures a second too slow for the product.  The C++ cost on the comma is NOT measured; the review proposes a 99th percentile under 3 ms there as the
acceptance limit, inside the 100 ms photon-to-packet budget.
Accept the port on: zone answers exactly equal, positions within 5 cm, tracks matched by position (ties broken by the last digit renumber them).
