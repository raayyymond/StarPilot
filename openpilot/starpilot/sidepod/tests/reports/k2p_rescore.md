# K2 + P re-score of the side-pod tracker (S4)

Spec: `ppusb/docs/POD_TRACKER_LATENCY_ONE_STATE.md` rev 2 (3caf29c), Part 2. Packages: S2 6b8c79f219 (K2 tie), S1' a43ad1d2b7 (publish gate P), S3 942e063cb8 (either-state path removed, ABI 4), S4 fixtures.
Scored on the research twin mirror (mode r5 = r3 + K2 + P; `bevtrack_noise` copy in `rv_review_experiments/tke/twin`), NOT on the product cores: the scoring harness uses the research tracker. The product cores are tied to the same twin by the S4 fixture (`track_parity_t.npz` = r5 dump, 3 sequences, 240 cycles; Python 1e-6, native 0 discrete differences).
Columns: R0 = record, r3 = standing reference before K2/P, r5 = final. Verdict columns carry the orchestrator's thresholds of POD_TRACKER_NOISE 6 (c), not approved by the owner.

## Headline (scored condition = ego straight, no intersection; train93 is optimistic, the detector trained on it)

| | R0 record | r3 | r5 final | designer K2+P |
|---|---|---|---|---|
| train93, P >= 0.3: wrong-free / false-occupied frames | 160 / 208 | 159 / 204 | **158 / 206** | 158 / 206 (r3 159 / 204) |
| train93, held 0.3 s rule: wrong-free / false-occupied frames | 135 / 448 | 134 / 446 | 132 / 439 | - |
| train93, held rule: recall all frames / false occupied | 95.59 % / 6.83 % | 95.63 % / 6.80 % | 95.69 % / 6.69 % | - |
| train93, held rule: drop-outs inside episodes (>= 3 frames) | 2 (0) | 2 (0) | 2 (1) | - |
| train93 IDF1 within 15 m (rect) | 0.8323 | 0.8315 | 0.8338 | 0.8343 |
| train93 track breaks within 15 m | 110 | 109 | 108 | 107 |
| val (10 seq), P >= 0.3: wrong-free / false-occupied frames | 2 / 17 | 2 / 17 | 2 / 13 | 2 / 13 |
| val IDF1 within 15 m (rect) | 0.8684 | 0.8705 | 0.8632 | - |
| rectangles withheld (track-frames) train93 / val | - | - | 1392 / 77 (of 237095 / 18861) | 1392 |
| runaway rectangles published (> 20 m from own point, point within 15 m), train93 / val | 406 / 29 | 421 / 29 | **0 / 0** | 0 |
| published rectangle beyond the gate (max distance from own point 24.8 m, far tracks) | - | - | 0 | - |
| small classes, val: two-wheeler tracked frames / sequence 008 | 23 | 23 | 15 (11 -> 3 on 008) | 23 -> 15, 11 -> 3 |
| small classes, train93: two-wheeler frames / riders | 916 / 353 | - | 931 / 361 | 918 -> 931, 353 -> 361 |
| train93 sequence 011 right 72-74 (held rule wrong-free run) | kept | kept | lost (comes with K2) | lost |
| lane run (8 val clips), lane-shaped zone, filtered: false occupied of 521 | 22 | 22 | **27** | 22 -> 27 |
| lane run: rectangle hard rule, filtered, rect_occupied (of 48 GT frames) | 41 | 41 | 40 | - |

Differences to the designer's numbers: IDF1 0.8338 vs 0.8343 and 108 vs 107 track breaks (within 15 m). The designer's prototype is the `c5` COUPLE_REFIT path of the twin (the tie inside `rtracker2.c1_tie` with the refit after the tie); here the tie is the product-core algorithm mirrored in `RTracker2.end_frame` (once per coast via the `tied` bit, which this implementation clears whenever a track is not coasting, even without a rectangle) and gate P is applied where the published record is built, not inside `ev.py`. The headline zone counts agree exactly; the two identity numbers differ in the 4th decimal and by one break, consistent with that bookkeeping difference. No other difference was found.
Pedestrians (no rectangle; separate): train93 unfiltered, point recall 85.71 % (R0) / 84.13 % (r3) / 80.95 % (r5), distinct objects seen 8 / 8 / 7: one pedestrian object less in r5 (8 objects, 63 side-frames); the filtered scored condition (2 objects) is unchanged at 100 %. Cause not traced (open item); reported, not weighted.
Riders and two-wheelers per distinct object (GT uuid, `tw.py`): train93 31 rider objects (353 -> 361 tracked frames, 19 -> 20 objects tracked), 103 two-wheeler objects (916 -> 931 frames, 63 -> 61 objects; 9 objects lose frames, 12 gain). Val: 5 riders (1 tracked, 32 frames, identical), 7 two-wheelers (2 tracked; 23 -> 15 frames, exactly one object loses: the parked two-wheeler of sequence 008).

Paired bootstrap (train93, P >= 0.3, scored): r5 - R0 wrong-free -2 [-11, +4], false occupied -2 [-32, +31], events -2 [-10, +6]; none beyond noise (as the design says: no zone count improves beyond noise).

---

## Event counts and bootstrap (evana.py), train93
```
== train93, scored condition, P >= 0.3: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 160 | 208 | 71 | 64
   lv_r3 | 159 | 204 | 69 | 64
   lv_r5 | 158 | 206 | 69 | 65
      lv_r3 - lv_r0, wrong-free frames: -1, 95 % interval of the paired bootstrap over sequences [-3, +0]; sequences better / worse: 1 / 0
      lv_r3 - lv_r0, false-occupied frames: -4, 95 % interval of the paired bootstrap over sequences [-10, +0]; sequences better / worse: 2 / 0
      lv_r3 - lv_r0, false-occupied events: -2, 95 % interval of the paired bootstrap over sequences [-6, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, wrong-free frames: -2, 95 % interval of the paired bootstrap over sequences [-11, +4]; sequences better / worse: 1 / 2
      lv_r5 - lv_r0, false-occupied frames: -2, 95 % interval of the paired bootstrap over sequences [-32, +31]; sequences better / worse: 10 / 8
      lv_r5 - lv_r0, false-occupied events: -2, 95 % interval of the paired bootstrap over sequences [-10, +6]; sequences better / worse: 6 / 4
== train93, scored condition, P >= 0.3 held 0.3 s: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 135 | 448 | 121 | 49
   lv_r3 | 134 | 446 | 119 | 49
   lv_r5 | 132 | 439 | 116 | 49
      lv_r3 - lv_r0, wrong-free frames: -1, 95 % interval of the paired bootstrap over sequences [-3, +0]; sequences better / worse: 1 / 0
      lv_r3 - lv_r0, false-occupied frames: -2, 95 % interval of the paired bootstrap over sequences [-6, +0]; sequences better / worse: 1 / 0
      lv_r3 - lv_r0, false-occupied events: -2, 95 % interval of the paired bootstrap over sequences [-6, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, wrong-free frames: -3, 95 % interval of the paired bootstrap over sequences [-12, +3]; sequences better / worse: 1 / 1
      lv_r5 - lv_r0, false-occupied frames: -9, 95 % interval of the paired bootstrap over sequences [-53, +40]; sequences better / worse: 10 / 7
      lv_r5 - lv_r0, false-occupied events: -5, 95 % interval of the paired bootstrap over sequences [-12, +2]; sequences better / worse: 6 / 1
== train93, scored condition, hard rectangle rule: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 203 | 169 | 54 | 79
   lv_r3 | 202 | 171 | 55 | 80
   lv_r5 | 198 | 169 | 53 | 80
      lv_r3 - lv_r0, wrong-free frames: -1, 95 % interval of the paired bootstrap over sequences [-8, +4]; sequences better / worse: 1 / 2
      lv_r3 - lv_r0, false-occupied frames: +2, 95 % interval of the paired bootstrap over sequences [-7, +11]; sequences better / worse: 1 / 3
      lv_r3 - lv_r0, false-occupied events: +1, 95 % interval of the paired bootstrap over sequences [-2, +5]; sequences better / worse: 1 / 2
      lv_r5 - lv_r0, wrong-free frames: -5, 95 % interval of the paired bootstrap over sequences [-16, +3]; sequences better / worse: 2 / 2
      lv_r5 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [-34, +37]; sequences better / worse: 8 / 8
      lv_r5 - lv_r0, false-occupied events: -1, 95 % interval of the paired bootstrap over sequences [-8, +6]; sequences better / worse: 7 / 6
== train93, all frames, P >= 0.3: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 327 | 354 | 102 | 135
   lv_r3 | 331 | 353 | 101 | 137
   lv_r5 | 314 | 343 | 92 | 135
      lv_r3 - lv_r0, wrong-free frames: +4, 95 % interval of the paired bootstrap over sequences [-4, +18]; sequences better / worse: 2 / 1
      lv_r3 - lv_r0, false-occupied frames: -1, 95 % interval of the paired bootstrap over sequences [-8, +6]; sequences better / worse: 2 / 2
      lv_r3 - lv_r0, false-occupied events: -1, 95 % interval of the paired bootstrap over sequences [-6, +3]; sequences better / worse: 1 / 1
      lv_r5 - lv_r0, wrong-free frames: -13, 95 % interval of the paired bootstrap over sequences [-42, +13]; sequences better / worse: 5 / 4
      lv_r5 - lv_r0, false-occupied frames: -11, 95 % interval of the paired bootstrap over sequences [-50, +30]; sequences better / worse: 15 / 10
      lv_r5 - lv_r0, false-occupied events: -10, 95 % interval of the paired bootstrap over sequences [-21, +1]; sequences better / worse: 12 / 5
== train93, all frames, P >= 0.3 held 0.3 s: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 270 | 713 | 169 | 98
   lv_r3 | 270 | 716 | 167 | 100
   lv_r5 | 256 | 687 | 157 | 99
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [-10, +11]; sequences better / worse: 2 / 1
      lv_r3 - lv_r0, false-occupied frames: +3, 95 % interval of the paired bootstrap over sequences [-4, +12]; sequences better / worse: 1 / 2
      lv_r3 - lv_r0, false-occupied events: -2, 95 % interval of the paired bootstrap over sequences [-6, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, wrong-free frames: -14, 95 % interval of the paired bootstrap over sequences [-41, +8]; sequences better / worse: 3 / 2
      lv_r5 - lv_r0, false-occupied frames: -26, 95 % interval of the paired bootstrap over sequences [-83, +33]; sequences better / worse: 16 / 9
      lv_r5 - lv_r0, false-occupied events: -12, 95 % interval of the paired bootstrap over sequences [-23, -2]; sequences better / worse: 12 / 2
== train93, all frames, hard rectangle rule: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 426 | 292 | 74 | 165
   lv_r3 | 427 | 285 | 74 | 167
   lv_r5 | 409 | 278 | 72 | 166
      lv_r3 - lv_r0, wrong-free frames: +1, 95 % interval of the paired bootstrap over sequences [-8, +10]; sequences better / worse: 2 / 3
      lv_r3 - lv_r0, false-occupied frames: -7, 95 % interval of the paired bootstrap over sequences [-35, +11]; sequences better / worse: 2 / 4
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [-4, +4]; sequences better / worse: 2 / 2
      lv_r5 - lv_r0, wrong-free frames: -17, 95 % interval of the paired bootstrap over sequences [-45, +7]; sequences better / worse: 7 / 5
      lv_r5 - lv_r0, false-occupied frames: -14, 95 % interval of the paired bootstrap over sequences [-68, +34]; sequences better / worse: 11 / 14
      lv_r5 - lv_r0, false-occupied events: -2, 95 % interval of the paired bootstrap over sequences [-12, +7]; sequences better / worse: 9 / 9
== runs of wrong-free side-frames (held rule, scored condition) of 3 frames or more: tag: sequence side first-last
   lv_r0 7 005 right 0-2; 021 right 0-28; 044 right 37-41; 063 right 9-13; 074 left 0-4; 095 right 9-11; 116 left 56-59
   lv_r3 7 005 right 0-2; 021 right 0-28; 044 right 37-41; 063 right 9-13; 074 left 0-4; 095 right 9-11; 116 left 56-59
   lv_r5 7 005 right 0-2; 011 right 72-74; 021 right 0-28; 063 right 9-13; 074 left 0-4; 095 right 9-11; 116 left 56-59
```
## Event counts and bootstrap (evana.py), validation
```
== val, scored condition, P >= 0.3: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 2 | 17 | 5 | 1
   lv_r3 | 2 | 17 | 5 | 1
   lv_r5 | 2 | 13 | 5 | 1
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, false-occupied frames: -4, 95 % interval of the paired bootstrap over sequences [-12, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
== val, scored condition, P >= 0.3 held 0.3 s: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 2 | 32 | 6 | 1
   lv_r3 | 2 | 32 | 6 | 1
   lv_r5 | 2 | 30 | 6 | 1
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, false-occupied frames: -2, 95 % interval of the paired bootstrap over sequences [-6, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
== val, scored condition, hard rectangle rule: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 2 | 12 | 2 | 1
   lv_r3 | 2 | 12 | 2 | 1
   lv_r5 | 2 | 6 | 2 | 1
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, false-occupied frames: -6, 95 % interval of the paired bootstrap over sequences [-16, +0]; sequences better / worse: 2 / 0
      lv_r5 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
== val, all frames, P >= 0.3: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 14 | 31 | 11 | 8
   lv_r3 | 14 | 31 | 11 | 8
   lv_r5 | 14 | 31 | 10 | 8
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [-9, +9]; sequences better / worse: 1 / 1
      lv_r5 - lv_r0, false-occupied events: -1, 95 % interval of the paired bootstrap over sequences [-6, +3]; sequences better / worse: 1 / 1
== val, all frames, P >= 0.3 held 0.3 s: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 10 | 69 | 15 | 5
   lv_r3 | 10 | 69 | 15 | 5
   lv_r5 | 10 | 65 | 14 | 5
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, false-occupied frames: -4, 95 % interval of the paired bootstrap over sequences [-27, +15]; sequences better / worse: 1 / 1
      lv_r5 - lv_r0, false-occupied events: -1, 95 % interval of the paired bootstrap over sequences [-6, +3]; sequences better / worse: 1 / 1
== val, all frames, hard rectangle rule: tag | wrong-free frames | false-occupied frames | false-occupied EVENTS | wrong-free EVENTS
   lv_r0 | 16 | 22 | 4 | 9
   lv_r3 | 16 | 22 | 4 | 9
   lv_r5 | 15 | 23 | 5 | 9
      lv_r3 - lv_r0, wrong-free frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied frames: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r3 - lv_r0, false-occupied events: +0, 95 % interval of the paired bootstrap over sequences [+0, +0]; sequences better / worse: 0 / 0
      lv_r5 - lv_r0, wrong-free frames: -1, 95 % interval of the paired bootstrap over sequences [-3, +0]; sequences better / worse: 1 / 0
      lv_r5 - lv_r0, false-occupied frames: +1, 95 % interval of the paired bootstrap over sequences [-3, +6]; sequences better / worse: 1 / 1
      lv_r5 - lv_r0, false-occupied events: +1, 95 % interval of the paired bootstrap over sequences [+0, +3]; sequences better / worse: 0 / 1
== runs of wrong-free side-frames (held rule, scored condition) of 3 frames or more: tag: sequence side first-last
   lv_r0 0 
   lv_r3 0 
   lv_r5 0 
```
## Runaway rectangles (runaway.py) and published-rectangle distance
```
val lv_r0: rectangle > 20 m from its own point state: 29 track-frames with the point within 15 m (2 tracks in 2 sequences; 22 with a true road user within 3 m of the point), 34 within 30 m
val lv_r3: rectangle > 20 m from its own point state: 29 track-frames with the point within 15 m (2 tracks in 2 sequences; 22 with a true road user within 3 m of the point), 34 within 30 m
val lv_r5: rectangle > 20 m from its own point state: 0 track-frames with the point within 15 m (0 tracks in 0 sequences; 0 with a true road user within 3 m of the point), 0 within 30 m
train93 lv_r0: rectangle > 20 m from its own point state: 406 track-frames with the point within 15 m (40 tracks in 28 sequences; 205 with a true road user within 3 m of the point), 1095 within 30 m
train93 lv_r3: rectangle > 20 m from its own point state: 421 track-frames with the point within 15 m (43 tracks in 30 sequences; 216 with a true road user within 3 m of the point), 1044 within 30 m
train93 lv_r5: rectangle > 20 m from its own point state: 0 track-frames with the point within 15 m (0 tracks in 0 sequences; 0 with a true road user within 3 m of the point), 0 within 30 m
val published rectangles 18784 max distance from own point state m 24.044 beyond the gate 0
train93 published rectangles 235703 max distance from own point state m 24.794 beyond the gate 0
val r0 {}
val r3 {}
val r5 {}
train93 r0 {}
train93 r3 {}
train93 r5 {}
```
## Riders / two-wheelers per distinct object (tw.py), R0 vs r5
```
val riders: 5 distinct objects, 105 object-frames | tracked frames lv_r0 32, lv_r5 32 | objects tracked at least once lv_r0 1, lv_r5 1 | objects with fewer tracked frames in lv_r5: 0, with more: 0
val two-wheelers: 7 distinct objects, 123 object-frames | tracked frames lv_r0 23, lv_r5 15 | objects tracked at least once lv_r0 2, lv_r5 2 | objects with fewer tracked frames in lv_r5: 1, with more: 0
train93 riders: 31 distinct objects, 626 object-frames | tracked frames lv_r0 353, lv_r5 361 | objects tracked at least once lv_r0 19, lv_r5 20 | objects with fewer tracked frames in lv_r5: 4, with more: 2
train93 two-wheelers: 103 distinct objects, 1715 object-frames | tracked frames lv_r0 916, lv_r5 931 | objects tracked at least once lv_r0 63, lv_r5 61 | objects with fewer tracked frames in lv_r5: 9, with more: 12
```

---

# K2 + P re-score (POD_TRACKER_LATENCY_ONE_STATE.md part 2, mirrored by the product cores): R0 record | r3 | r5

Twin: `/home/dudei/projects/pppilot/npu/results/bevtrack_noise` (README.md for the modes). Harness: `bevtrack/sys_test2.py --v0 abs --assoc rect --no_slave --no_fallback --line2 --longveh` (10 validation sequences = `val`; 93 training sequences = `train93`, OPTIMISTIC: the detector trained on them) and `bevtrack/lane_sys_run.py --pod real --pred pod_v6_base_640_int8 --comma --c1` (8 val clips).

Columns: **R0 record** = the stored run of record; **R0 re-run** = the scratch twin in mode r0 (must equal the record); **r3** = r2 with the constant box weight (the standing reference of the product cores before K2 / P); **r5** = r3 + K2 + P (the tie of a coasting track and the publish-time gate, as the product cores do it). Verdict column = r5 against the R0 re-run with the thresholds of POD_TRACKER_NOISE 6 (c) (the orchestrator's, NOT approved by the owner).

## VALIDATION, 10 sequences

### Tracker state and identity

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| centre error median, rect state, 0-5m (m) | 0.306 | 0.306 | 0.307 | 0.307 | pass (limit +0.01) | +0 |
| centre error median, rect state, 5-10m (m) | 0.221 | 0.221 | 0.221 | 0.226 | pass (limit +0.01) | +0.005 |
| centre error median, rect state, 10-15m (m) | 0.394 | 0.394 | 0.396 | 0.399 | pass (limit +0.01) | +0.003 |
| centre error median, rect state, 15-30m (m) | 0.721 | 0.721 | 0.722 | 0.761 | FAIL (limit +0.01) | +0.039 |
| centre error median, point state, 0-5m (m) | 0.464 | 0.464 | 0.464 | 0.46 | pass (limit +0.01) | -0.004 |
| centre error median, point state, 5-10m (m) | 0.298 | 0.298 | 0.298 | 0.298 | pass (limit +0.01) | +0 |
| centre error median, point state, 10-15m (m) | 0.515 | 0.515 | 0.515 | 0.485 | pass (limit +0.01) | -0.03 |
| centre error median, point state, 15-30m (m) | 0.906 | 0.906 | 0.902 | 0.864 | pass (limit +0.01) | -0.038 |
| heading error median, rect state, 5-10 m (deg) | 1.564 | 1.564 | 1.525 | 1.568 | pass (limit +0.1) | +0.043 |
| heading error p90, rect state, 5-10 m (deg) | 5.59 | 5.59 | 5.648 | 5.713 | FAIL (limit +0.1) | +0.065 |
| heading error median, point state, 5-10 m (deg) | 3.495 | 3.495 | 3.498 | 3.508 | pass (limit +0.1) | +0.01 |
| heading error p90, point state, 5-10 m (deg) | 13.26 | 13.26 | 13.28 | 13.98 | FAIL (limit +0.1) | +0.704 |
| IDF1 within 15 m, rect positions | 0.8684 | 0.8684 | 0.8705 | 0.8632 | FAIL (limit -0.005) | -0.0073 |
| IDF1 within 15 m, point positions | 0.8577 | 0.8577 | 0.8621 | 0.854 | pass (limit -0.005) | -0.0081 |
| identity switches within 15 m, rect positions | 8 | 8 | 7 | 8 | pass (limit +1) | +1 |
| identity switches within 15 m, point positions | 10 | 10 | 7 | 11 | pass (limit +1) | +4 |

### Hard zone rule in three forms (point = class-size box at the track point; rectangle = rectangle state where there is one; either-state = rectangle, plus the point box of a track whose two states disagree)

"safe" is computed from the saved runs (extra_eval.py) for every column, so it also shows what the either-state rule alone would do on R0 / R1 / R2 / r3 (static re-read).

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| hard rule point, filtered (straight road, no intersection): occupied recall | 97.62 % | 97.62 % | 97.62 % | 96.43 % | FAIL (limit 0.2 pts) | -1.19 pts |
| hard rule point, filtered (straight road, no intersection): false occupied (zone empty) | 2.21 % | 2.21 % | 2.21 % | 2.21 % | pass (limit 0.3 pts) | +0.00 pts |
| hard rule point, filtered (straight road, no intersection): episodes seen / all | 6 | 6 | 6 | 6 |  | +0 |
| hard rule rect, filtered (straight road, no intersection): occupied recall | 97.62 % | 97.62 % | 97.62 % | 97.62 % | pass (limit 0.2 pts) | +0.00 pts |
| hard rule rect, filtered (straight road, no intersection): false occupied (zone empty) | 1.47 % | 1.47 % | 1.47 % | 0.74 % | pass (limit 0.3 pts) | -0.73 pts |
| hard rule rect, filtered (straight road, no intersection): episodes seen / all | 6 | 6 | 6 | 6 |  | +0 |
| hard rule safe, filtered (straight road, no intersection): occupied recall | 97.62 % | 97.62 % | 97.62 % | 97.62 % |  | +0.00 pts |
| hard rule safe, filtered (straight road, no intersection): false occupied (zone empty) | 1.47 % | 1.47 % | 1.47 % | 0.74 % |  | -0.73 pts |
| hard rule safe, filtered (straight road, no intersection): episodes seen / all | 6 | 6 | 6 | 6 |  | +0 |
| hard rule point, unfiltered: occupied recall | 91.06 % | 91.06 % | 91.06 % | 89.79 % |  | -1.27 pts |
| hard rule point, unfiltered: false occupied (zone empty) | 3.30 % | 3.30 % | 3.08 % | 3.88 % |  | +0.80 pts |
| hard rule point, unfiltered: episodes seen / all | 12 | 12 | 12 | 12 |  | +0 |
| hard rule rect, unfiltered: occupied recall | 93.19 % | 93.19 % | 93.19 % | 93.62 % |  | +0.43 pts |
| hard rule rect, unfiltered: false occupied (zone empty) | 1.61 % | 1.61 % | 1.61 % | 1.68 % |  | +0.07 pts |
| hard rule rect, unfiltered: episodes seen / all | 12 | 12 | 12 | 12 |  | +0 |
| hard rule safe, unfiltered: occupied recall | 93.19 % | 93.19 % | 93.19 % | 93.62 % |  | +0.43 pts |
| hard rule safe, unfiltered: false occupied (zone empty) | 1.68 % | 1.68 % | 1.68 % | 1.68 % |  | +0.00 pts |
| hard rule safe, unfiltered: episodes seen / all | 12 | 12 | 12 | 12 |  | +0 |

### Zone probability rule, the recorded rows: "P >= 0.3 held 0.3 s" and drop-outs (`zone_prob.py`, rules raw / p1>=0.3 / h3p1>=0.3)

Probability rule on the rectangle state only (as recorded).

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| hard overlap, any published track (rectangle state, as the zone_prob record): recall, all frames | 97.62 % | 97.62 % | 97.62 % | 97.62 % |  | +0.00 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): recall, frames >= 3 | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): false occupied | 1.47 % | 1.47 % | 1.47 % | 0.74 % |  | -0.74 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): drop-outs inside episodes (>= 1 frame) | 0 | 0 | 0 | 0 |  | +0 |
| hard overlap, any published track (rectangle state, as the zone_prob record): drop-outs >= 3 frames | 0 | 0 | 0 | 0 |  | +0 |
| hard overlap, any published track (rectangle state, as the zone_prob record): episodes never seen | 0 | 0 | 0 | 0 |  | +0 |
| P >= 0.3: recall, all frames | 97.62 % | 97.62 % | 97.62 % | 97.62 % | pass (limit 0.2 pts) | +0.00 pts |
| P >= 0.3: recall, frames >= 3 | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| P >= 0.3: false occupied | 2.08 % | 2.08 % | 2.08 % | 1.59 % | pass (limit 0.3 pts) | -0.49 pts |
| P >= 0.3: drop-outs inside episodes (>= 1 frame) | 0 | 0 | 0 | 0 | pass (limit +0) | +0 |
| P >= 0.3: drop-outs >= 3 frames | 0 | 0 | 0 | 0 | pass (limit +0) | +0 |
| P >= 0.3: episodes never seen | 0 | 0 | 0 | 0 |  | +0 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): recall, all frames | 97.62 % | 97.62 % | 97.62 % | 97.62 % | pass (limit 0.2 pts) | +0.00 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): recall, frames >= 3 | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): false occupied | 3.92 % | 3.92 % | 3.92 % | 3.68 % | pass (limit 0.3 pts) | -0.25 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): drop-outs inside episodes (>= 1 frame) | 0 | 0 | 0 | 0 | pass (limit +0) | +0 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): drop-outs >= 3 frames | 0 | 0 | 0 | 0 | pass (limit +0) | +0 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): episodes never seen | 0 | 0 | 0 | 0 |  | +0 |

### Small classes, reported separately and unweighted (owner rule); "excl" = side-frames whose first class present is that one (the record's definition)

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| riders (filtered), side-frames occupied only by this class | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), distinct objects | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), point: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), point: recall | n/a | n/a | n/a | n/a |  |  |
| riders (filtered), point: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), rect: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), rect: recall | n/a | n/a | n/a | n/a |  |  |
| riders (filtered), rect: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), safe: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (filtered), safe: recall | n/a | n/a | n/a | n/a |  |  |
| riders (filtered), safe: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), side-frames occupied only by this class | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), distinct objects | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), point: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), point: recall | n/a | n/a | n/a | n/a |  |  |
| riders (unfiltered), point: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), rect: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), rect: recall | n/a | n/a | n/a | n/a |  |  |
| riders (unfiltered), rect: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), safe: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| riders (unfiltered), safe: recall | n/a | n/a | n/a | n/a |  |  |
| riders (unfiltered), safe: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), side-frames occupied only by this class | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), distinct objects | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), point: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), point: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (filtered), point: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), rect: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), rect: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (filtered), rect: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), safe: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (filtered), safe: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (filtered), safe: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), side-frames occupied only by this class | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), distinct objects | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), point: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), point: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (unfiltered), point: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), rect: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), rect: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (unfiltered), rect: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), safe: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| two-wheelers (unfiltered), safe: recall | n/a | n/a | n/a | n/a |  |  |
| two-wheelers (unfiltered), safe: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), side-frames occupied only by this class | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), distinct objects | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), point: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), point: recall | n/a | n/a | n/a | n/a |  |  |
| pedestrians (filtered), point: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), rect: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), rect: recall | n/a | n/a | n/a | n/a |  |  |
| pedestrians (filtered), rect: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), safe: frames read occupied / recall | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (filtered), safe: recall | n/a | n/a | n/a | n/a |  |  |
| pedestrians (filtered), safe: distinct objects seen at least once | 0 | 0 | 0 | 0 |  | +0 |
| pedestrians (unfiltered), side-frames occupied only by this class | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), distinct objects | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), point: frames read occupied / recall | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), point: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (unfiltered), point: distinct objects seen at least once | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), rect: frames read occupied / recall | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), rect: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (unfiltered), rect: distinct objects seen at least once | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), safe: frames read occupied / recall | 16 | 16 | 16 | 16 |  | +0 |
| pedestrians (unfiltered), safe: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (unfiltered), safe: distinct objects seen at least once | 16 | 16 | 16 | 16 |  | +0 |

### Rectangle start gate and inconsistent track-frames

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| tracker statistic rect_init | 2452 | 2452 | 2418 | 2193 |  | -225 |
| tracker statistic line_init | 24 | 24 | 24 | 24 |  | +0 |
| tracker statistic rect_reinit | 1075 | 1075 | 1059 | 913 |  | -146 |
| tracker statistic rect_tie | n/a | n/a | n/a | 1100 |  |  |
| tracker statistic rect_withheld | n/a | n/a | n/a | 77 |  |  |
| tracker statistic gate_n | n/a | n/a | n/a | 18861 |  |  |
| tracker statistic gate_within_1cm | n/a | n/a | n/a | n/a |  |  |
| tracker statistic gate_within_10cm | n/a | n/a | n/a | 5 |  |  |
| tracker statistic dup_new_merged | 89 | 89 | 93 | 77 |  | -16 |
| published track-frames | 23381 | 23381 | 23353 | 23542 |  | +189 |
| published track-frames with a rectangle | 18702 | 18702 | 18671 | 18784 |  | +113 |
| INCONSISTENT track-frames (rectangle farther than max(2 m, 0.15 range) from own point state) | 1972 | 1972 | 1921 | 400 |  | -1521 |

## TRAINING, 93 sequences (optimistic)

### Tracker state and identity

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| centre error median, rect state, 0-5m (m) | 0.4 | 0.4 | 0.402 | 0.4 | pass (limit +0.01) | -0.002 |
| centre error median, rect state, 5-10m (m) | 0.3 | 0.3 | 0.301 | 0.299 | pass (limit +0.01) | -0.002 |
| centre error median, rect state, 10-15m (m) | 0.437 | 0.437 | 0.438 | 0.439 | pass (limit +0.01) | +0.001 |
| centre error median, rect state, 15-30m (m) | 0.789 | 0.789 | 0.789 | 0.781 | pass (limit +0.01) | -0.008 |
| centre error median, point state, 0-5m (m) | 0.518 | 0.518 | 0.521 | 0.521 | pass (limit +0.01) | +0 |
| centre error median, point state, 5-10m (m) | 0.389 | 0.389 | 0.388 | 0.386 | pass (limit +0.01) | -0.002 |
| centre error median, point state, 10-15m (m) | 0.585 | 0.585 | 0.587 | 0.578 | pass (limit +0.01) | -0.009 |
| centre error median, point state, 15-30m (m) | 0.99 | 0.99 | 0.989 | 0.939 | pass (limit +0.01) | -0.05 |
| heading error median, rect state, 5-10 m (deg) | 1.374 | 1.374 | 1.365 | 1.369 | pass (limit +0.1) | +0.004 |
| heading error p90, rect state, 5-10 m (deg) | 6.138 | 6.138 | 6.193 | 6.142 | pass (limit +0.1) | -0.051 |
| heading error median, point state, 5-10 m (deg) | 2.438 | 2.438 | 2.452 | 2.466 | pass (limit +0.1) | +0.014 |
| heading error p90, point state, 5-10 m (deg) | 13.4 | 13.4 | 13.51 | 13.2 | pass (limit +0.1) | -0.303 |
| IDF1 within 15 m, rect positions | 0.8323 | 0.8323 | 0.8315 | 0.8338 | pass (limit -0.005) | +0.0023 |
| IDF1 within 15 m, point positions | 0.8074 | 0.8074 | 0.8062 | 0.8133 | pass (limit -0.005) | +0.0071 |
| identity switches within 15 m, rect positions | 227 | 227 | 220 | 218 |  | -2 |
| identity switches within 15 m, point positions | 230 | 230 | 234 | 221 |  | -13 |

### Hard zone rule in three forms (point = class-size box at the track point; rectangle = rectangle state where there is one; either-state = rectangle, plus the point box of a track whose two states disagree)

"safe" is computed from the saved runs (extra_eval.py) for every column, so it also shows what the either-state rule alone would do on R0 / R1 / R2 / r3 (static re-read).

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| hard rule point, filtered (straight road, no intersection): occupied recall | 92.04 % | 92.04 % | 91.94 % | 91.97 % | pass (limit 0.2 pts) | +0.03 pts |
| hard rule point, filtered (straight road, no intersection): false occupied (zone empty) | 4.21 % | 4.21 % | 4.19 % | 4.09 % | pass (limit 0.3 pts) | -0.10 pts |
| hard rule point, filtered (straight road, no intersection): episodes seen / all | 99 | 99 | 99 | 99 |  | +0 |
| hard rule rect, filtered (straight road, no intersection): occupied recall | 93.37 % | 93.37 % | 93.41 % | 93.54 % | pass (limit 0.2 pts) | +0.13 pts |
| hard rule rect, filtered (straight road, no intersection): false occupied (zone empty) | 2.58 % | 2.58 % | 2.61 % | 2.58 % | pass (limit 0.3 pts) | -0.03 pts |
| hard rule rect, filtered (straight road, no intersection): episodes seen / all | 100 | 100 | 100 | 100 |  | +0 |
| hard rule safe, filtered (straight road, no intersection): occupied recall | 93.37 % | 93.37 % | 93.41 % | 93.54 % |  | +0.13 pts |
| hard rule safe, filtered (straight road, no intersection): false occupied (zone empty) | 3.48 % | 3.48 % | 3.46 % | 2.58 % |  | -0.88 pts |
| hard rule safe, filtered (straight road, no intersection): episodes seen / all | 100 | 100 | 100 | 100 |  | +0 |
| hard rule point, unfiltered: occupied recall | 91.64 % | 91.64 % | 91.53 % | 91.44 % |  | -0.09 pts |
| hard rule point, unfiltered: false occupied (zone empty) | 4.86 % | 4.86 % | 4.90 % | 4.67 % |  | -0.23 pts |
| hard rule point, unfiltered: episodes seen / all | 154 | 154 | 154 | 155 |  | +1 |
| hard rule rect, unfiltered: occupied recall | 92.32 % | 92.32 % | 92.31 % | 92.63 % |  | +0.32 pts |
| hard rule rect, unfiltered: false occupied (zone empty) | 3.13 % | 3.13 % | 3.05 % | 2.98 % |  | -0.07 pts |
| hard rule rect, unfiltered: episodes seen / all | 153 | 153 | 154 | 154 |  | +0 |
| hard rule safe, unfiltered: occupied recall | 92.59 % | 92.59 % | 92.61 % | 92.63 % |  | +0.02 pts |
| hard rule safe, unfiltered: false occupied (zone empty) | 4.24 % | 4.24 % | 4.19 % | 3.00 % |  | -1.19 pts |
| hard rule safe, unfiltered: episodes seen / all | 153 | 153 | 154 | 154 |  | +0 |

### Zone probability rule, the recorded rows: "P >= 0.3 held 0.3 s" and drop-outs (`zone_prob.py`, rules raw / p1>=0.3 / h3p1>=0.3)

Probability rule on the rectangle state only (as recorded).

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| hard overlap, any published track (rectangle state, as the zone_prob record): recall, all frames | 93.37 % | 93.37 % | 93.41 % | 93.54 % |  | +0.13 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): recall, frames >= 3 | 95.80 % | 95.80 % | 95.83 % | 95.97 % |  | +0.14 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): false occupied | 2.58 % | 2.58 % | 2.61 % | 2.58 % |  | -0.03 pts |
| hard overlap, any published track (rectangle state, as the zone_prob record): drop-outs inside episodes (>= 1 frame) | 25 | 25 | 25 | 25 |  | +0 |
| hard overlap, any published track (rectangle state, as the zone_prob record): drop-outs >= 3 frames | 5 | 5 | 5 | 5 |  | +0 |
| hard overlap, any published track (rectangle state, as the zone_prob record): episodes never seen | 4 | 4 | 4 | 4 |  | +0 |
| P >= 0.3: recall, all frames | 94.78 % | 94.78 % | 94.81 % | 94.84 % | pass (limit 0.2 pts) | +0.03 pts |
| P >= 0.3: recall, frames >= 3 | 97.22 % | 97.22 % | 97.26 % | 97.29 % |  | +0.03 pts |
| P >= 0.3: false occupied | 3.17 % | 3.17 % | 3.11 % | 3.14 % | pass (limit 0.3 pts) | +0.03 pts |
| P >= 0.3: drop-outs inside episodes (>= 1 frame) | 15 | 15 | 15 | 16 | FAIL (limit +0) | +1 |
| P >= 0.3: drop-outs >= 3 frames | 2 | 2 | 2 | 2 | pass (limit +0) | +0 |
| P >= 0.3: episodes never seen | 3 | 3 | 3 | 3 |  | +0 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): recall, all frames | 95.59 % | 95.59 % | 95.63 % | 95.69 % | pass (limit 0.2 pts) | +0.07 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): recall, frames >= 3 | 98.07 % | 98.07 % | 98.10 % | 98.17 % |  | +0.07 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): false occupied | 6.83 % | 6.83 % | 6.80 % | 6.69 % | pass (limit 0.3 pts) | -0.11 pts |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): drop-outs inside episodes (>= 1 frame) | 2 | 2 | 2 | 2 | pass (limit +0) | +0 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): drop-outs >= 3 frames | 0 | 0 | 0 | 1 | FAIL (limit +0) | +1 |
| P >= 0.3 held 3 frames = 0.3 s (recommended rule): episodes never seen | 3 | 3 | 3 | 3 |  | +0 |

### Small classes, reported separately and unweighted (owner rule); "excl" = side-frames whose first class present is that one (the record's definition)

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| riders (filtered), side-frames occupied only by this class | 14 | 14 | 14 | 14 |  | +0 |
| riders (filtered), distinct objects | 3 | 3 | 3 | 3 |  | +0 |
| riders (filtered), point: frames read occupied / recall | 11 | 11 | 11 | 11 |  | +0 |
| riders (filtered), point: recall | 78.57 % | 78.57 % | 78.57 % | 78.57 % |  | +0.00 pts |
| riders (filtered), point: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| riders (filtered), rect: frames read occupied / recall | 12 | 12 | 12 | 12 |  | +0 |
| riders (filtered), rect: recall | 85.71 % | 85.71 % | 85.71 % | 85.71 % |  | +0.00 pts |
| riders (filtered), rect: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| riders (filtered), safe: frames read occupied / recall | 12 | 12 | 12 | 12 |  | +0 |
| riders (filtered), safe: recall | 85.71 % | 85.71 % | 85.71 % | 85.71 % |  | +0.00 pts |
| riders (filtered), safe: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| riders (unfiltered), side-frames occupied only by this class | 27 | 27 | 27 | 27 |  | +0 |
| riders (unfiltered), distinct objects | 4 | 4 | 4 | 4 |  | +0 |
| riders (unfiltered), point: frames read occupied / recall | 23 | 23 | 23 | 23 |  | +0 |
| riders (unfiltered), point: recall | 85.19 % | 85.19 % | 85.19 % | 85.19 % |  | +0.00 pts |
| riders (unfiltered), point: distinct objects seen at least once | 3 | 3 | 3 | 3 |  | +0 |
| riders (unfiltered), rect: frames read occupied / recall | 24 | 24 | 24 | 24 |  | +0 |
| riders (unfiltered), rect: recall | 88.89 % | 88.89 % | 88.89 % | 88.89 % |  | +0.00 pts |
| riders (unfiltered), rect: distinct objects seen at least once | 3 | 3 | 3 | 3 |  | +0 |
| riders (unfiltered), safe: frames read occupied / recall | 24 | 24 | 24 | 24 |  | +0 |
| riders (unfiltered), safe: recall | 88.89 % | 88.89 % | 88.89 % | 88.89 % |  | +0.00 pts |
| riders (unfiltered), safe: distinct objects seen at least once | 3 | 3 | 3 | 3 |  | +0 |
| two-wheelers (filtered), side-frames occupied only by this class | 14 | 14 | 14 | 14 |  | +0 |
| two-wheelers (filtered), distinct objects | 4 | 4 | 4 | 4 |  | +0 |
| two-wheelers (filtered), point: frames read occupied / recall | 7 | 7 | 4 | 7 |  | +3 |
| two-wheelers (filtered), point: recall | 50.00 % | 50.00 % | 28.57 % | 50.00 % |  | +21.43 pts |
| two-wheelers (filtered), point: distinct objects seen at least once | 3 | 3 | 2 | 3 |  | +1 |
| two-wheelers (filtered), rect: frames read occupied / recall | 9 | 9 | 9 | 9 |  | +0 |
| two-wheelers (filtered), rect: recall | 64.29 % | 64.29 % | 64.29 % | 64.29 % |  | +0.00 pts |
| two-wheelers (filtered), rect: distinct objects seen at least once | 3 | 3 | 3 | 3 |  | +0 |
| two-wheelers (filtered), safe: frames read occupied / recall | 9 | 9 | 9 | 9 |  | +0 |
| two-wheelers (filtered), safe: recall | 64.29 % | 64.29 % | 64.29 % | 64.29 % |  | +0.00 pts |
| two-wheelers (filtered), safe: distinct objects seen at least once | 3 | 3 | 3 | 3 |  | +0 |
| two-wheelers (unfiltered), side-frames occupied only by this class | 23 | 23 | 23 | 23 |  | +0 |
| two-wheelers (unfiltered), distinct objects | 5 | 5 | 5 | 5 |  | +0 |
| two-wheelers (unfiltered), point: frames read occupied / recall | 16 | 16 | 12 | 12 |  | +0 |
| two-wheelers (unfiltered), point: recall | 69.57 % | 69.57 % | 52.17 % | 52.17 % |  | +0.00 pts |
| two-wheelers (unfiltered), point: distinct objects seen at least once | 4 | 4 | 4 | 4 |  | +0 |
| two-wheelers (unfiltered), rect: frames read occupied / recall | 15 | 15 | 15 | 15 |  | +0 |
| two-wheelers (unfiltered), rect: recall | 65.22 % | 65.22 % | 65.22 % | 65.22 % |  | +0.00 pts |
| two-wheelers (unfiltered), rect: distinct objects seen at least once | 4 | 4 | 4 | 4 |  | +0 |
| two-wheelers (unfiltered), safe: frames read occupied / recall | 18 | 18 | 18 | 15 |  | -3 |
| two-wheelers (unfiltered), safe: recall | 78.26 % | 78.26 % | 78.26 % | 65.22 % |  | -13.04 pts |
| two-wheelers (unfiltered), safe: distinct objects seen at least once | 4 | 4 | 4 | 4 |  | +0 |
| pedestrians (filtered), side-frames occupied only by this class | 12 | 12 | 12 | 12 |  | +0 |
| pedestrians (filtered), distinct objects | 2 | 2 | 2 | 2 |  | +0 |
| pedestrians (filtered), point: frames read occupied / recall | 12 | 12 | 12 | 12 |  | +0 |
| pedestrians (filtered), point: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (filtered), point: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| pedestrians (filtered), rect: frames read occupied / recall | 12 | 12 | 12 | 12 |  | +0 |
| pedestrians (filtered), rect: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (filtered), rect: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| pedestrians (filtered), safe: frames read occupied / recall | 12 | 12 | 12 | 12 |  | +0 |
| pedestrians (filtered), safe: recall | 100.00 % | 100.00 % | 100.00 % | 100.00 % |  | +0.00 pts |
| pedestrians (filtered), safe: distinct objects seen at least once | 2 | 2 | 2 | 2 |  | +0 |
| pedestrians (unfiltered), side-frames occupied only by this class | 63 | 63 | 63 | 63 |  | +0 |
| pedestrians (unfiltered), distinct objects | 8 | 8 | 8 | 8 |  | +0 |
| pedestrians (unfiltered), point: frames read occupied / recall | 54 | 54 | 53 | 51 |  | -2 |
| pedestrians (unfiltered), point: recall | 85.71 % | 85.71 % | 84.13 % | 80.95 % |  | -3.18 pts |
| pedestrians (unfiltered), point: distinct objects seen at least once | 8 | 8 | 8 | 7 |  | -1 |
| pedestrians (unfiltered), rect: frames read occupied / recall | 52 | 52 | 52 | 51 |  | -1 |
| pedestrians (unfiltered), rect: recall | 82.54 % | 82.54 % | 82.54 % | 80.95 % |  | -1.59 pts |
| pedestrians (unfiltered), rect: distinct objects seen at least once | 8 | 8 | 8 | 7 |  | -1 |
| pedestrians (unfiltered), safe: frames read occupied / recall | 54 | 54 | 54 | 51 |  | -3 |
| pedestrians (unfiltered), safe: recall | 85.71 % | 85.71 % | 85.71 % | 80.95 % |  | -4.76 pts |
| pedestrians (unfiltered), safe: distinct objects seen at least once | 8 | 8 | 8 | 7 |  | -1 |

### Rectangle start gate and inconsistent track-frames

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| tracker statistic rect_init | 31023 | 31023 | 30798 | 24743 |  | -6055 |
| tracker statistic line_init | 521 | 521 | 525 | 533 |  | +8 |
| tracker statistic rect_reinit | 15080 | 15080 | 15020 | 11613 |  | -3407 |
| tracker statistic rect_tie | n/a | n/a | n/a | 12442 |  |  |
| tracker statistic rect_withheld | n/a | n/a | n/a | 1392 |  |  |
| tracker statistic gate_n | n/a | n/a | n/a | 237095 |  |  |
| tracker statistic gate_within_1cm | n/a | n/a | n/a | 3 |  |  |
| tracker statistic gate_within_10cm | n/a | n/a | n/a | 81 |  |  |
| tracker statistic dup_new_merged | 1177 | 1177 | 1191 | 1002 |  | -189 |
| published track-frames | 290088 | 290088 | 290348 | 294547 |  | +4199 |
| published track-frames with a rectangle | 232690 | 232690 | 232628 | 235703 |  | +3075 |
| INCONSISTENT track-frames (rectangle farther than max(2 m, 0.15 range) from own point state) | 30591 | 30591 | 30579 | 6639 |  | -2.394e+04 |

## LANE RUN (`i_b640_comma`, 8 val clips, real pod lanes int8 + comma lanes)

### Lane boundaries, edges, lane zone and the hard rule in this run

| metric | R0 record | R0 re-run | r3 | r5 = r3 + K2 + P | r5 vs R0 (threshold, not approved) | r5 - r3 |
|---|---|---|---|---|---|---|
| first lane boundary valid, ahead | 96.96 % | 96.96 % | 96.96 % | 96.96 % | pass (limit 1 pts) | +0.00 pts |
| first lane boundary error median, ahead (m) | 0.025 | 0.025 | 0.025 | 0.025 | pass (limit +0.01) | +0 |
| first lane boundary valid, beside | 94.37 % | 94.37 % | 94.37 % | 94.37 % | pass (limit 1 pts) | +0.00 pts |
| first lane boundary error median, beside (m) | 0.019 | 0.019 | 0.019 | 0.019 | pass (limit +0.01) | +0 |
| first lane boundary valid, behind | 96.09 % | 96.09 % | 96.09 % | 96.09 % | pass (limit 1 pts) | +0.00 pts |
| first lane boundary error median, behind (m) | 0.038 | 0.038 | 0.038 | 0.038 | pass (limit +0.01) | +0 |
| road edge valid, beside | 91.80 % | 91.80 % | 91.80 % | 91.80 % | pass (limit 1 pts) | +0.00 pts |
| road edge error median, beside (m) | 0.341 | 0.341 | 0.341 | 0.341 | pass (limit +0.01) | +0 |
| road edge valid, behind | 91.53 % | 91.53 % | 91.53 % | 91.53 % | pass (limit 1 pts) | +0.00 pts |
| road edge error median, behind (m) | 0.342 | 0.342 | 0.342 | 0.342 | pass (limit +0.01) | +0 |
| adjacent lane not available (lane-shaped zone), filtered: recall | 88.71 % | 88.71 % | 88.71 % | 88.71 % | pass (limit 0.2 pts) | +0.00 pts |
| adjacent lane not available (lane-shaped zone), filtered: false | 4.22 % | 4.22 % | 4.22 % | 5.18 % | FAIL (limit 0.3 pts) | +0.96 pts |
| same, fixed rectangle zone, filtered: recall | 72.58 % | 72.58 % | 72.58 % | 75.81 % | pass (limit 0.2 pts) | +3.23 pts |
| same, fixed rectangle zone, filtered: false | 1.15 % | 1.15 % | 1.15 % | 1.15 % | pass (limit 0.3 pts) | +0.00 pts |
| lane of a tracked car right (clear), of available | 92.09 % | 92.09 % | 92.09 % | 92.33 % |  | +0.24 pts |
| hard zone rule, rectangle state (this run), filtered: recall | 85.42 % | 85.42 % | 85.42 % | 83.33 % | FAIL (limit 0.2 pts) | -2.09 pts |
| hard zone rule, rectangle state (this run), filtered: false occupied | 1.97 % | 1.97 % | 1.97 % | 2.12 % | pass (limit 0.3 pts) | +0.15 pts |
| hard zone rule, point state (this run), filtered: recall | 95.83 % | 95.83 % | 95.83 % | 95.83 % | pass (limit 0.2 pts) | +0.00 pts |
| hard zone rule, point state (this run), filtered: false occupied | 3.63 % | 3.63 % | 3.93 % | 3.93 % | pass (limit 0.3 pts) | +0.00 pts |
| tracker: rectangle starts (trk_rect_init) | 2599 | 2599 | 2575 | 2183 |  | -392 |
| tracker: rect_tie | n/a | n/a | n/a | 1086 |  |  |
| tracker: rect_withheld | n/a | n/a | n/a | 79 |  |  |

