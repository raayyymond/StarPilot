# Delay compensation re-score (package T7 / RE-SCORE), noise mode r5 = r3 + K2 + P

Status: research twin (`rv_review_experiments/tcomp/`, copy of `tke/twin`), NOT the product cores.  Not approved by the owner as a decision; numbers only.
Source of the runs: `npu/results/bevtrack_noise/` (read only) through the twin, `NOISE_MODE=r5`; every published track carries predictions of the whole
lead on copies (`SAVE_LEADS`).  Evaluation: `tcomp/comp2.py` (port of the designer's `td3/comp.py`) and `tcomp/compana2.py`.
Variants (frame j's verdict is compared with the truth of frame j; frames j >= 2 only):

| name | meaning |
|---|---|
| V0 | tracks of frame j (zero delay) |
| L1 / L2 | tracks 0.1 s / 0.2 s old, as they are (what a consumer reads today) |
| C1 / C2 | the same tracks predicted by the exact lead 0.10 s / 0.20 s |
| C1m, C1p | lead 50 ms too short / too long (0.05 / 0.15 s) at age 0.1 s |
| C2m, C2p | lead 50 ms too short / too long (0.15 / 0.25 s) at age 0.2 s |
| C2c | age 0.2 s, lead 0.16 s = the product bound COMP_MAX (the clamp row); C2p is clamped to the same value by the product |

Reproduction check (train93, scored condition, P >= 0.3): the designer's prototype 147/237 and +0.94/+1.02 for L1, 129/211 and +0.02/+0.06 for C1.
This run gives exactly these numbers.  Scored condition = ego straight and not in an intersection (`ZF.keep_mask`).  Entry/exit lag in frames of 0.1 s,
brackets = early / on time / late.  Bootstrap = paired over sequences, 10000 draws, 95 %.

Reading of the sensitivity rows (train93, scored, P >= 0.3): a lead 50 ms too long costs +21 false occupied [+7, +35] at age 0.1 s and +25 [+10, +42] at age 0.2 s, and moves
entries about 0.6 frames early; a lead 50 ms too short costs +3 / +5 wrong free (not significant) and leaves the entry about 0.3 frames late.  The gain over the
uncompensated row is 18 wrong free and 26 false occupied at 0.1 s, 57 / 63 at 0.2 s: an error of 50 ms in the reference time costs a part of that,
about as much as the gain from the next 50 ms of delay; it does not turn the gain into a loss.  The clamp at 0.16 s keeps nearly the whole gain of the 0.2 s lead (163/216 against 164/223).
Hard rule (any track footprint overlaps the zone): over-long leads cost wrong free (+20 [+9, +32] at age 0.1 s), the sign of the worst outcome, so an
over-estimated delay is not the safe side for the hard rule.

Small classes: counts are small (rider 2 objects, two-wheeler 4, pedestrian 4 on train93; validation has none in the scored zone frames); read the object columns, not the frame ratios.
The two-wheeler row does not move with the delay (5 of 21 frames read free in every variant, one object): the misses are detector misses, not delay.

### train93 (93 sequences), run `lv_r5c`

**scored condition, P >= 0.3: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 83 / 206 |  |
| L1 0.1 s old, as today | 147 / 237 |  |
| C1m lead 0.05 s (50 ms short) | 126 / 216 | vs C1: wrong free -3 [-13, +7]; false occupied +5 [-7, +17] |
| **C1 lead 0.10 s (exact)** | 129 / 211 | vs L1: wrong free -18 [-35, -2]; false occupied -26 [-49, -4] |
| C1p lead 0.15 s (50 ms long) | 133 / 232 | vs C1: wrong free +4 [-5, +14]; false occupied +21 [+7, +35] |
| L2 0.2 s old, as today | 221 / 286 |  |
| C2m lead 0.15 s (50 ms short) | 163 / 221 | vs C2: wrong free -1 [-10, +9]; false occupied -2 [-16, +12] |
| C2c lead 0.16 s = the product bound (clamped) | 163 / 216 | vs C2: wrong free -1 [-8, +6]; false occupied -7 [-21, +6] |
| C2 lead 0.20 s (exact; above the bound) | 164 / 223 | vs L2: wrong free -57 [-91, -26]; false occupied -63 [-103, -25] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 173 / 248 | vs C2: wrong free +9 [-1, +20]; false occupied +25 [+10, +42] |

**scored condition, hard rule: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 123 / 169 |  |
| L1 0.1 s old, as today | 190 / 206 |  |
| C1m lead 0.05 s (50 ms short) | 180 / 176 | vs C1: wrong free +9 [-2, +21]; false occupied +3 [-9, +15] |
| **C1 lead 0.10 s (exact)** | 171 / 173 | vs L1: wrong free -19 [-37, -1]; false occupied -33 [-55, -12] |
| C1p lead 0.15 s (50 ms long) | 191 / 179 | vs C1: wrong free +20 [+9, +32]; false occupied +6 [-7, +21] |
| L2 0.2 s old, as today | 264 / 258 |  |
| C2m lead 0.15 s (50 ms short) | 223 / 175 | vs C2: wrong free +6 [-9, +20]; false occupied +2 [-7, +11] |
| C2c lead 0.16 s = the product bound (clamped) | 225 / 175 | vs C2: wrong free +8 [-3, +20]; false occupied +2 [-6, +10] |
| C2 lead 0.20 s (exact; above the bound) | 217 / 173 | vs L2: wrong free -47 [-84, -11]; false occupied -85 [-122, -51] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 232 / 179 | vs C2: wrong free +15 [+5, +26]; false occupied +6 [-6, +19] |

**all frames, P >= 0.3: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 172 / 343 |  |
| L1 0.1 s old, as today | 288 / 385 |  |
| C1m lead 0.05 s (50 ms short) | 250 / 355 | vs C1: wrong free +0 [-15, +15]; false occupied -5 [-25, +13] |
| **C1 lead 0.10 s (exact)** | 250 / 360 | vs L1: wrong free -38 [-60, -16]; false occupied -25 [-53, +3] |
| C1p lead 0.15 s (50 ms long) | 269 / 394 | vs C1: wrong free +19 [+5, +35]; false occupied +34 [+17, +52] |
| L2 0.2 s old, as today | 439 / 466 |  |
| C2m lead 0.15 s (50 ms short) | 322 / 374 | vs C2: wrong free +1 [-14, +16]; false occupied -13 [-31, +4] |
| C2c lead 0.16 s = the product bound (clamped) | 320 / 370 | vs C2: wrong free -1 [-12, +10]; false occupied -17 [-34, -1] |
| C2 lead 0.20 s (exact; above the bound) | 321 / 387 | vs L2: wrong free -118 [-162, -77]; false occupied -79 [-125, -33] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 342 / 424 | vs C2: wrong free +21 [+6, +38]; false occupied +37 [+20, +55] |

**all frames, hard rule: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 267 / 278 |  |
| L1 0.1 s old, as today | 391 / 328 |  |
| C1m lead 0.05 s (50 ms short) | 357 / 289 | vs C1: wrong free +10 [-4, +24]; false occupied +4 [-10, +18] |
| **C1 lead 0.10 s (exact)** | 347 / 285 | vs L1: wrong free -44 [-70, -19]; false occupied -43 [-66, -21] |
| C1p lead 0.15 s (50 ms long) | 374 / 300 | vs C1: wrong free +27 [+9, +46]; false occupied +15 [+0, +31] |
| L2 0.2 s old, as today | 541 / 410 |  |
| C2m lead 0.15 s (50 ms short) | 438 / 293 | vs C2: wrong free +10 [-7, +26]; false occupied +1 [-11, +12] |
| C2c lead 0.16 s = the product bound (clamped) | 439 / 294 | vs C2: wrong free +11 [-3, +25]; false occupied +2 [-8, +12] |
| C2 lead 0.20 s (exact; above the bound) | 428 / 292 | vs L2: wrong free -113 [-161, -66]; false occupied -118 [-159, -79] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 446 / 307 | vs C2: wrong free +18 [+2, +35]; false occupied +15 [+0, +31] |

**zone entry and exit, scored condition, P >= 0.3** (frames of 0.1 s, + = late; in brackets early / on time / late; episodes never read occupied)

| variant | episodes | entries: mean | exits: mean | never read |
|---|---|---|---|---|
| V0 zero delay | 81 | +0.00 (12 / 31 / 10) | +0.19 (12 / 22 / 18) | 3 |
| L1 0.1 s old, as today | 81 | +0.94 (4 / 8 / 40) | +1.02 (6 / 7 / 39) | 4 |
| C1m lead 0.05 s (50 ms short) | 81 | +0.36 (6 / 29 / 18) | +0.58 (8 / 16 / 28) | 3 |
| **C1 lead 0.10 s (exact)** | 81 | +0.02 (14 / 27 / 12) | +0.06 (14 / 22 / 16) | 3 |
| C1p lead 0.15 s (50 ms long) | 81 | -0.60 (33 / 13 / 7) | -0.33 (24 / 17 / 11) | 3 |
| L2 0.2 s old, as today | 81 | +1.71 (5 / 1 / 46) | +1.83 (2 / 5 / 46) | 4 |
| C2m lead 0.15 s (50 ms short) | 81 | +0.28 (9 / 25 / 20) | +0.58 (7 / 18 / 28) | 2 |
| C2c lead 0.16 s = the product bound (clamped) | 81 | +0.19 (10 / 26 / 18) | +0.42 (9 / 21 / 23) | 2 |
| C2 lead 0.20 s (exact; above the bound) | 81 | -0.15 (20 / 20 / 14) | +0.09 (14 / 24 / 15) | 2 |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 81 | -0.67 (35 / 11 / 8) | -0.30 (24 / 18 / 11) | 2 |

*car coming from BEHIND (faster than the ego by > 0.5 m/s at entry)*: V0: entry -0.75 (2 / 1 / 1), exit +0.08 (5 / 1 / 6); L1: entry +0.00 (1 / 1 / 2), exit +0.58 (4 / 2 / 6); C1: entry -0.75 (2 / 1 / 1), exit -0.58 (7 / 0 / 5); L2: entry +0.75 (1 / 0 / 3), exit +1.25 (1 / 3 / 8); C2c: entry -0.75 (2 / 1 / 1), exit -0.08 (5 / 2 / 5); C2: entry -0.75 (2 / 1 / 1), exit -0.42 (7 / 0 / 5)

*car the ego overtakes (slower by > 0.5 m/s at entry)*: V0: entry +0.06 (10 / 30 / 9), exit +0.25 (6 / 16 / 10); L1: entry +1.02 (3 / 7 / 38), exit +1.16 (2 / 4 / 26); C1: entry +0.08 (12 / 26 / 11), exit +0.28 (6 / 17 / 9); L2: entry +1.79 (4 / 1 / 43), exit +1.97 (1 / 2 / 30); C2c: entry +0.26 (8 / 25 / 17), exit +0.61 (4 / 13 / 16); C2: entry -0.10 (18 / 19 / 13), exit +0.30 (6 / 18 / 9)

**small classes by distinct object (ground-truth uuid), scored condition, P >= 0.3**: object-frames in the zone / of them read free / distinct objects / objects read free in at least one frame

| class | variant | object-frames | read free | objects | objects read free at least once |
|---|---|---|---|---|---|
| rider | V0 | 12 | 0 | 2 | 0 |
| rider | L1 | 12 | 1 | 2 | 1 |
| rider | C1 | 12 | 0 | 2 | 0 |
| rider | L2 | 12 | 2 | 2 | 1 |
| rider | C2c | 12 | 0 | 2 | 0 |
| rider | C2 | 12 | 0 | 2 | 0 |
| two_wheeler | V0 | 21 | 5 | 4 | 1 |
| two_wheeler | L1 | 21 | 5 | 4 | 1 |
| two_wheeler | C1 | 21 | 5 | 4 | 1 |
| two_wheeler | L2 | 21 | 5 | 4 | 1 |
| two_wheeler | C2c | 21 | 5 | 4 | 1 |
| two_wheeler | C2 | 21 | 5 | 4 | 1 |
| pedestrian | V0 | 57 | 0 | 4 | 0 |
| pedestrian | L1 | 57 | 2 | 4 | 2 |
| pedestrian | C1 | 57 | 0 | 4 | 0 |
| pedestrian | L2 | 57 | 4 | 4 | 2 |
| pedestrian | C2c | 57 | 1 | 4 | 1 |
| pedestrian | C2 | 57 | 1 | 4 | 1 |


### val (10 sequences), run `lv_r5c`

**scored condition, P >= 0.3: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 0 / 13 |  |
| L1 0.1 s old, as today | 4 / 16 |  |
| C1m lead 0.05 s (50 ms short) | 2 / 16 | vs C1: wrong free +1 [+0, +3]; false occupied +2 [+0, +5] |
| **C1 lead 0.10 s (exact)** | 1 / 14 | vs L1: wrong free -3 [-7, +0]; false occupied -2 [-6, +0] |
| C1p lead 0.15 s (50 ms long) | 2 / 15 | vs C1: wrong free +1 [+0, +3]; false occupied +1 [-2, +4] |
| L2 0.2 s old, as today | 8 / 20 |  |
| C2m lead 0.15 s (50 ms short) | 3 / 14 | vs C2: wrong free +1 [+0, +3]; false occupied +0 [-3, +3] |
| C2c lead 0.16 s = the product bound (clamped) | 3 / 15 | vs C2: wrong free +1 [+0, +3]; false occupied +1 [-2, +4] |
| C2 lead 0.20 s (exact; above the bound) | 2 / 14 | vs L2: wrong free -6 [-14, +0]; false occupied -6 [-15, +1] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 3 / 15 | vs C2: wrong free +1 [+0, +3]; false occupied +1 [-2, +4] |

**scored condition, hard rule: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 0 / 6 |  |
| L1 0.1 s old, as today | 4 / 10 |  |
| C1m lead 0.05 s (50 ms short) | 3 / 10 | vs C1: wrong free +1 [+0, +3]; false occupied +3 [+0, +6] |
| **C1 lead 0.10 s (exact)** | 2 / 7 | vs L1: wrong free -2 [-5, +0]; false occupied -3 [-8, +2] |
| C1p lead 0.15 s (50 ms long) | 2 / 9 | vs C1: wrong free +0 [+0, +0]; false occupied +2 [+0, +5] |
| L2 0.2 s old, as today | 9 / 14 |  |
| C2m lead 0.15 s (50 ms short) | 4 / 9 | vs C2: wrong free +0 [-3, +3]; false occupied +2 [+0, +5] |
| C2c lead 0.16 s = the product bound (clamped) | 3 / 9 | vs C2: wrong free -1 [-3, +0]; false occupied +2 [+0, +5] |
| C2 lead 0.20 s (exact; above the bound) | 4 / 7 | vs L2: wrong free -5 [-10, +0]; false occupied -7 [-16, +1] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 3 / 8 | vs C2: wrong free -1 [-3, +0]; false occupied +1 [+0, +3] |

**all frames, P >= 0.3: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 7 / 31 |  |
| L1 0.1 s old, as today | 14 / 35 |  |
| C1m lead 0.05 s (50 ms short) | 10 / 34 | vs C1: wrong free +0 [-3, +3]; false occupied -1 [-4, +2] |
| **C1 lead 0.10 s (exact)** | 10 / 35 | vs L1: wrong free -4 [-9, +1]; false occupied +0 [-6, +5] |
| C1p lead 0.15 s (50 ms long) | 12 / 35 | vs C1: wrong free +2 [-2, +6]; false occupied +0 [-4, +4] |
| L2 0.2 s old, as today | 25 / 43 |  |
| C2m lead 0.15 s (50 ms short) | 13 / 33 | vs C2: wrong free +0 [-3, +3]; false occupied -3 [-9, +3] |
| C2c lead 0.16 s = the product bound (clamped) | 13 / 34 | vs C2: wrong free +0 [-3, +3]; false occupied -2 [-8, +3] |
| C2 lead 0.20 s (exact; above the bound) | 13 / 36 | vs L2: wrong free -12 [-23, -2]; false occupied -7 [-18, +3] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 15 / 39 | vs C2: wrong free +2 [-2, +6]; false occupied +3 [-1, +7] |

**all frames, hard rule: wrong free / false occupied side-frames**

| variant | wrong free / false occupied | against the exact-lead row of the same age (95 %, paired bootstrap over sequences): wrong free; false occupied |
|---|---|---|
| V0 zero delay | 8 / 23 |  |
| L1 0.1 s old, as today | 17 / 29 |  |
| C1m lead 0.05 s (50 ms short) | 13 / 27 | vs C1: wrong free -1 [-4, +2]; false occupied +2 [+0, +5] |
| **C1 lead 0.10 s (exact)** | 14 / 25 | vs L1: wrong free -3 [-8, +3]; false occupied -4 [-9, +1] |
| C1p lead 0.15 s (50 ms long) | 16 / 27 | vs C1: wrong free +2 [-2, +6]; false occupied +2 [+0, +6] |
| L2 0.2 s old, as today | 28 / 37 |  |
| C2m lead 0.15 s (50 ms short) | 18 / 26 | vs C2: wrong free -1 [-7, +4]; false occupied +2 [+0, +5] |
| C2c lead 0.16 s = the product bound (clamped) | 18 / 26 | vs C2: wrong free -1 [-4, +2]; false occupied +2 [+0, +5] |
| C2 lead 0.20 s (exact; above the bound) | 19 / 24 | vs L2: wrong free -9 [-19, +1]; false occupied -13 [-24, -3] |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 21 / 26 | vs C2: wrong free +2 [-2, +6]; false occupied +2 [+0, +5] |

**zone entry and exit, scored condition, P >= 0.3** (frames of 0.1 s, + = late; in brackets early / on time / late; episodes never read occupied)

| variant | episodes | entries: mean | exits: mean | never read |
|---|---|---|---|---|
| V0 zero delay | 5 | +0.00 (0 / 3 / 0) | +1.50 (0 / 1 / 1) | 1 |
| L1 0.1 s old, as today | 5 | +1.00 (0 / 0 / 3) | +2.00 (0 / 0 / 2) | 1 |
| C1m lead 0.05 s (50 ms short) | 5 | +0.33 (0 / 2 / 1) | +2.00 (0 / 0 / 2) | 1 |
| **C1 lead 0.10 s (exact)** | 5 | +0.00 (0 / 3 / 0) | +1.50 (0 / 1 / 1) | 1 |
| C1p lead 0.15 s (50 ms long) | 5 | -0.67 (2 / 1 / 0) | +1.00 (1 / 0 / 1) | 1 |
| L2 0.2 s old, as today | 5 | +2.00 (0 / 0 / 3) | +2.50 (0 / 0 / 2) | 1 |
| C2m lead 0.15 s (50 ms short) | 5 | +0.33 (0 / 2 / 1) | +1.50 (0 / 1 / 1) | 1 |
| C2c lead 0.16 s = the product bound (clamped) | 5 | +0.33 (0 / 2 / 1) | +1.50 (0 / 1 / 1) | 1 |
| C2 lead 0.20 s (exact; above the bound) | 5 | -0.33 (1 / 2 / 0) | +1.50 (0 / 1 / 1) | 1 |
| C2p lead 0.25 s (50 ms long, clamps to C2c) | 5 | -0.67 (2 / 1 / 0) | +1.00 (1 / 0 / 1) | 1 |

*car coming from BEHIND (faster than the ego by > 0.5 m/s at entry)*: V0: entry n/a, exit n/a; L1: entry n/a, exit n/a; C1: entry n/a, exit n/a; L2: entry n/a, exit n/a; C2c: entry n/a, exit n/a; C2: entry n/a, exit n/a

*car the ego overtakes (slower by > 0.5 m/s at entry)*: V0: entry +0.00 (0 / 3 / 0), exit +1.50 (0 / 1 / 1); L1: entry +1.00 (0 / 0 / 3), exit +2.00 (0 / 0 / 2); C1: entry +0.00 (0 / 3 / 0), exit +1.50 (0 / 1 / 1); L2: entry +2.00 (0 / 0 / 3), exit +2.50 (0 / 0 / 2); C2c: entry +0.33 (0 / 2 / 1), exit +1.50 (0 / 1 / 1); C2: entry -0.33 (1 / 2 / 0), exit +1.50 (0 / 1 / 1)

**small classes by distinct object (ground-truth uuid), scored condition, P >= 0.3**: object-frames in the zone / of them read free / distinct objects / objects read free in at least one frame

| class | variant | object-frames | read free | objects | objects read free at least once |
|---|---|---|---|---|---|
| rider | V0 | 0 | 0 | 0 | 0 |
| rider | L1 | 0 | 0 | 0 | 0 |
| rider | C1 | 0 | 0 | 0 | 0 |
| rider | L2 | 0 | 0 | 0 | 0 |
| rider | C2c | 0 | 0 | 0 | 0 |
| rider | C2 | 0 | 0 | 0 | 0 |
| two_wheeler | V0 | 0 | 0 | 0 | 0 |
| two_wheeler | L1 | 0 | 0 | 0 | 0 |
| two_wheeler | C1 | 0 | 0 | 0 | 0 |
| two_wheeler | L2 | 0 | 0 | 0 | 0 |
| two_wheeler | C2c | 0 | 0 | 0 | 0 |
| two_wheeler | C2 | 0 | 0 | 0 | 0 |
| pedestrian | V0 | 0 | 0 | 0 | 0 |
| pedestrian | L1 | 0 | 0 | 0 | 0 |
| pedestrian | C1 | 0 | 0 | 0 | 0 |
| pedestrian | L2 | 0 | 0 | 0 | 0 |
| pedestrian | C2c | 0 | 0 | 0 | 0 |
| pedestrian | C2 | 0 | 0 | 0 | 0 |

