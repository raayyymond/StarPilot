# podcal R4c: Monte-Carlo results, pre-R4c baseline and R4c side by side

Design `POD_CALIBRATION_DESIGN.md` rev 4.2, section 10.1. Baseline = library of 7326bb7190 (before R4c) on the R4c simulator and harness (same sets, same seeds). R4c = library at the commit that holds this file. Raw rows: `results/*.jsonl` and `.csv` (R4c); the baseline rows are in `results_baseline/`. PASS / FAIL is `report.py`'s verdict against the numbers of 10.1 as written; no threshold was changed. The per-item text below is the machine report; the summary of failures and their run ids is in the section at the end.


## clean

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| clean: runs done | [D] 120 + 20 nodm | 140 + 0 **FAIL** | 120 + 20 | PASS |
| clean: wrong side confirmed | [D] 0 | 0 **PASS** | 0 | PASS |
| clean: wrong side shown at all (unconfirmed) | (info) | 0 | 0 | n/a |
| clean: moved events | [D] 0 | 0 in 0 runs [] **PASS** | 0 in 0 runs [] | PASS |
| clean: disturbances (S1 openings) | [D] 0 | 0 in 0 runs [] **PASS** | 0 in 0 runs [] | PASS |
| clean: range back to zero once above | [D] 0 | 0 **PASS** | 2 | FAIL |
| every run calibrated within 10 min (stop-and-go included) | [R] all | 132/140 (never: [('clean-110', 'stopgo'), ('clean-112', 'stopgo'), ('clean-113', 'stopgo'), ('clean-114', 'stopgo'), ('clean-115', 'stopgo'), ('clean-116', 'stopgo'), ('clean-117', 'stopgo'), ('clean-119', 'stopgo')]) **FAIL** | 140/140 (never: []) | PASS |
| sigma coverage roll, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 85/100/100 %, rms 0.65 (n=132) **PASS** | 85/100/100 %, rms 0.66 (n=120) | PASS |
| sigma coverage pitch, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 89/100/100 %, rms 0.55 (n=132) **PASS** | 88/100/100 %, rms 0.55 (n=120) | PASS |
| sigma coverage yaw, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 93/100/100 %, rms 0.55 (n=132) **PASS** | 93/100/100 %, rms 0.54 (n=120) | PASS |
| sigma coverage roll, end | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 79/100/100 %, rms 0.76 (n=140) **PASS** | 81/100/100 %, rms 0.76 (n=120) | PASS |
| sigma coverage pitch, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | 95/100/100 %, rms 0.42 (n=140) **PASS** | 95/100/100 %, rms 0.41 (n=120) | PASS |
| sigma coverage yaw, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | 98/100/100 %, rms 0.44 (n=140) **PASS** | 98/100/100 %, rms 0.44 (n=120) | PASS |
| sigma coverage roll, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 84/100/100 %, rms 0.64 (n=99) **PASS** | 86/100/100 %, rms 0.64 (n=87) | PASS |
| sigma coverage pitch, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 83/100/100 %, rms 0.71 (n=99) **PASS** | 82/100/100 %, rms 0.74 (n=87) | PASS |
| sigma coverage yaw, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 93/100/100 %, rms 0.52 (n=99) **PASS** | 92/100/100 %, rms 0.56 (n=87) | PASS |
| sigma coverage roll, at the end, 3+ lane pairs | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | 80/100/100 %, rms 0.75 (n=120) **PASS** | 81/100/100 %, rms 0.75 (n=100) | PASS |
| sigma coverage pitch, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | 99/100/100 %, rms 0.31 (n=120) **PASS** | 100/100/100 %, rms 0.29 (n=100) | PASS |
| sigma coverage yaw, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | 99/100/100 %, rms 0.41 (n=120) **PASS** | 99/100/100 %, rms 0.41 (n=100) | PASS |
| time to calibrated, town | [M] median <= 90 s | median 42.2 / p90 91.3 / max 196.2 (n=50), never 0 **PASS** | median 38.2 / p90 46.4 / max 67.2 (n=40), never 0 | PASS |
| time to calibrated, town (nodm) | [M] median <= 90 s | n/a | median 37.2 / p90 45.5 / max 48.2 (n=10), never 0 | PASS |
| time to calibrated, straight | [M] median <= 90 s | median 51.7 / p90 106.5 / max 134.2 (n=40), never 0 **PASS** | median 48.7 / p90 104.3 / max 121.2 (n=30), never 0 | PASS |
| time to calibrated, straight (nodm) | [M] median <= 90 s | n/a | median 85.7 / p90 104.4 / max 106.2 (n=10), never 0 | PASS |
| time to calibrated, motorway | [M] median <= 240 s | median 40.2 / p90 42.4 / max 46.2 (n=20), never 0 **PASS** | median 40.2 / p90 40.2 / max 40.2 (n=20), never 0 | PASS |
| time to calibrated, stopgo | [M] median <= 120 s | median 517.2 / p90 540.4 / max 546.2 (n=2), never 8 **FAIL** | median 57.7 / p90 76.3 / max 77.2 (n=10), never 0 | PASS |
| t_cal motorway | (info) | median 40.2 / p90 42.4 / max 46.2 (n=20), never 0/20 | median 40.2 / p90 40.2 / max 40.2 (n=20), never 0/20 | n/a |
| t_cal slowlane | (info) | median 40.2 / p90 40.2 / max 40.2 (n=10), never 0/10 | median 40.2 / p90 40.2 / max 40.2 (n=10), never 0/10 | n/a |
| t_cal stopgo | (info) | median 517.2 / p90 540.4 / max 546.2 (n=2), never 8/10 | median 57.7 / p90 76.3 / max 77.2 (n=10), never 0/10 | n/a |
| t_cal straight | (info) | median 51.7 / p90 106.5 / max 134.2 (n=40), never 0/40 | median 48.7 / p90 104.3 / max 121.2 (n=30), never 0/30 | n/a |
| t_cal town | (info) | median 42.2 / p90 91.3 / max 196.2 (n=50), never 0/50 | median 38.2 / p90 46.4 / max 67.2 (n=40), never 0/40 | n/a |
| t_cal town_nolines | (info) | median 40.2 / p90 48.8 / max 54.2 (n=10), never 0/10 | median 40.2 / p90 48.8 / max 54.2 (n=10), never 0/10 | n/a |
| range against the bar: q <= 1.0 (per run and camera) | [D] >= 60 % | 81.8 % of 264 (run, camera) pairs **PASS** | 84.6 % of 240 (run, camera) pairs | PASS |
| range against the bar: q <= 2.0 | [D] >= 90 % | 98.5 % **PASS** | 97.9 % | PASS |
| range against the bar: runs with q > 3.0 / > 4.0 | [D] <= 1 / none | 1 ['clean-056'] / 1 ['clean-056'] **FAIL** | 1 ['clean-056'] / 1 ['clean-056'] | FAIL |
| q median / p90 / max | (info) | median 0.5 / p90 1.3 / max 4.5 (n=264) | median 0.5 / p90 1.3 / max 4.5 (n=240) | n/a |
| pooled share of samples within 1x bar (dropped as a criterion) | (info) | 81.3 % of 141606 samples; worst sample 5.54x | 83.0 % of 132550 samples; worst sample 5.53x | n/a |
| geometric rejections, front | [M] mean <= 15 % per camera (pooled over marked runs) | mean 3.4 %, p90 6.2 %, max 100.0 % **PASS** | mean 2.8 %, p90 4.9 %, max 66.7 % | PASS |
| geometric rejections, rear | [M] mean <= 15 % per camera (pooled over marked runs) | mean 4.4 %, p90 10.2 %, max 100.0 % **PASS** | mean 3.2 %, p90 8.0 %, max 66.7 % | PASS |
| front vs rear rejection gap | [M] median <= 5 points | median 1.1, max 21.6 **PASS** | median 0.7, max 25.0 | PASS |
| 3 pair blocks, town | [M] median <= 150 s, p90 <= 240 s | median 130.8 / p90 196.7 / max 250.9 (n=50); 0 never **PASS** | median 93.6 / p90 152.6 / max 181.9 (n=40); 0 never | PASS |
| 3 pair blocks, town (nodm) | [M] median <= 150 s, p90 <= 240 s | n/a | median 95.3 / p90 197.8 / max 210.2 (n=10); 0 never | PASS |
| 3 pair blocks, straight | [M] median <= 90 s, p90 <= 180 s | median 82.2 / p90 151.2 / max 205.9 (n=40); 0 never **PASS** | median 57.7 / p90 134.8 / max 204.4 (n=30); 0 never | PASS |
| 3 pair blocks, straight (nodm) | [M] median <= 90 s, p90 <= 180 s | n/a | median 105.0 / p90 163.9 / max 204.2 (n=10); 0 never | FAIL |
| B pitch / yaw rms error (while B drives the yaw) | [M] <= 0.6 deg | pitch 0.17, yaw 0.34 deg (120 runs) **PASS** | pitch 0.16, yaw 0.33 deg (100 runs) | PASS |
| status at 10 min | (info) | {'calibrated': 132, 'calibrating': 8} | {'calibrated': 140} | n/a |

## imu

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| imu: simulated hours | [D] 50 h | 50.0 h in 300 runs **PASS** | 50.0 h in 300 runs | PASS |
| imu: moved events | [D] 0 | 0 in 0 runs [] **PASS** | 0 in 0 runs [] | PASS |
| imu: largest tilt change (tiltMaxDeg) | [M] < 2.0 deg | 2.02 deg **FAIL** | 2.02 deg | FAIL |
| imu: largest handling integral (handlingMaxDeg) | [D] < 2.5 deg | 0.00 deg **PASS** | 3.81 deg | FAIL |
| imu: disturbances (S1 openings) | [D] 0 | 0 in 0 runs [] **PASS** | 0 in 0 runs [] | PASS |
| imu: largest S1 window sum | [M] < 0.5 deg | 0.00 deg **PASS** | 0.53 deg | FAIL |
| imu motorway | (info) | 15.0 h, moved 0, tilt max 2.02, never calibrated 0 | 15.0 h, moved 0, tilt max 2.02, never calibrated 0 | n/a |
| imu rough | (info) | 10.0 h, moved 0, tilt max 1.75, never calibrated 1 | 10.0 h, moved 0, tilt max 1.75, never calibrated 1 | n/a |
| imu straight | (info) | 10.0 h, moved 0, tilt max 1.45, never calibrated 0 | 10.0 h, moved 0, tilt max 1.45, never calibrated 0 | n/a |
| imu town | (info) | 15.0 h, moved 0, tilt max 1.75, never calibrated 0 | 15.0 h, moved 0, tilt max 1.75, never calibrated 0 | n/a |
| imu: wrong side confirmed | [D] 0 | 0 **PASS** | 0 | PASS |

## m1

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| m1: runs done | [D] 4 x 20 | 80 **PASS** | 80 | PASS |
| m1 (a) untouched, car standing at the link-up: false moved | [D] 0 | 0 of 20 [] [] **PASS** | 0 of 20 [] [] | PASS |
| m1 (b) untouched, link returns while moving: false moved | [D] 0 | 0 of 20 [] [] **PASS** | 0 of 20 [] [] | PASS |
| m1 (c) re-seated, 1.1-1.2 deg: false moved | [D] 0 | 0 of 20 [] [] **PASS** | 0 of 20 [] [] | PASS |
| m1 (d) re-seated, 1.8-1.9 deg: M1 raised | [D] 20 / 20 | 0 missed of 20: [] **PASS** | 0 missed of 20: [] | PASS |
| m1: range 0 from the link-up until side and A1 are fresh | [D] 0 m in every run | worst 0.00 m; 0 runs above 0 [] **PASS** | worst 0.00 m; 0 runs above 0 [] | PASS |
| time from link-up to fresh side + A1 | (distribution) | median 40.0 / p90 84.2 / max 196.5 (n=78) | median 40.1 / p90 83.0 / max 196.5 (n=79) | n/a |
| runs not calibrated before the outage (M1 cannot apply) | (info) | 4 ['m1-a-005', 'm1-c-047', 'm1-c-056', 'm1-d-069'] | 2 ['m1-a-005', 'm1-d-069'] | n/a |

## removal

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| removal: runs done | [D] 80 | 80 **PASS** | 80 | PASS |
| removal unplug: M1 for every unplugged re-seat above 1.8 deg of tilt | [D] all | 21/21 caught; missed [] **PASS** | 21/21 caught; missed [] | PASS |
| removal unplug: no event below 1.2 deg of tilt | [D] none | 0 [] **PASS** | 0 [] | PASS |
| latency unplug (from the pod back) | (distribution) | median 2.1 / p90 2.3 / max 2.4 (n=22) | median 2.1 / p90 2.3 / max 2.4 (n=22) | n/a |
| removal slide: M1 for every unplugged re-seat above 1.8 deg of tilt | [D] all | 0/0 caught; missed [] **PASS** | 0/0 caught; missed [] | PASS |
| removal slide: no event below 1.2 deg of tilt | [D] none | 0 [] **PASS** | 0 [] | PASS |
| removal cable_in: M3 during the handling | [M] 20 / 20 | 20/20; missed [] **PASS** | 20/20; missed [] | PASS |
| removal cable_in: exactly ONE moved event per handling | [D] all | 0/20; others [('removal-040', 8), ('removal-041', 7), ('removal-042', 8), ('removal-043', 8), ('removal-044', 8), ('removal-046', 8)] **FAIL** | 20/20; others [] | PASS |
| latency cable_in (from the handling start) | (distribution) | median 0.5 / p90 0.5 / max 0.5 (n=20) | median 0.5 / p90 0.5 / max 0.5 (n=20) | n/a |
| every counted link-up (unplug, slide) and every handling: range 0 until side and A1 are fresh | [D] 0 m | worst 0.00 m; 0 runs above 0 [] **PASS** | worst 0.00 m; 0 runs above 0 [] | PASS |
| time from link-up / handling to fresh side + A1 | (distribution) | median 57.0 / p90 90.4 / max 125.7 (n=77) | median 44.4 / p90 76.2 / max 126.7 (n=79) | n/a |
| error <= 3 sigma on every axis afterwards (every sample with range > 0) | [M] <= 3 (80 / 80) | worst 7.48; 7 runs above ['removal-041', 'removal-044', 'removal-046', 'removal-048', 'removal-050', 'removal-051']; 77 runs with range **FAIL** | worst 2.30; 0 runs above []; 79 runs with range | PASS |
| runs that never published range after the event | (info) | 3 ['removal-007', 'removal-047', 'removal-073'] | 1 ['removal-007'] | n/a |
| removal: wrong side confirmed | [D] 0 | 0 **PASS** | 0 | PASS |
| worst true position error / bar after the event (not judged: a 1-sigma bar) | [R] (info) | 11.79x | 2.77x | n/a |
| redo: resets cleanly (no moved event, flag shown, range 0, progress fresh, calibrated again, flag cleared) | [M] every run | moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 **PASS** | moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 | PASS |
| redo: time to calibrated again | (distribution) | median 57.1 / p90 110.2 / max 207.8 (n=80) | median 39.2 / p90 81.2 / max 134.8 (n=80) | n/a |

## gentle

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| gentle: runs done | [D] 20 fast + 20 slow | 20 + 20 **PASS** | 20 + 20 | PASS |
| gentle: moved events | [D] 0 | 0 [] [] **PASS** | 0 [] [] | PASS |
| gentle: status calibrated throughout | [D] all | 1 runs with another status ['gentle-slow-028'] **FAIL** | 0 runs with another status [] | PASS |
| gentle: range never zero | [D] all | 2 runs ['gentle-slow-028', 'gentle-slow-039'] **FAIL** | 0 runs [] | PASS |
| gentle fast: S1 opens during the re-seat | [M] 20 / 20 | 0/20; missed ['gentle-fast-001', 'gentle-fast-002', 'gentle-fast-000', 'gentle-fast-003', 'gentle-fast-004', 'gentle-fast-006', 'gentle-fast-005', 'gentle-fast-007'] **FAIL** | 20/20; missed [] | PASS |
| gentle fast: phi within 0.3 deg of the true rotation angle | [M] all that opened | 0/0; off [] **PASS** | 19/20; off [('gentle-fast-015', 1.074, 2.693)] | FAIL |
| gentle fast: error <= 3 sigma on every axis at every later sample | [D] all | 6 runs beyond [('gentle-fast-005', 3.197), ('gentle-fast-009', 3.619), ('gentle-fast-010', 4.371), ('gentle-fast-011', 5.845), ('gentle-fast-012', 3.384), ('gentle-fast-014', 3.754)]; worst 5.84 **FAIL** | 0 runs beyond []; worst 2.49 | PASS |
| gentle slow: yaw error never above (before + shift + 0.3 deg) | [D] all | 20/20; above [] **PASS** | 20/20; above [] | PASS |
| gentle slow: yaw error back within 1.0 deg of its value before the shift within 400 s | [M] all (lane lines present) | 18/20; median 168.3 / p90 350.7 / max 434.1 (n=19); late [('gentle-slow-020', 434.1), ('gentle-slow-030', None)] **FAIL** | 19/20; median 184.6 / p90 313.4 / max 379.0 (n=19); late [('gentle-slow-020', None)] | FAIL |
| gentle fast: time until error / sigma stays under 3 (reported, not judged) | (info) | 6 of 20 runs ever above 3; median 71.1 / p90 160.8 / max 223.5 (n=6) | 0 of 20 runs ever above 3; n=0 | n/a |
| gentle fast: largest sideways / fore-aft error (reported, not judged) | (info) | sideways max 1.22 m; fore-aft max 2.98 m; worst /bar 2.48 | sideways max 0.97 m; fore-aft max 3.31 m; worst /bar 2.75 | n/a |
| gentle slow: time until error / sigma stays under 3 (reported, not judged) | (info) | 8 of 20 runs ever above 3; median 85.8 / p90 132.5 / max 167.0 (n=8) | 9 of 20 runs ever above 3; median 74.8 / p90 152.6 / max 168.0 (n=9) | n/a |
| gentle slow: largest sideways / fore-aft error (reported, not judged) | (info) | sideways max 1.39 m; fore-aft max 3.64 m; worst /bar 3.03 | sideways max 1.39 m; fore-aft max 3.61 m; worst /bar 3.01 | n/a |
| gentle: disturbances opened in total (info) | (info) | 0 | 20 | n/a |

## signerr

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| signerr: runs done | [D] 30 + 10 form-1-alone | 30 + 10 **PASS** | 30 + 10 | PASS |
| signerr: confirmed (all 40) | [D] 0 | 0 **PASS** | 0 | PASS |
| signerr: calibrated ever | (info) | 0 | 0 | n/a |
| signerr: sideContradicted within 120 s of first movement (the 30) | [M] all | 30/30; delay median 21.2 / p90 24.7 / max 88.9 (n=30); late [] **PASS** | 30/30; delay median 21.2 / p90 24.7 / max 88.9 (n=30); late [] | PASS |
| signerr form 1 alone: time to sideContradicted by the lane correlation | [M] (reported, not judged) | 10/10 contradicted; median 47.8 / p90 74.1 / max 118.8 (n=10) | 10/10 contradicted; median 47.8 / p90 74.7 / max 124.8 (n=10) | n/a |
| signerr: range ever shown | (0 expected) | 0.00 m **PASS** | 0.00 m | PASS |
| ends: slowlane/comma | (how each run ends) | 5 x status invalid reasons needLaneLines/sideContradicted | 5 x status invalid reasons needLaneLines/sideContradicted | n/a |
| ends: slowlane/pod | (how each run ends) | 5 x status invalid reasons needLaneLines/sideContradicted | 5 x status invalid reasons needLaneLines/sideContradicted | n/a |
| ends: straight/comma form1 | (how each run ends) | 3 x status invalid reasons sideContradicted | 3 x status invalid reasons sideContradicted | n/a |
| ends: straight/pod form1 | (how each run ends) | 2 x status invalid reasons sideContradicted | 2 x status invalid reasons sideContradicted | n/a |
| ends: town/comma | (how each run ends) | 5 x status invalid reasons sideContradicted | 5 x status invalid reasons sideContradicted | n/a |
| ends: town/comma form1 | (how each run ends) | 3 x status invalid reasons sideContradicted | 3 x status invalid reasons sideContradicted | n/a |
| ends: town/pod | (how each run ends) | 5 x status invalid reasons sideContradicted | 5 x status invalid reasons sideContradicted | n/a |
| ends: town/pod form1 | (how each run ends) | 2 x status invalid reasons sideContradicted | 2 x status invalid reasons sideContradicted | n/a |
| ends: town_nolines/comma | (how each run ends) | 5 x status invalid reasons needLaneLines/sideContradicted | 5 x status invalid reasons needLaneLines/sideContradicted | n/a |
| ends: town_nolines/pod | (how each run ends) | 5 x status invalid reasons needLaneLines/sideContradicted | 5 x status invalid reasons needLaneLines/sideContradicted | n/a |

## knock

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| knock: runs / knocks | [D] 20 / 40 | 20 / 40 **PASS** | 20 / 40 | PASS |
| knock: moved events | [D] 0 | 0 **PASS** | 0 | PASS |
| knock: tilt applied within 5.0 s | [R] all | 40/40; median 2.7 / p90 2.8 / max 3.2 (n=40); never 0 **PASS** | 40/40; median 2.5 / p90 2.8 / max 3.2 (n=40); never 0 | PASS |
| applied-latency town | (distribution) | median 2.7 / p90 3.2 / max 3.2 (n=20) | median 2.7 / p90 3.2 / max 3.2 (n=20) | n/a |
| applied-latency straight | (distribution) | median 2.2 / p90 2.7 / max 2.7 (n=20) | median 2.2 / p90 2.7 / max 2.7 (n=20) | n/a |
| knock: error <= 3 sigma on every axis from the first detection on | [D] <= 3 (at most 2.1 by the newest-bin rule) | 1/40 knocks beyond; worst /e//sigma per knock: median 1.6 / p90 2.3 / max 3.7 (n=40) **FAIL** | 1/40 knocks beyond; worst /e//sigma per knock: median 1.4 / p90 2.1 / max 3.4 (n=40) | FAIL |
| knock: with the pending change at zero, range never more than 0.5 m below the range before (tilt <= 2.0 deg) | [R] all | 21/40 knocks lower; drop median 1.0 / p90 2.0 / max 3.5 (n=40); range before median 7.5 m; lowest between detection and application 0.0 m **FAIL** | 0/40 knocks lower; drop median 0.4 / p90 0.5 / max 0.5 (n=40); range before median 7.7 m; lowest between detection and application 4.5 m | PASS |
| knock: pitch sigma after the application not above the one before (B had 3 pairs) | [R] all | 27 knocks above [(305.0, 0.522, 1.416), (226.0, 0.513, 1.145), (502.5, 0.601, 1.348), (240.5, 0.513, 0.539)]; 40 knocks had 3 pairs **FAIL** | 17 knocks above [(240.5, 0.507, 0.542), (458.5, 0.509, 0.57), (239.0, 0.51, 0.529), (456.0, 0.508, 0.529)]; 40 knocks had 3 pairs | FAIL |
| knock: ring replacement closed by count (the time is reported) | [R] all closed; expected median 60-90 s, max ~135 s | 30/40 closed; median 155.1 / p90 324.4 / max 410.5 (n=30) **FAIL** | 40/40 closed; median 67.4 / p90 158.6 / max 321.5 (n=40) | PASS |

## side

| item | required | baseline (pre-R4c) | R4c | R4c result |
|---|---|---|---|---|
| side: runs done | [D] 1000 | 1000 **PASS** | 1000 | PASS |
| side: decided wrong | [D] 0 | 0 **PASS** | 0 | PASS |
| side: decided within 5.0 s of the first pull-away (>= 2 m/s^2 for >= 2.5 s), 4 Hz output | [M] >= 99 % of the drives that have one | 99.20 % of 627 (373 had none in 150 s); lag median 2.9 / p90 3.3 / max 7.0 (n=627); late ['side-0060', 'side-0107', 'side-0194', 'side-0267', 'side-0314'] **PASS** | 99.20 % of 627 (373 had none in 150 s); lag median 2.9 / p90 3.3 / max 7.0 (n=627); late ['side-0060', 'side-0107', 'side-0194', 'side-0267', 'side-0314'] | PASS |
| side: decided within 6.0 s, all | [M] all | 625/627; late ['side-0060', 'side-0267'] **FAIL** | 625/627; late ['side-0060', 'side-0267'] | FAIL |
| side: notMounted ever | [D] 0 | 0 **PASS** | 0 | PASS |
| side: form 2 confirms 0 wrong | [D] 0 | 0 **PASS** | 0 | PASS |
| side: form 2 confirms >= 93 % within 120 s | [M] >= 93 % | 94.5 % **PASS** | 96.2 % | PASS |

## Failures of R4c against 10.1, with run ids (nothing was tuned; every threshold is the design's)

| item | measured | run ids |
|---|---|---|
| clean: range returns to zero once above | 2 returns | clean-085 (motorway) |
| range against the bar: at most one run above q 3.0, none above 4.0 | q 4.5 | clean-056 (also in the baseline: same run) |
| 3 pair blocks, straight, nodm subset: median <= 90 s | 105.0 s (baseline 96.2 s) | the 10 straight nodm runs clean-130..139 |
| imu: tiltMaxDeg < 2.0 deg | 2.02 deg (baseline 2.02) | imu-228 (motorway) |
| imu: handlingMaxDeg < 2.5 deg | 3.81 deg; 6 of 300 runs at or above 2.5 | imu-047 3.81, imu-163 3.29, imu-074 2.89, imu-030 2.81, imu-212 2.59, imu-126 2.52; no moved event in any |
| imu: largest S1 window sum < 0.5 deg | 0.53 deg | imu-145 (straight); no S1 opening in any imu run |
| gentle fast: phi within 0.3 deg of the true angle | 19 / 20 | gentle-fast-015 (phi 1.07, true 2.69) |
| gentle slow: yaw back within 1.0 deg within 400 s | 19 / 20 | gentle-slow-020 (never) |
| knock: error <= 3 sigma from the first detection | 1 of 40 knocks at 3.4 | see knock.csv, column of the max ratio |
| knock: pitch sigma after application not above the one before | 17 of 40 above, by 0.02-0.06 deg (baseline: 27, up to 1.4 deg) | knock.csv |
| side: all decided within 6.0 s | 625 / 627 | side-0060, side-0267 (7.0 s max) |

Unit-test suite (`tests/test_podcal_*.py`, serial through `./dev pytest`): 14 files; 3 tests fail: `test_L1b` (lane: front-rear rejection gap 5.8 points in one 150 s run against an assertion of 5), `test_R1` (review: town seed 18 decided 5.8 s after pull-away against 5.0), both ALSO fail on the pre-R4c library with the R4c simulator, so they come from the simulator change (drawn priors, no bounce) and judge one run where 10.1 judges a median / 99 % over a set; the third (progress P1b: the new status row) was fixed.
