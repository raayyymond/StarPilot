# R4d acceptance (design 10.1 rev 4.3): library before R4d (baseline) against the library at the R4d commits

Rows with a PASS / FAIL on either side; tag and bar first, then the baseline and the new value. Run ids of the failing cases are inside the value cells.

| row | bar | before R4d | after R4d | change |
|---|---|---|---|---|
| clean: runs done | [D] 120 + 20 nodm | PASS: 120 + 20 | PASS: 120 + 20 |  |
| clean: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |  |
| clean: moved events | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| clean: disturbances (S1 openings) | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| clean: range back to zero once above | [D] 0 | FAIL: 2 ['clean-111'] | FAIL: 2 ['clean-111'] |  |
| clean: turnsApplied = 0 in every run | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| clean: seconds with reason sourcesDisagree (summed) | [M] <= the library before R4d + 10 % | PASS: 10.0 s against baseline 10.0 s (140 baseline runs) | FAIL: 20.0 s against baseline 10.0 s (140 baseline runs) | REGRESSED |
| every run calibrated within 10 min (stop-and-go included) | [R] all | PASS: 140/140 (never: []) | PASS: 140/140 (never: []) |  |
| sigma coverage roll, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 84/100/100 %, rms 0.66 (n=120) | PASS: 84/100/100 %, rms 0.66 (n=120) |  |
| sigma coverage pitch, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 88/100/100 %, rms 0.55 (n=120) | PASS: 88/100/100 %, rms 0.55 (n=120) |  |
| sigma coverage yaw, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 94/100/100 %, rms 0.53 (n=120) | PASS: 94/100/100 %, rms 0.53 (n=120) |  |
| sigma coverage roll, end | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 81/100/100 %, rms 0.75 (n=120) | PASS: 81/100/100 %, rms 0.74 (n=120) |  |
| sigma coverage pitch, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 96/100/100 %, rms 0.40 (n=120) | PASS: 97/100/100 %, rms 0.40 (n=120) |  |
| sigma coverage yaw, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 98/100/100 %, rms 0.45 (n=120) | PASS: 98/100/100 %, rms 0.46 (n=120) |  |
| sigma coverage roll, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 86/100/100 %, rms 0.65 (n=87) | PASS: 86/100/100 %, rms 0.65 (n=85) |  |
| sigma coverage pitch, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 80/100/100 %, rms 0.73 (n=87) | PASS: 84/100/100 %, rms 0.70 (n=85) |  |
| sigma coverage yaw, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 91/100/100 %, rms 0.57 (n=87) | PASS: 91/100/100 %, rms 0.58 (n=85) |  |
| sigma coverage roll, at the end, 3+ lane pairs | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 81/100/100 %, rms 0.74 (n=100) | PASS: 81/100/100 %, rms 0.74 (n=100) |  |
| sigma coverage pitch, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 100/100/100 %, rms 0.27 (n=100) | PASS: 100/100/100 %, rms 0.27 (n=100) |  |
| sigma coverage yaw, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 99/100/100 %, rms 0.41 (n=100) | PASS: 99/100/100 %, rms 0.41 (n=100) |  |
| time to calibrated, town | [M] median <= 90 s | PASS: median 38.2 / p90 46.4 / max 68.2 (n=40), never 0 | PASS: median 38.7 / p90 48.3 / max 68.2 (n=40), never 0 |  |
| time to calibrated, town (nodm) | [M] median <= 90 s | PASS: median 37.2 / p90 45.5 / max 48.2 (n=10), never 0 | PASS: median 37.2 / p90 45.5 / max 48.2 (n=10), never 0 |  |
| time to calibrated, straight | [M] median <= 90 s | PASS: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0 | PASS: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0 |  |
| time to calibrated, straight (nodm) | [M] median <= 90 s | PASS: median 85.7 / p90 104.4 / max 106.2 (n=10), never 0 | PASS: median 85.7 / p90 104.4 / max 106.2 (n=10), never 0 |  |
| time to calibrated, motorway | [M] median <= 240 s | PASS: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0 | PASS: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0 |  |
| time to calibrated, stopgo | [M] median <= 120 s | PASS: median 57.7 / p90 75.4 / max 77.2 (n=10), never 0 | PASS: median 57.7 / p90 75.4 / max 77.2 (n=10), never 0 |  |
| range against the bar: q <= 1.0 (per run and camera) | [D] >= 60 % | PASS: 84.6 % of 240 (run, camera) pairs | PASS: 84.6 % of 240 (run, camera) pairs |  |
| range against the bar: q <= 2.0 | [D] >= 90 % | PASS: 97.9 % | PASS: 97.9 % |  |
| range against the bar: runs with q > 3.0 / > 4.0 | [D] <= 2 / <= 1 of 140 (a rate) | PASS: 1 ['clean-056'] / 1 ['clean-056'] | PASS: 1 ['clean-056'] / 1 ['clean-056'] |  |
| range against the bar: every run with q > 3.0 has a drawn true height under 0.63 m | [D] all | PASS: 1/1 explained; heights [('clean-056', 0.559)]; defects [] | PASS: 1/1 explained; heights [('clean-056', 0.559)]; defects [] |  |
| geometric rejections, front | [M] mean <= 15 % per camera (pooled over marked runs) | PASS: mean 2.3 %, p90 5.4 %, max 36.4 % | PASS: mean 2.4 %, p90 5.4 %, max 36.4 % |  |
| geometric rejections, rear | [M] mean <= 15 % per camera (pooled over marked runs) | PASS: mean 3.0 %, p90 8.6 %, max 36.4 % | PASS: mean 2.9 %, p90 7.0 %, max 36.4 % |  |
| front vs rear rejection gap | [M] median <= 5 points | PASS: median 0.7, max 33.3 | PASS: median 0.8, max 33.3 |  |
| 3 pair blocks, town | [M] median <= 150 s, p90 <= 240 s | PASS: median 93.6 / p90 155.8 / max 184.7 (n=40); 0 never | PASS: median 98.2 / p90 155.8 / max 184.7 (n=40); 0 never |  |
| 3 pair blocks, town (nodm) | [M] median <= 150 s, p90 <= 240 s | PASS: median 90.8 / p90 135.5 / max 181.4 (n=10); 0 never | PASS: median 90.8 / p90 136.9 / max 181.4 (n=10); 0 never |  |
| 3 pair blocks, straight | [M] median <= 90 s, p90 <= 180 s | PASS: median 57.7 / p90 134.8 / max 204.2 (n=30); 0 never | PASS: median 57.7 / p90 134.8 / max 204.2 (n=30); 0 never |  |
| 3 pair blocks, straight (nodm) | [M] median <= 90 s, p90 <= 180 s | FAIL: median 95.2 / p90 153.3 / max 204.2 (n=10); 0 never | FAIL: median 95.2 / p90 153.3 / max 204.2 (n=10); 0 never |  |
| 3 pair blocks, nodm against its twin | [D] [D] | FAILED (no case): no pairs [0 cases] | FAILED (no case): no pairs [0 cases] |  |
| B pitch / yaw rms error (while B drives the yaw) | [M] <= 0.6 deg | PASS: pitch 0.16, yaw 0.33 deg (100 runs) | PASS: pitch 0.16, yaw 0.33 deg (100 runs) |  |
| imu: simulated hours | [D] 50 h | PASS: 50.0 h in 300 runs | PASS: 50.0 h in 300 runs |  |
| imu: moved events | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| imu: largest tilt change (tiltMaxDeg) | [M] < 2.0 deg | PASS: 1.31 deg | PASS: 1.31 deg |  |
| imu: largest handling integral (handlingMaxDeg) | [D] < 2.5 deg | FAIL: 2.87 deg | FAIL: 2.87 deg |  |
| imu: disturbances (S1 openings) | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| imu: largest S1 window sum | [M] < 0.5 deg | PASS: 0.24 deg | PASS: 0.24 deg |  |
| imu: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |  |
| imu: turnsApplied = 0 in all 300 | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |  |
| imu: restTurnMax | [M] < 0.7 | PASS: 0.00 (0 where S2 is not built) | PASS: 0.00 (0 where S2 is not built) |  |
| m1: runs done | [D] 6 x 20 | PASS: 120 | PASS: 120 |  |
| m1 (a) untouched, car standing at the link-up: false moved | [D] 0 | PASS: 0 of 20 [] []; no m1ReadingDeg [20 cases] | PASS: 0 of 20 [] []; readings 0.07-0.29 deg [20 cases] |  |
| m1 (b) untouched, link returns while moving: false moved | [D] 0 | PASS: 0 of 20 [] []; no m1ReadingDeg [20 cases] | PASS: 0 of 20 [] []; readings 0.08-0.24 deg [20 cases] |  |
| m1 (c) re-seated, true tilt 0.5-0.6 deg: false moved | [D] 0 | PASS: 0 of 20 [] []; no m1ReadingDeg [20 cases] | PASS: 0 of 20 [] []; readings 0.17-0.86 deg [20 cases] |  |
| m1 (d) re-seated, true tilt 2.4-2.5 deg: M1 raised | [D] 20 / 20 | FAIL: 19/20 raised; missed ['m1-d-111']; no m1ReadingDeg [20 cases] | FAIL: 19/20 raised; missed ['m1-d-111']; readings 2.02-2.83 deg [20 cases] |  |
| m1: range 0 from the link-up until side and A1 are fresh | [D] 0 m in every run | PASS: worst 0.00 m; 0 runs above 0 [] [120 cases] | PASS: worst 0.00 m; 0 runs above 0 [] [120 cases] |  |
| removal: runs done | [D] 80 | PASS: 80 | PASS: 80 |  |
| removal unplug: M1 for every re-seat of 2.4-4.0 deg of tilt | [D] all (20) | PASS: 20/20 caught; missed [] [20 cases] | PASS: 20/20 caught; missed [] [20 cases] |  |
| removal unplug: no event for 0-0.6 deg of tilt | [D] none (10) | PASS: 0 of 10 [] [10 cases] | PASS: 0 of 10 [] [10 cases] |  |
| removal slide, yaw-only 4 deg: zero moved, range 0 until fresh | [D] all (10) | PASS: 10/10; wrong [] [10 cases] | PASS: 10/10; wrong [] [10 cases] |  |
| removal slide with a tilt of 2.4-4.0 deg: M1 | [D] 10 / 10 | PASS: 10/10; missed [] [10 cases] | PASS: 10/10; missed [] [10 cases] |  |
| removal cable_in: M3 during the handling | [M] 20 / 20 | PASS: 20/20; missed [] [20 cases] | PASS: 20/20; missed [] [20 cases] |  |
| removal cable_in: exactly ONE moved event per handling | [D] all | PASS: 20/20; others [] [20 cases] | PASS: 20/20; others [] [20 cases] |  |
| every counted link-up (unplug, slide) and every handling: range 0 until side and A1 are fresh | [D] 0 m | PASS: worst 0.00 m; 0 runs above 0 [] | PASS: worst 0.00 m; 0 runs above 0 [] |  |
| error <= 3 sigma on every axis afterwards (every sample with range > 0) | [M] <= 3 (80 / 80) | PASS: worst 2.04; 0 runs above []; 80 runs with range | PASS: worst 2.04; 0 runs above []; 80 runs with range |  |
| removal: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |  |
| redo: resets cleanly (no moved event, flag shown, range 0, progress fresh, calibrated again, flag cleared) | [M] every run | PASS: moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 | PASS: moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 |  |
| gentle: runs done | [D] 20 fast + 20 slow | PASS: 20 + 20 | PASS: 20 + 20 |  |
| gentle: moved events | [D] 0 | PASS: 0 [] [] | PASS: 0 [] [] |  |
| gentle: status calibrated throughout | [D] all | PASS: 0 runs with another status [] | PASS: 0 runs with another status [] |  |
| gentle: range never zero | [D] all | PASS: 0 runs [] | PASS: 0 runs [] |  |
| gentle fast: S1 opens during the re-seat | [M] 20 / 20 | PASS: 20/20; missed [] | PASS: 20/20; missed [] |  |
| gentle fast: phi within 0.3 deg of the true rotation angle | [M] all that opened | PASS: 20/20; off [] | PASS: 20/20; off [] |  |
| gentle fast: error <= 3 sigma on every axis at every later sample | [D] all | PASS: 0 runs beyond []; worst 2.35 | PASS: 0 runs beyond []; worst 2.35 |  |
| gentle slow: yaw error never above (before + shift + 0.3 deg) | [D] all | PASS: 20/20; above [] | PASS: 20/20; above [] |  |
| gentle slow: yaw error back within 1.0 deg of its value before the shift within 400 s | [M] all (lane lines present) | FAIL: 19/20; median 167.8 / p90 290.2 / max 367.6 (n=19); late [('gentle-slow-020', None)] | PASS: 20/20; median 105.9 / p90 167.7 / max 177.2 (n=20); late [] | FIXED |
| creep: runs done | [D] 20 | PASS: 20 | PASS: 20 |  |
| creep: moved events | [D] 0 | PASS: 0 [] [20 cases] | PASS: 0 [] [20 cases] |  |
| creep: status calibrated throughout | [D] all | PASS: 0 runs with another status [] [20 cases] | PASS: 0 runs with another status [] [20 cases] |  |
| creep, lane lines and 3 deg or more: yaw back within 1.0 deg of its value before, within 60 s of the end in at least 9 of 12 | [M] >= 9 / 12 | FAIL: 3/12; median 86.8 / p90 268.1 / max 307.3 (n=12); later ['creep-006', 'creep-004', 'creep-005', 'creep-007', 'creep-009', 'creep-008', 'creep-012', 'creep-010'] | PASS: 9/12; median 48.2 / p90 95.2 / max 133.3 (n=12); later ['creep-006', 'creep-004', 'creep-009'] [12 cases] | FIXED |
| creep, the same, within 240 s in all | [M] all (12 / 12) | FAIL: 9/12; never or late [('creep-006', 244.2), ('creep-004', 307.3), ('creep-009', 270.8)] [12 cases] | PASS: 12/12; never or late [] [12 cases] | FIXED |
| wash: runs done | [D] 36 | PASS: 36 | PASS: 36 |  |
| wash, pushes of 1.0 deg: zero moved | [D] 0 | PASS: 0 of 12 [] [12 cases] | PASS: 0 of 12 [] [12 cases] |  |
| wash, pushes of 5.0 deg: moved (M3) | [D] all (12) | PASS: 12/12; none in [] [12 cases] | PASS: 12/12; none in [] [12 cases] |  |
| wash, pushes of 5.0 deg: mountEvents rises by exactly 1 per wash | [D] all | PASS: 12/12; others [] [12 cases] | PASS: 12/12; others [] [12 cases] |  |
| wash: in every run with an event the range is 0 from the event until side and A1 are fresh | [D] 0 m | PASS: 12/12; above 0 in [] [12 cases] | PASS: 12/12; above 0 in [] [12 cases] |  |
| wash: error within 3 sigma on every axis from 60 s after the wash's end | [D] all | PASS: 36/36; beyond []; worst 2.78 [36 cases] | PASS: 36/36; beyond []; worst 2.76 [36 cases] |  |
| wash: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |  |
| people: runs done | [D] 20 | PASS: 20 | PASS: 20 |  |
| people: zero moved in all 20 | [D] 0 | PASS: 0 [] [20 cases] | PASS: 0 [] [20 cases] |  |
| people untouched: turnsApplied = 0 | [D] 0 | PASS: 0 of 10 [] [10 cases] | PASS: 0 of 10 [] [10 cases] |  |
| people untouched: disturbances = 0 | [D] 0 | PASS: 0 of 10 [] [10 cases] | PASS: 0 of 10 [] [10 cases] |  |
| people untouched: restTurnMax under 0.7 | [M] < 0.7 | PASS: 0.00 (0 where S2 is not built) [10 cases] | PASS: 0.00 (0 where S2 is not built) [10 cases] |  |
| signerr: runs done | [D] 30 + 10 form-1-alone | PASS: 30 + 10 | PASS: 30 + 10 |  |
| signerr: confirmed (all 40) | [D] 0 | PASS: 0 | PASS: 0 |  |
| signerr: sideContradicted within 120 s of first movement (the 30) | [M] all | FAIL: 29/30; delay median 21.2 / p90 24.7 / max 208.9 (n=30); late ['signerr-004'] | FAIL: 29/30; delay median 21.2 / p90 24.7 / max 208.9 (n=30); late ['signerr-004'] |  |
| signerr: range ever shown | (0 expected) | PASS: 0.00 m | PASS: 0.00 m |  |
| knock: runs / knocks | [D] 20 / 40 | PASS: 20 / 40 | PASS: 20 / 40 |  |
| knock: moved events | [D] 0 | PASS: 0 | PASS: 0 |  |
| knock: tilt applied within 5.0 s | [R] all | PASS: 40/40; median 2.7 / p90 3.2 / max 4.7 (n=40); never 0 | PASS: 40/40; median 2.7 / p90 3.2 / max 4.7 (n=40); never 0 |  |
| knock: error <= 3 sigma on every axis from 0.75 s after the knock, outside an open ring disagreement | [D] <= 3 | PASS: 0/40 knocks beyond []; worst median 1.2 / p90 2.0 / max 2.2 (n=40) [40 cases] | PASS: 0/40 knocks beyond []; worst median 1.2 / p90 2.0 / max 2.6 (n=40) [40 cases] |  |
| knock: with the pending change at zero and no disagreement open, range never more than 0.5 m below the range before (tilt <= 2.0 deg) | [R] all | FAIL: 1/40 knocks lower [('knock-019', 200.0, 8.0, 7.0)]; drop median 0.5 / p90 0.5 / max 1.0 (n=40); range before median 8.0 m [40 cases] | FAIL: 11/40 knocks lower [('knock-003', 237.5, 8.0, 7.04), ('knock-006', 223.0, 8.0, 6.51), ('knock-005', 377.5, 8.0, 6.56), ('knock-007', 485.0, 7.0, 3.54), ('knock-008', 412.0, 7.5, 6.3), ('knock-011', 20 |  |
| knock: during an open ring disagreement the range is not below rule (2) of 2.2 for the knock's yaw, less 0.5 m | [D] all | FAIL: 2/7 knocks with a disagreement; below [('knock-005', 377.5, 6.5, 7.5), ('knock-008', 412.0, 6.0, 7.0), ('knock-011', 200.0, 6.5, 7.36), ('knock-014', 389.5, 7.0 | FAIL: 5/19 knocks with a disagreement; below [('knock-003', 237.5, 6.0, 7.5), ('knock-004', 456.0, 6.5, 7.442), ('knock-006', 223.0, 6.0, 6.8580000000000005), ('knock-005', 377.5, 6.0, 7.5), ('knock-007', 4 |  |
| knock: B had 3 pairs: pitch sigma at the first output with the pending change at zero after the application | [D] <= 0.53 deg | FAIL: 1 knocks above [('knock-013', 373.5, 0.569)]; 40 knocks had 3 pairs [40 cases] | FAIL: 1 knocks above [('knock-000', 348.5, 0.536)]; 40 knocks had 3 pairs [40 cases] |  |
| knock: B had 3 pairs: pitch sigma never above hypot(0.5, pending) at any sample after the application (design: hypot(0.5, pending)) | [D] all | FAIL: 34 knocks above [('knock-000', 305.0, 0.013), ('knock-000', 348.5, 0.082), ('knock-002', 502.5, 0.029), ('knock-001', 240.5, 0.039)] [40 cases] | FAIL: 37 knocks above [('knock-000', 305.0, 0.011), ('knock-000', 348.5, 0.109), ('knock-002', 502.5, 0.03), ('knock-001', 240.5, 0.039)] [40 cases] |  |
| knock: an open ring disagreement ends by the time the ring replacement closes (+5 s) | [D] all | PASS: 0 knocks later [] [7 cases] | PASS: 0 knocks later [] [19 cases] |  |
| knock: ring replacement closed by count (the time is reported) | [R] all closed; expected median 60-90 s, max ~135 s | PASS: 40/40 closed; median 60.8 / p90 183.9 / max 317.7 (n=40) | PASS: 40/40 closed; median 55.8 / p90 137.4 / max 307.5 (n=40) |  |
| side: runs done | [D] 1000 | PASS: 1000 | PASS: 1000 |  |
| side: decided wrong | [D] 0 | PASS: 0 | PASS: 0 |  |
| side, straight pull-aways (>= 2 m/s^2 for >= 3.0 s, yaw rate under 10 deg/s in the first 2 s): within 5.0 s | [M] >= 99 % | PASS: 99.80 % of 504; lag median 2.9 / p90 3.2 / max 5.6 (n=504); late ['side-0314'] [504 cases] | PASS: 99.80 % of 504; lag median 2.9 / p90 3.2 / max 5.6 (n=504); late ['side-0314'] [504 cases] |  |
| side, straight pull-aways: within 6.0 s, all | [M] all | PASS: 504/504; late [] [504 cases] | PASS: 504/504; late [] [504 cases] |  |
| side, turning pull-aways (yaw rate 10 deg/s or more in the first 2 s): within 8.0 s, all | [M] all; their number is printed | PASS: 70/70; lag median 2.9 / p90 3.3 / max 5.7 (n=70); late [] [70 cases] | FAIL: 63/70; lag median 3.9 / p90 6.9 / max 22.6 (n=70); late ['side-0246', 'side-0300', 'side-0309', 'side-0378', 'side-0570', 'side-0636'] [70 cases] | REGRESSED |
| side: notMounted ever | [D] 0 | PASS: 0 | PASS: 0 |  |
| side: form 2 confirms 0 wrong | [D] 0 | PASS: 0 | PASS: 0 |  |
| side: form 2 confirms >= 93 % within 120 s | [M] >= 93 % | PASS: 96.2 % | PASS: 96.2 % |  |

Rows only in the new run: []
