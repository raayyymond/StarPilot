# R4e acceptance (design 10.1 revision 4.4): R4e final | R4f

Every column is judged by the same `report.py` against the revision-4.4 number in the `bar` column; the cell reads `RESULT: measured value` with the ids of the failing runs inside. `n/a` is a row with no verdict (reported, or an input the older rows do not carry).

| row | bar | R4e final | R4f |
|---|---|---|---|
| clean: clean: runs done | [D] 120 + 20 nodm | PASS: 120 + 20 | PASS: 120 + 20 |
| clean: clean: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |
| clean: clean: wrong side shown at all (unconfirmed) | (info) | n/a: 0 | n/a: 0 |
| clean: clean: moved events | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |
| clean: clean: disturbances (S1 openings) | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |
| clean: clean: range back to zero once above | [D] 0 | PASS: 0 [] | PASS: 0 [] |
| clean: clean: once calibrated, the status never reads calibrating again (6.4 a) | [D] 0 runs | PASS: 0 runs [], 0.0 s | PASS: 0 runs [], 0.0 s |
| clean: clean: yellow (reason sourcesDisagree), summed over the runs, and runs with any | [M] <= 60 s in at most 5 runs | PASS: 0.0 s in 0 runs [] | PASS: 0.0 s in 0 runs [] |
| clean: every run calibrated within 10 min (stop-and-go included) | [R] all | PASS: 140/140 (never: []) | PASS: 140/140 (never: []) |
| clean: sigma coverage roll, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 84/100/100 %, rms 0.66 (n=120) | PASS: 84/100/100 %, rms 0.66 (n=120) |
| clean: sigma coverage pitch, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 88/100/100 %, rms 0.57 (n=120) | PASS: 88/100/100 %, rms 0.57 (n=120) |
| clean: sigma coverage yaw, 10 s after calibrated | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 94/100/100 %, rms 0.54 (n=120) | PASS: 94/100/100 %, rms 0.53 (n=120) |
| clean: sigma coverage roll, end | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 81/100/100 %, rms 0.74 (n=120) | PASS: 81/100/100 %, rms 0.74 (n=120) |
| clean: sigma coverage pitch, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 97/100/100 %, rms 0.40 (n=120) | PASS: 97/100/100 %, rms 0.40 (n=120) |
| clean: sigma coverage yaw, end | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 98/100/100 %, rms 0.46 (n=120) | PASS: 98/100/100 %, rms 0.46 (n=120) |
| clean: sigma coverage roll, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 86/100/100 %, rms 0.66 (n=84) | PASS: 86/100/100 %, rms 0.66 (n=84) |
| clean: sigma coverage pitch, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 82/100/100 %, rms 0.72 (n=84) | PASS: 82/100/100 %, rms 0.72 (n=84) |
| clean: sigma coverage yaw, while no lane pair exists (last calibrated sample) | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 92/100/100 %, rms 0.56 (n=84) | PASS: 92/100/100 %, rms 0.56 (n=84) |
| clean: sigma coverage roll, at the end, 3+ lane pairs | [D]+[M] within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1 | PASS: 81/100/100 %, rms 0.74 (n=100) | PASS: 81/100/100 %, rms 0.74 (n=100) |
| clean: sigma coverage pitch, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 100/100/100 %, rms 0.28 (n=100) | PASS: 100/100/100 %, rms 0.27 (n=100) |
| clean: sigma coverage yaw, at the end, 3+ lane pairs | [D]+[R] within 1/2/3 sigma >= 60/90/98 %, rms <= 1.1 (no lower bound here) | PASS: 99/100/100 %, rms 0.41 (n=100) | PASS: 99/100/100 %, rms 0.41 (n=100) |
| clean: time to calibrated, town | [M] median <= 90 s | PASS: median 37.2 / p90 46.4 / max 62.2 (n=40), never 0 | PASS: median 37.2 / p90 46.4 / max 62.2 (n=40), never 0 |
| clean: time to calibrated, town (nodm) | [M] (info; the nodm runs are judged in pairs) | n/a: median 37.2 / p90 45.5 / max 48.2 (n=10), never 0 | n/a: median 37.2 / p90 45.5 / max 48.2 (n=10), never 0 |
| clean: time to calibrated, straight | [M] median <= 90 s | PASS: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0 | PASS: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0 |
| clean: time to calibrated, straight (nodm) | [M] (info; the nodm runs are judged in pairs) | n/a: median 85.7 / p90 104.4 / max 106.2 (n=10), never 0 | n/a: median 85.7 / p90 104.4 / max 106.2 (n=10), never 0 |
| clean: time to calibrated, motorway | [M] median <= 240 s | PASS: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0 | PASS: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0 |
| clean: time to calibrated, stopgo | [M] median <= 120 s | PASS: median 56.2 / p90 60.8 / max 75.2 (n=10), never 0 | PASS: median 56.2 / p90 60.8 / max 75.2 (n=10), never 0 |
| clean: t_cal motorway | (info) | n/a: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0/20 | n/a: median 40.2 / p90 40.2 / max 40.2 (n=20), never 0/20 |
| clean: t_cal slowlane | (info) | n/a: median 40.2 / p90 40.2 / max 40.2 (n=10), never 0/10 | n/a: median 40.2 / p90 40.2 / max 40.2 (n=10), never 0/10 |
| clean: t_cal stopgo | (info) | n/a: median 56.2 / p90 60.8 / max 75.2 (n=10), never 0/10 | n/a: median 56.2 / p90 60.8 / max 75.2 (n=10), never 0/10 |
| clean: t_cal straight | (info) | n/a: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0/30 | n/a: median 48.7 / p90 104.3 / max 121.2 (n=30), never 0/30 |
| clean: t_cal town | (info) | n/a: median 37.2 / p90 46.4 / max 62.2 (n=40), never 0/40 | n/a: median 37.2 / p90 46.4 / max 62.2 (n=40), never 0/40 |
| clean: t_cal town_nolines | (info) | n/a: median 40.2 / p90 45.2 / max 54.2 (n=10), never 0/10 | n/a: median 40.2 / p90 45.2 / max 54.2 (n=10), never 0/10 |
| clean: range against the bar: q <= 1.0 (per run and camera) | [D] >= 60 % | PASS: 84.6 % of 240 (run, camera) pairs | PASS: 84.6 % of 240 (run, camera) pairs |
| clean: range against the bar: q <= 2.0 | [D] >= 90 % | PASS: 97.9 % | PASS: 97.9 % |
| clean: range against the bar: runs with q > 3.0 / > 4.0 | [D] <= 2 / <= 1 of 140 (a rate) | PASS: 1 ['clean-056'] / 1 ['clean-056'] | PASS: 1 ['clean-056'] / 1 ['clean-056'] |
| clean: range against the bar: every run with q > 3.0 has a drawn true height under 0.63 m | [D] all | PASS: 1/1 explained; heights [('clean-056', 0.559)]; defects [] | PASS: 1/1 explained; heights [('clean-056', 0.559)]; defects [] |
| clean: q median / p90 / max | (info) | n/a: median 0.5 / p90 1.3 / max 4.5 (n=240) | n/a: median 0.5 / p90 1.3 / max 4.5 (n=240) |
| clean: pooled share of samples within 1x bar (dropped as a criterion) | (info) | n/a: 83.2 % of 132710 samples; worst sample 5.55x | n/a: 83.2 % of 132710 samples; worst sample 5.55x |
| clean: geometric rejections, front | [M] mean <= 15 % per camera (pooled over marked runs) | PASS: mean 2.6 %, p90 5.4 %, max 50.0 % | PASS: mean 2.6 %, p90 5.4 %, max 50.0 % |
| clean: geometric rejections, rear | [M] mean <= 15 % per camera (pooled over marked runs) | PASS: mean 3.2 %, p90 9.4 %, max 50.0 % | PASS: mean 3.2 %, p90 9.4 %, max 50.0 % |
| clean: front vs rear rejection gap | [M] median <= 5 points | PASS: median 0.7, max 36.4 | PASS: median 0.7, max 36.4 |
| clean: 3 pair blocks, town | [M] median <= 150 s, p90 <= 240 s | PASS: median 93.6 / p90 156.7 / max 182.9 (n=40); 0 never | PASS: median 93.6 / p90 156.7 / max 182.9 (n=40); 0 never |
| clean: 3 pair blocks, town (nodm) | [M] (info; the nodm runs are judged in pairs) | n/a: median 90.8 / p90 135.5 / max 181.4 (n=10); 0 never | n/a: median 90.8 / p90 135.5 / max 181.4 (n=10); 0 never |
| clean: 3 pair blocks, straight | [M] median <= 90 s, p90 <= 180 s | PASS: median 57.2 / p90 134.8 / max 204.2 (n=30); 0 never | PASS: median 57.2 / p90 134.8 / max 204.2 (n=30); 0 never |
| clean: 3 pair blocks, straight (nodm) | [M] (info; the nodm runs are judged in pairs) | n/a: median 95.2 / p90 153.3 / max 204.2 (n=10); 0 never | n/a: median 95.2 / p90 153.3 / max 204.2 (n=10); 0 never |
| clean: 3 pair blocks, nodm against its twin: every pair within 40 s, median within 10 s | [D] [D] | PASS: max 12.2 s (clean-125), median 0.0 s, 20 pairs [20 cases] | PASS: max 12.2 s (clean-125), median 0.0 s, 20 pairs [20 cases] |
| clean: B pitch / yaw rms error (while B drives the yaw) | [M] <= 0.6 deg | PASS: pitch 0.16, yaw 0.33 deg (100 runs) | PASS: pitch 0.16, yaw 0.33 deg (100 runs) |
| clean: status at 10 min | (info) | n/a: {'calibrated': 140} | n/a: {'calibrated': 140} |
| clean: published rotation (clean): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| clean: published rotation (clean): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [140 cases] |
| clean: published rotation (clean): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [140 cases] |
| clean: published rotation (clean): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 8.6 median / 17.0 max s; range lower 0.0 median / 6.5 max s, by at most 1.5 m |
| imu: imu: simulated hours | [D] 50 h | PASS: 50.0 h in 300 runs | PASS: 50.0 h in 300 runs |
| imu: imu: moved events | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |
| imu: imu: largest tilt change (tiltMaxDeg) | [M] < 2.0 deg | PASS: 1.31 deg | PASS: 1.31 deg |
| imu: imu: largest handling integral (handlingMaxDeg) | [D] < 2.5 deg | PASS: 1.98 deg | PASS: 1.98 deg |
| imu: imu: disturbances (S1 openings) | [D] 0 | PASS: 0 in 0 runs [] | PASS: 0 in 0 runs [] |
| imu: imu: largest S1 window sum | [M] < 0.5 deg | PASS: 0.24 deg | PASS: 0.24 deg |
| imu: imu motorway | (info) | n/a: 15.0 h, moved 0, tilt max 1.17, never calibrated 0 | n/a: 15.0 h, moved 0, tilt max 1.17, never calibrated 0 |
| imu: imu rough | (info) | n/a: 10.0 h, moved 0, tilt max 0.93, never calibrated 1 | n/a: 10.0 h, moved 0, tilt max 0.93, never calibrated 1 |
| imu: imu straight | (info) | n/a: 10.0 h, moved 0, tilt max 1.31, never calibrated 0 | n/a: 10.0 h, moved 0, tilt max 1.31, never calibrated 0 |
| imu: imu town | (info) | n/a: 15.0 h, moved 0, tilt max 1.14, never calibrated 0 | n/a: 15.0 h, moved 0, tilt max 1.14, never calibrated 0 |
| imu: imu: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |
| imu: published rotation (imu): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| imu: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 300 runs []; of them with a moved event (by design) 0 | n/a: 0 of 300 runs []; of them with a moved event (by design) 0 |
| imu: published rotation (imu): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [300 cases] |
| imu: published rotation (imu): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [299 cases] |
| imu: published rotation (imu): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 6.8 median / 18.5 max s; range lower 0.0 median / 6.8 max s, by at most 2.0 m |
| m1: m1: runs done | [D] 6 x 20 | PASS: 120 | PASS: 120 |
| m1: m1 (a) untouched, car standing at the link-up: false moved | [D] 0 | PASS: 0 of 20 [] []; readings 0.07-0.28 deg [20 cases] | PASS: 0 of 20 [] []; readings 0.07-0.28 deg [20 cases] |
| m1: m1 (b) untouched, link returns while moving: false moved | [D] 0 | PASS: 0 of 20 [] []; readings 0.08-0.24 deg [20 cases] | PASS: 0 of 20 [] []; readings 0.08-0.24 deg [20 cases] |
| m1: m1 (c) re-seated, true tilt 0.5-0.6 deg: false moved | [D] 0 | PASS: 0 of 20 [] []; readings 0.17-0.86 deg [20 cases] | PASS: 0 of 20 [] []; readings 0.17-0.86 deg [20 cases] |
| m1: m1 (d) re-seated, true tilt 2.4-2.5 deg: M1 raised | [D] 20 / 20 | PASS: 20/20 raised; missed []; readings 2.02-2.83 deg [20 cases] | PASS: 20/20 raised; missed []; readings 2.02-2.83 deg [20 cases] |
| m1: m1 (e) re-seated, 1.1-1.2 deg (reported) | [M] (reported: between 0.65 and 2.35 deg either answer is right) | n/a: 0 of 20 raised []; missed ['m1-e-041', 'm1-e-040', 'm1-e-042', 'm1-e-043', 'm1-e-044', 'm1-e-045']; readings 0.79-1.32 deg [20 cases] | n/a: 0 of 20 raised []; missed ['m1-e-040', 'm1-e-041', 'm1-e-042', 'm1-e-043', 'm1-e-044', 'm1-e-045']; readings 0.79-1.32 deg [20 cases] |
| m1: m1 (f) re-seated, 1.8-1.9 deg (reported) | [M] (reported: between 0.65 and 2.35 deg either answer is right) | n/a: 19 of 20 raised ['m1-f-060', 'm1-f-061', 'm1-f-062', 'm1-f-063', 'm1-f-064', 'm1-f-066']; missed ['m1-f-065']; readings 1.45-2.14 deg [20 cases] | n/a: 19 of 20 raised ['m1-f-061', 'm1-f-060', 'm1-f-063', 'm1-f-062', 'm1-f-064', 'm1-f-067']; missed ['m1-f-065']; readings 1.45-2.14 deg [20 cases] |
| m1: m1: range 0 from the link-up until side and A1 are fresh | [D] 0 m in every run | PASS: worst 0.00 m; 0 runs above 0 [] [120 cases] | PASS: worst 0.00 m; 0 runs above 0 [] [120 cases] |
| m1: time from link-up to fresh side + A1 | (distribution) | n/a: median 39.7 / p90 76.5 / max 196.5 (n=120) | n/a: median 39.7 / p90 76.5 / max 196.5 (n=120) |
| m1: runs not calibrated before the outage even after 3 redraws (not judged) | (info) | n/a: 0 [] | n/a: 0 [] |
| m1: runs redrawn (seed + 1000 per attempt) because the pod was not calibrated 7 s before the outage | (info) | n/a: 3 [('m1-a-005', 1), ('m1-f-069', 1), ('m1-d-111', 1)] | n/a: 3 [('m1-a-005', 1), ('m1-f-069', 1), ('m1-d-111', 1)] |
| m1: published rotation (m1): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| m1: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 120 runs []; of them with a moved event (by design) 0 | n/a: 0 of 120 runs []; of them with a moved event (by design) 0 |
| m1: published rotation (m1): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [120 cases] |
| m1: published rotation (m1): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [120 cases] |
| m1: published rotation (m1): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 5.0 median / 11.2 max s; range lower 0.0 median / 1.0 max s, by at most 0.5 m |
| removal: removal: runs done | [D] 80 | PASS: 80 | PASS: 80 |
| removal: removal unplug: M1 for every re-seat of 2.4-4.0 deg of tilt | [D] all (20) | PASS: 20/20 caught; missed [] [20 cases] | PASS: 20/20 caught; missed [] [20 cases] |
| removal: removal unplug: no event for 0-0.6 deg of tilt | [D] none (10) | PASS: 0 of 10 [] [10 cases] | PASS: 0 of 10 [] [10 cases] |
| removal: removal unplug: 0.7-2.3 deg (reported) | (either answer is right) | n/a: 6 of 10 raised [10 cases] | n/a: 6 of 10 raised [10 cases] |
| removal: removal, counted link-up without a moved event: status `recalibrating` in every message until `calibrated` | [D] all | n/a: not recorded (rows of an older harness) | - |
| removal: latency unplug (from the pod back) | (distribution) | n/a: median 2.1 / p90 2.3 / max 2.4 (n=26) | n/a: median 2.1 / p90 2.3 / max 2.4 (n=26) |
| removal: removal slide, yaw-only 4 deg: zero moved, range 0 until fresh | [D] all (10) | PASS: 10/10; wrong [] [10 cases] | PASS: 10/10; wrong [] [10 cases] |
| removal: removal slide with a tilt of 2.4-4.0 deg: M1 | [D] 10 / 10 | PASS: 10/10; missed [] [10 cases] | PASS: 10/10; missed [] [10 cases] |
| removal: removal cable_in: M3 during the handling | [M] 20 / 20 | PASS: 20/20; missed [] [20 cases] | PASS: 20/20; missed [] [20 cases] |
| removal: removal cable_in: exactly ONE moved event per handling | [D] all | PASS: 20/20; others [] [20 cases] | PASS: 20/20; others [] [20 cases] |
| removal: latency cable_in (from the handling start) | (distribution) | n/a: median 0.5 / p90 0.5 / max 0.5 (n=20) | n/a: median 0.5 / p90 0.5 / max 0.5 (n=20) |
| removal: every counted link-up (unplug, slide) and every handling: range 0 until side and A1 are fresh | [D] 0 m | PASS: worst 0.00 m; 0 runs above 0 [] | PASS: worst 0.00 m; 0 runs above 0 [] |
| removal: time from link-up / handling to fresh side + A1 | (distribution) | n/a: median 41.4 / p90 81.9 / max 114.0 (n=80) | n/a: median 41.4 / p90 81.9 / max 114.0 (n=80) |
| removal: error <= 3 sigma on every axis afterwards (every sample with range > 0) | [M] <= 3 (80 / 80) | PASS: worst 2.03; 0 runs above []; 80 runs with range | PASS: worst 2.03; 0 runs above []; 80 runs with range |
| removal: runs that never published range after the event | (info) | n/a: 0 [] | n/a: 0 [] |
| removal: removal: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |
| removal: worst true position error / bar after the event (not judged: a 1-sigma bar) | [R] (info) | n/a: 4.92x | n/a: 4.92x |
| removal: redo: resets cleanly (no moved event, flag shown, range 0, progress fresh, calibrated again, flag cleared) | [M] every run | PASS: moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 | PASS: moved 0, flagged 80/80, range 0 80/80, first progress max 0, recalibrated 80/80, flag cleared 80/80 |
| removal: redo: time to calibrated again | (distribution) | n/a: median 38.1 / p90 83.1 / max 134.8 (n=80) | n/a: median 38.1 / p90 83.1 / max 134.8 (n=80) |
| removal: published rotation (removal): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| removal: status calibrating after calibrated, any run (reported) | (info) | n/a: 80 of 80 runs [('removal-000', 32.5), ('removal-002', 25.5), ('removal-001', 33.0), ('removal-003', 108.75), ('removal-004', 28.75), ('removal-007', 39.75), ('removal-006', 34.75), ('removal-005', 31.25)]; of them with a moved event (by design) 56 | n/a: 0 of 80 runs []; of them with a moved event (by design) 0 |
| removal: removal, counted link-up without a moved event: status `recalibrating` in every message until `calibrated`, range 0, reason mountChanged absent | [D] all | - | FAIL: 20/24; deviating [('removal-028', 27, ['uncalibrated']), ('removal-030', 27, ['uncalibrated']), ('removal-063', 175, ['uncalibrated']), ('removal-064', 10, ['invalid'])] [24 cases] |
| removal: published rotation (removal): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [80 cases] |
| removal: published rotation (removal): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [80 cases] |
| removal: published rotation (removal): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 11.5 median / 20.2 max s; range lower 0.0 median / 2.0 max s, by at most 1.0 m |
| gentle: gentle: runs done | [D] 20 fast + 20 slow | PASS: 20 + 20 | PASS: 20 + 20 |
| gentle: gentle: moved events | [D] 0 | PASS: 0 [] [] | PASS: 0 [] [] |
| gentle: gentle: status calibrated throughout | [D] all | PASS: 0 runs with another status [] | PASS: 0 runs with another status [] |
| gentle: gentle: range never zero | [D] all | PASS: 0 runs [] | PASS: 0 runs [] |
| gentle: gentle fast: S1 opens during the re-seat | [M] 20 / 20 | PASS: 20/20; missed [] | PASS: 20/20; missed [] |
| gentle: gentle fast: phi within 0.3 deg of the true rotation angle | [M] all that opened | PASS: 20/20; off [] | PASS: 20/20; off [] |
| gentle: gentle fast: error <= 3 sigma on every axis at every later sample | [D] all | PASS: 0 runs beyond []; worst 2.35 | PASS: 0 runs beyond []; worst 2.35 |
| gentle: gentle slow: yaw error never above (before + shift + 0.3 deg) | [D] all | PASS: 20/20; above [] | PASS: 20/20; above [] |
| gentle: gentle slow: yaw error back within 1.0 deg of its value before the shift within 300 s of the shift's end | [M] 20 / 20 | PASS: 20/20; median 105.9 / p90 158.5 / max 177.2 (n=20); late [] [20 cases] | PASS: 20/20; median 109.1 / p90 159.1 / max 178.9 (n=20); late [] [20 cases] |
| gentle: gentle slow: the same, median | [M] <= 150 s | PASS: median 105.9 s | PASS: median 109.1 s |
| gentle: gentle fast: yellow (sourcesDisagree) seconds, summed | [M] <= 60 s | PASS: 17.2 s in 3 runs | PASS: 17.2 s in 3 runs |
| gentle: gentle slow: yellow (sourcesDisagree) seconds, summed | [M] <= 600 s | PASS: 500.5 s in 15 runs | PASS: 500.5 s in 15 runs |
| gentle: gentle fast: seconds beyond the sideways bar at the published range, runs under 0.4 m before the turn (reported, not judged) | (info) | n/a: 205.2 s in 16 runs | n/a: 205.5 s in 16 runs |
| gentle: gentle fast: time until error / sigma stays under 3 (reported, not judged) | (info) | n/a: 0 of 20 runs ever above 3; n=0 | n/a: 0 of 20 runs ever above 3; n=0 |
| gentle: gentle fast: largest error / sigma, largest sideways / fore-aft error (reported, not judged) | (info) | n/a: z max 2.35; sideways max 0.90 m; fore-aft max 2.89 m | n/a: z max 2.35; sideways max 0.90 m; fore-aft max 2.89 m |
| gentle: gentle slow: seconds beyond the sideways bar at the published range, runs under 0.4 m before the turn (reported, not judged) | (info) | n/a: 565.2 s in 16 runs | n/a: 571.2 s in 16 runs |
| gentle: gentle slow: time until error / sigma stays under 3 (reported, not judged) | (info) | n/a: 9 of 20 runs ever above 3; median 73.7 / p90 95.8 / max 102.5 (n=9) | n/a: 9 of 20 runs ever above 3; median 73.7 / p90 95.8 / max 102.5 (n=9) |
| gentle: gentle slow: largest error / sigma, largest sideways / fore-aft error (reported, not judged) | (info) | n/a: z max 6.05; sideways max 1.35 m; fore-aft max 3.49 m | n/a: z max 6.05; sideways max 1.35 m; fore-aft max 3.49 m |
| gentle: gentle: disturbances opened in total (info) | (info) | n/a: 20 | n/a: 20 |
| gentle: published rotation (gentle): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| gentle: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 40 runs []; of them with a moved event (by design) 0 | n/a: 0 of 40 runs []; of them with a moved event (by design) 0 |
| gentle: published rotation (gentle): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [40 cases] |
| gentle: published rotation (gentle): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [40 cases] |
| gentle: published rotation (gentle): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 14.0 median / 24.0 max s; range lower 0.8 median / 7.5 max s, by at most 2.3 m |
| creep: creep: runs done | [D] 20 | PASS: 20 | PASS: 20 |
| creep: creep: moved events | [D] 0 | PASS: 0 [] [20 cases] | PASS: 0 [] [20 cases] |
| creep: creep: status calibrated throughout | [D] all | PASS: 0 runs with another status [] [20 cases] | PASS: 0 runs with another status [] [20 cases] |
| creep: creep, lane lines and 3 deg or more: yaw back within 1.0 deg of its value before, within 60 s of the end in at least 9 of 12 | [M] >= 9 / 12 | PASS: 9/12; median 47.6 / p90 95.2 / max 133.3 (n=12); later ['creep-006', 'creep-004', 'creep-009'] [12 cases] | PASS: 9/12; median 49.9 / p90 97.4 / max 136.8 (n=12); later ['creep-004', 'creep-006', 'creep-009'] [12 cases] |
| creep: creep, the same, within 240 s in all | [M] all (12 / 12) | PASS: 12/12; never or late [] [12 cases] | PASS: 12/12; never or late [] [12 cases] |
| creep: creep: yellow (sourcesDisagree) seconds, summed over the 20 runs | [M] <= 600 s | PASS: 381.2 s in 18 runs | PASS: 381.2 s in 18 runs |
| creep: creep yaw: yaw back within 1.0 deg (reported) | (info) | n/a: 16/16 back; median 49.6 / p90 158.4 / max 212.9 (n=16); never [] | n/a: 16/16 back; median 52.5 / p90 160.8 / max 214.1 (n=16); never [] |
| creep: creep mixed: yaw back within 1.0 deg (reported) | (info) | n/a: 2/2 back; median 47.9 / p90 69.3 / max 74.6 (n=2); never [] | n/a: 2/2 back; median 48.9 / p90 70.3 / max 75.6 (n=2); never [] |
| creep: creep nolines: yaw back within 1.0 deg (reported) | (info) | n/a: 2/2 back; median 134.6 / p90 152.5 / max 157.0 (n=2); never [] | n/a: 2/2 back; median 135.0 / p90 152.6 / max 157.0 (n=2); never [] |
| creep: creep 2 deg in 20 s: time back within 1.0 deg after the end (reported) | (info) | n/a: 4/4 back; median 131.5 / p90 204.1 / max 212.9 (n=4) | n/a: 4/4 back; median 132.6 / p90 205.3 / max 214.1 (n=4) |
| creep: creep 3 deg in 20 s: time back within 1.0 deg after the end (reported) | (info) | n/a: 4/4 back; median 57.2 / p90 88.7 / max 98.5 (n=4) | n/a: 4/4 back; median 59.5 / p90 90.9 / max 100.7 (n=4) |
| creep: creep 4 deg in 20 s: time back within 1.0 deg after the end (reported) | (info) | n/a: 4/4 back; median 38.6 / p90 108.5 / max 133.3 (n=4) | n/a: 4/4 back; median 42.2 / p90 112.0 / max 136.8 (n=4) |
| creep: creep: seconds beyond the sideways bar, runs under 0.4 m before the turn (reported) | (info) | n/a: 497.2 s in 19 runs | n/a: 506.0 s in 19 runs |
| creep: creep: seconds with error over 3 sigma, all runs (reported) | (info) | n/a: 534.5 s | n/a: 534.5 s |
| creep: creep: redrawn runs | (info) | n/a: [('creep-015', 1)] | n/a: [('creep-015', 1)] |
| creep: published rotation (creep): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| creep: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 |
| creep: published rotation (creep): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [20 cases] |
| creep: published rotation (creep): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [20 cases] |
| creep: published rotation (creep): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 13.1 median / 27.0 max s; range lower 0.0 median / 2.0 max s, by at most 1.0 m |
| wash: wash: runs done | [D] 36 | PASS: 36 | PASS: 36 |
| wash: wash, pushes of 1.0 deg: zero moved | [D] 0 | PASS: 0 of 12 [] [12 cases] | PASS: 0 of 12 [] [12 cases] |
| wash: wash, pushes of 5.0 deg: moved (M3) | [D] all (12) | PASS: 12/12; none in [] [12 cases] | PASS: 12/12; none in [] [12 cases] |
| wash: wash, pushes of 5.0 deg: mountEvents rises by exactly 1 per wash | [D] all | PASS: 12/12; others [] [12 cases] | PASS: 12/12; others [] [12 cases] |
| wash: wash, pushes of 2.5 deg (either; reported) | (info) | n/a: 0 of 12 raised; events [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] [12 cases] | n/a: 0 of 12 raised; events [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] [12 cases] |
| wash: wash: in every run with an event the range is 0 from the event until side and A1 are fresh | [D] 0 m | PASS: 12/12; above 0 in [] [12 cases] | PASS: 12/12; above 0 in [] [12 cases] |
| wash: wash: error within 3 sigma on every axis from 60 s after the wash's end | [D] all | PASS: 36/36; beyond []; worst 2.36 [36 cases] | PASS: 36/36; beyond []; worst 2.36 [36 cases] |
| wash: wash: time from driving off to calibrated (reported) | (info) | n/a: median 0.0 / p90 35.9 / max 83.0 (n=35) | n/a: median 0.0 / p90 35.9 / max 83.0 (n=35) |
| wash: wash: wrong side confirmed | [D] 0 | PASS: 0 | PASS: 0 |
| wash: published rotation (wash): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| wash: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 36 runs []; of them with a moved event (by design) 0 | n/a: 0 of 36 runs []; of them with a moved event (by design) 0 |
| wash: published rotation (wash): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [36 cases] |
| wash: published rotation (wash): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [36 cases] |
| wash: published rotation (wash): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 7.8 median / 18.0 max s; range lower 0.0 median / 4.5 max s, by at most 2.0 m |
| people: people: runs done | [D] 20 | PASS: 20 | PASS: 20 |
| people: people: zero moved in all 20 | [D] 0 | PASS: 0 [] [20 cases] | PASS: 0 [] [20 cases] |
| people: people untouched: disturbances = 0 | [D] 0 | PASS: 0 of 10 [] [10 cases] | PASS: 0 of 10 [] [10 cases] |
| people: people untouched: the yaw error at the end within 1.0 deg of its value before the stop | [D] 10 / 10 | PASS: 10/10; beyond [] [10 cases] | PASS: 10/10; beyond [] [10 cases] |
| people: people turned: the yaw error back within 1.0 deg of its value before the turn within 120 s of driving off, never = 0 | [M] 10 / 10 | PASS: 10/10; median 22.1 / p90 31.8 / max 38.8 (n=10); late or never [] [10 cases] | PASS: 10/10; median 23.9 / p90 33.0 / max 40.5 (n=10); late or never [] [10 cases] |
| people: people turned, where S1 opened: error <= 3 sigma on every axis at every sample after it | [D] all | PASS: 10/10 (S1 opened in 10 of 10); beyond [] [10 cases] | PASS: 10/10 (S1 opened in 10 of 10); beyond [] [10 cases] |
| people: people turned: runs where S1 did not open (count; the verdict row 'where S1 did not open: yaw back within 300 s' is DROPPED by revision 4.5) | (info) | n/a: 0 of 10 [] | n/a: 0 of 10 [] |
| people: people turned: S1 phi where opened (reported) | (info) | n/a: [2.603, 2.477, 2.521, 2.427, 2.488, 2.487, 2.578, 2.467, 2.46, 2.465] | n/a: [2.603, 2.477, 2.521, 2.427, 2.487, 2.488, 2.578, 2.46, 2.467, 2.465] |
| people: people turned: largest error / sigma after the turn; seconds beyond the sideways bar; yellow seconds (reported) | (info) | n/a: z max 2.53; beyond bar 461.5 s; yellow 0.8 s | n/a: z max 2.53; beyond bar 464.0 s; yellow 0.8 s |
| people: published rotation (people): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| people: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 |
| people: published rotation (people): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [20 cases] |
| people: published rotation (people): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [20 cases] |
| people: published rotation (people): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 11.0 median / 15.5 max s; range lower 0.9 median / 4.2 max s, by at most 1.5 m |
| signerr: signerr: runs done | [D] 30 + 10 form-1-alone | PASS: 30 + 10 | PASS: 30 + 10 |
| signerr: signerr: confirmed (all 40) | [D] 0 | PASS: 0 | PASS: 0 |
| signerr: signerr: calibrated ever | (info) | n/a: 0 | n/a: 0 |
| signerr: signerr: sideContradicted within 120 s of first movement, runs whose true lever arm has an x part of at least 0.6 m | [M] all | PASS: 22/22; delay median 21.2 / p90 23.0 / max 24.7 (n=22); late [] [22 cases] | PASS: 22/22; delay median 21.2 / p90 23.0 / max 24.7 (n=22); late [] [22 cases] |
| signerr: signerr: runs with a lever x part under 0.6 m (reported; only 'never confirmed' is a rule for them) | (info) | n/a: [('signerr-000', 0.267, 21.6, 0), ('signerr-002', 0.267, 25.7, 0), ('signerr-001', 0.597, 21.6, 0), ('signerr-004', 0.086, 89.9, 0), ('signerr-007', 0.324, 21.1, 0), ('signerr-013', 0.062, 23.4, 0), ('signerr-008', 0.581, 24.9, 0), ('signerr-025', 0.544, 21.2, 0)] | n/a: [('signerr-002', 0.267, 25.7, 0), ('signerr-000', 0.267, 21.6, 0), ('signerr-004', 0.086, 89.9, 0), ('signerr-001', 0.597, 21.6, 0), ('signerr-013', 0.062, 23.4, 0), ('signerr-007', 0.324, 21.1, 0), ('signerr-008', 0.581, 24.9, 0), ('signerr-025', 0.544, 21.2, 0)] |
| signerr: signerr form 1 alone: time to sideContradicted by the lane correlation | [M] (reported, not judged) | n/a: 10/10 contradicted; median 46.8 / p90 85.6 / max 136.8 (n=10) | n/a: 10/10 contradicted; median 46.8 / p90 85.6 / max 136.8 (n=10) |
| signerr: signerr: range ever shown | (0 expected) | PASS: 0.00 m | PASS: 0.00 m |
| signerr: ends: slowlane/comma | (how each run ends) | n/a: 5 x status invalid reasons needLaneLines/sideContradicted | n/a: 5 x status invalid reasons needLaneLines/sideContradicted |
| signerr: ends: slowlane/pod | (how each run ends) | n/a: 5 x status invalid reasons needLaneLines/sideContradicted | n/a: 5 x status invalid reasons needLaneLines/sideContradicted |
| signerr: ends: straight/comma form1 | (how each run ends) | n/a: 3 x status invalid reasons sideContradicted | n/a: 3 x status invalid reasons sideContradicted |
| signerr: ends: straight/pod form1 | (how each run ends) | n/a: 2 x status invalid reasons sideContradicted | n/a: 2 x status invalid reasons sideContradicted |
| signerr: ends: town/comma | (how each run ends) | n/a: 5 x status invalid reasons sideContradicted | n/a: 5 x status invalid reasons sideContradicted |
| signerr: ends: town/comma form1 | (how each run ends) | n/a: 3 x status invalid reasons sideContradicted | n/a: 3 x status invalid reasons sideContradicted |
| signerr: ends: town/pod | (how each run ends) | n/a: 5 x status invalid reasons sideContradicted | n/a: 5 x status invalid reasons sideContradicted |
| signerr: ends: town/pod form1 | (how each run ends) | n/a: 2 x status invalid reasons sideContradicted | n/a: 2 x status invalid reasons sideContradicted |
| signerr: ends: town_nolines/comma | (how each run ends) | n/a: 5 x status invalid reasons needLaneLines/sideContradicted | n/a: 5 x status invalid reasons needLaneLines/sideContradicted |
| signerr: ends: town_nolines/pod | (how each run ends) | n/a: 5 x status invalid reasons needLaneLines/sideContradicted | n/a: 5 x status invalid reasons needLaneLines/sideContradicted |
| signerr: published rotation (signerr): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| signerr: published rotation (signerr): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.000 / max 0.000 deg; position 0.000 m [40 cases] |
| signerr: published rotation (signerr): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 0.0 median / 0.0 max s; range lower 0.0 median / 0.0 max s, by at most 0.0 m |
| knock: knock: runs / knocks | [D] 20 / 40 | PASS: 20 / 40 | PASS: 20 / 40 |
| knock: knock (1): moved events | [D] 0 | PASS: 0 | PASS: 0 |
| knock: knock (1): status calibrated throughout | [D] all | PASS: 0 runs with another status [] | PASS: 0 runs with another status [] |
| knock: knock (1): range never zero | [D] all | PASS: 0 runs [] | PASS: 0 runs [] |
| knock: knock (2): tilt applied within 5.0 s | [R] all | PASS: 40/40; median 2.7 / p90 3.2 / max 4.7 (n=40); never 0 | PASS: 40/40; median 2.7 / p90 3.2 / max 4.7 (n=40); never 0 |
| knock: knock (3): error <= 3 sigma on every axis at every sample from 0.75 s after the knock, yellow or not | [D] <= 3 | PASS: 0/40 knocks beyond []; worst median 1.2 / p90 2.1 / max 2.6 (n=40) [40 cases] | PASS: 0/40 knocks beyond []; worst median 1.2 / p90 2.1 / max 2.6 (n=40) [40 cases] |
| knock: knock (4b): while yellow and not pending, the range is not more than 0.5 m below min(range before, rule (2) of 2.2 for the true yaw error + 0.5 deg) | [D] all | PASS: 9/9 knocks with such samples; below [] [9 cases] | PASS: 9/9 knocks with such samples; below [] [9 cases] |
| knock: knock (4c): otherwise (not yellow, not pending) not more than 0.5 m below the range before, in at least 36 of 40 knocks | [M] >= 36 / 40 | PASS: 39/40; lower [('knock-019', 200.0, 8.0, 1.0)] [40 cases] | PASS: 39/40; lower [('knock-019', 200.0, 8.0, 1.0)] [40 cases] |
| knock: knock (4c): never more than 1.5 m below | [M] none | PASS: 0 []; drop median 0.2 / p90 0.5 / max 1.0 (n=40) [40 cases] | PASS: 0 []; drop median 0.2 / p90 0.5 / max 1.0 (n=40) [40 cases] |
| knock: knock (5): yellow seconds summed over the 40 knocks | [M] <= 240 s | PASS: 156.5 s after 9 knocks; moving 64.2 s, standing 92.2 s | PASS: 156.5 s after 9 knocks; moving 64.2 s, standing 92.2 s |
| knock: knock (5): yellow seconds after any one knock | [M] <= 120 s | PASS: longest 82.5 s; above [] | PASS: longest 82.5 s; above [] |
| knock: knock (5): yellow ends by the time the ring replacement closes (+5 s) | [D] all | PASS: 0 knocks later [] [9 cases] | PASS: 0 knocks later [] [9 cases] |
| knock: knock (6): B keeps the pitch: with 3 or more pairs, at every sample after the application that is not yellow, pitch sigma <= hypot(0.5, s / sqrt(n), pending) + 0.005 deg | [D] all | PASS: 40/40 knocks with such samples; above []; largest excess -0.005 deg [40 cases] | PASS: 40/40 knocks with such samples; above []; largest excess -0.005 deg [40 cases] |
| knock: knock (7): ring replacement closed by count (the time is reported) | [R] all closed | PASS: 40/40 closed; median 53.5 / p90 134.8 / max 307.7 (n=40) | PASS: 40/40 closed; median 53.5 / p90 134.8 / max 307.7 (n=40) |
| knock: applied-latency town | (distribution) | n/a: median 2.7 / p90 3.2 / max 4.2 (n=20) | n/a: median 2.7 / p90 3.2 / max 4.2 (n=20) |
| knock: applied-latency straight | (distribution) | n/a: median 2.7 / p90 2.8 / max 4.7 (n=20) | n/a: median 2.7 / p90 2.8 / max 4.7 (n=20) |
| knock: published rotation (knock): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| knock: status calibrating after calibrated, any run (reported) | (info) | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 | n/a: 0 of 20 runs []; of them with a moved event (by design) 0 |
| knock: published rotation (knock): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [20 cases] |
| knock: published rotation (knock): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [20 cases] |
| knock: published rotation (knock): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 14.5 median / 27.2 max s; range lower 1.2 median / 3.5 max s, by at most 1.5 m |
| side: side: runs done | [D] 1000 | PASS: 1000 | PASS: 1000 |
| side: side: decided wrong | [D] 0 | PASS: 0 | PASS: 0 |
| side: side, straight pull-aways (>= 2 m/s^2 for >= 3.0 s, yaw rate under 10 deg/s in the first 2 s): within 5.0 s | [M] >= 99 % | PASS: 100.00 % of 508; lag median 2.9 / p90 3.1 / max 3.4 (n=508); late [] [508 cases] | PASS: 100.00 % of 508; lag median 2.9 / p90 3.1 / max 3.4 (n=508); late [] [508 cases] |
| side: side, straight pull-aways: within 6.0 s, all | [M] all | PASS: 508/508; late [] [508 cases] | PASS: 508/508; late [] [508 cases] |
| side: side, turning pull-aways (yaw rate 10 deg/s or more in the first 2 s): within 8.0 s, all | [M] all; their number is printed | PASS: 66/66; lag median 2.9 / p90 3.2 / max 3.3 (n=66); late [] [66 cases] | PASS: 66/66; lag median 2.9 / p90 3.2 / max 3.3 (n=66); late [] [66 cases] |
| side: side, turning pull-aways within 5.7 s (design 15, point 6; reported) | (info) | n/a: 66/66; late [] | n/a: 66/66; late [] |
| side: side: drives with no qualifying pull-away in 150 s | (info) | n/a: 426 | n/a: 426 |
| side: side: notMounted ever | [D] 0 | PASS: 0 | PASS: 0 |
| side: side: form 2 confirms 0 wrong | [D] 0 | PASS: 0 | PASS: 0 |
| side: side: form 2 confirms >= 93 % within 120 s | [M] >= 93 % | PASS: 96.5 % | PASS: 96.5 % |
| side: published rotation (side): at most 0.2 deg per message, position unchanged | [D] 0 violations | n/a: not recorded (rows of an older harness) | - |
| side: published rotation (side): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged | [D] 0 violations | - | PASS: 0 runs above []; largest change per run: median 0.200 / max 0.200 deg; position 0.000 m [1000 cases] |
| side: published rotation (side): the first calibrated message after any other status carries the estimate itself | [D] residual 0 | - | PASS: 0 runs with a residual [] [980 cases] |
| side: published rotation (side): seconds per run with a residual; of them with a range below the range before (reported, no bar) | (info) | - | n/a: residual 1.2 median / 6.5 max s; range lower 0.0 median / 0.5 max s, by at most 0.5 m |

Rows by verdict (FAIL includes `FAILED (no case)`):

- R4e final: PASS 116, FAIL 0, no verdict 88
- R4f: PASS 137, FAIL 1, no verdict 87
