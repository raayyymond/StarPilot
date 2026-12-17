# Height from driving: what a real pod drive must record

Purpose: the estimator (`height.py`, revision 4.13) runs in SHADOW MODE in `podcalibd` (`shadow.py`; it only writes `podheight ...` lines to the pod
log, nothing is published). A real drive is what lets us JUDGE it: does the height it infers agree with the height measured by hand, and does the
range structure the design assumes really hold? The drive must therefore record both the estimator's own output and an independent record from which
the estimate can be re-run offline with other settings. Everything below is information, not a pass mark: the pass marks are decided by the owner after
the data is in.

## 1. Ground truth, written down BEFORE the drive (one sheet per mounting)
- Taped height of the pod's optical centre above the road, in metres (steel tape, car at its normal ride height, tyres at normal pressure; note the
  load). Measure twice, at the start and at the end of the session; record both.
- Measured roll (and pitch if the tool allows) of the pod body in degrees: inclinometer on the pod's flat reference face, to 0.1 deg. Roll matters
  because a roll error moves the effective height by about 6 cm per degree at 3.5 m outward.
- Side (left / right), pod serial, fore-aft and outward position of the pod on the car (tape), mounting count (`mountEvents`) at the start. Photograph
  the mounting. If the pod is moved or re-mounted: a NEW sheet, a new height and roll, and the drive restarts.
- Car, fingerprint, tyre size, wheel-speed scale if known.

## 2. Ground marks on the road (for the range check)
Chalk or tape marks on a straight, flat, empty stretch (a car park or a closed road), at outward distances measured from the car's body edge on the
pod's side: **2 m, 3.5 m and 5 m**, each as a line of marks along the road, **fore and aft**: at least 8 m in front of and 8 m behind the pod's own
position along the car (the estimator uses objects within 10 m fore-aft). Record the survey: a sketch with tape distances between marks, the car's
parking position, and a photo. Drive past the marks at several speeds with the recording running (see section 4), so the marks' pixels can be turned
into rays and compared with the surveyed positions. This separates "the height is wrong" from "the range structure is wrong".

## 3. What the recording must contain (to re-run the estimator offline)
Per detection frame and per camera (both cameras of the pod, front-role and rear-role), at the full frame rate, with timestamps:
- the raw detections as the daemon sees them: frame time (`midExposureNs` converted to the boot clock), camera, and for every detection its class,
  score, keypoint visibility and the footprint-centre pixel (keypoint 4), plus the frame's sync state and `timesConverted` / `midExposureValid`;
  EMPTY frames too (they age the tracks);
- the per-detection RAYS the estimator derived from those pixels (pod frame, unit vectors) with the SAME timestamps, and the TRACK ID the shadow gave
  each one (the shadow's tracker ids exist only for the estimator; also record `podTracks` ids if the tracker runs, so the two association rules can
  be compared);
- ego motion at 20 Hz or better: **wheel-speed** based speed from carState AND **GNSS speed** (and heading rate) from the comma's receiver, as separate
  columns with their own timestamps; yaw rate (carState) and, if available, the comma IMU yaw rate; steering angle;
- the pod's published calibration at 4 Hz as the daemon sent it (`podCalibration`: status, side, rpy, position, `mountEvents`, camera roles, lens
  record id) so that the rotation and lens in force are known for every frame;
- the `podheight` log lines themselves (stretch records with times, fitted height, sigma, speed, scatter, counts, accumulated median and state, and
  the periodic counters: frames, tracks, drops, exceptions), pulled with `podinspect height`;
- the shadow's persistence file (`podcalibd_height.json`) at the end, and the daemon's `podcalibd stats` lines (`shadowError`, `shadowRefused`);
- a short video of the road scene from each pod camera for at least part of each pass (for eyeballing the associations), and a note of the weather,
  light and traffic.

## 4. The drive plan
- Several MEAN speeds, held for at least 10 minutes each in free traffic: about 6, 10, 14 and 20 m/s (the estimator wants a mean moving speed of 5 m/s
  or more per stretch, speeds spanning 3 m/s or more, at least 8 accepted stretches from 3 or more separate ten-minute windows over 30 minutes or
  more). Log the target and the achieved mean speed of each leg.
- At least 60 minutes in total per mounting (the "may rise" rule needs 20 accepted stretches over 60 minutes), mixed with parked-car streets (standing
  objects at 2-5 m outward) and ordinary traffic. Include stop-and-go and a few turns on purpose, to see them being rejected.
- Straight, level roads for the main legs; note the road crown and any cross-slope (it looks like roll).
- Repeat with the SAME pod after a deliberate small change if the owner allows it (for example re-seat the pod, or put 1 cm shims under it) to check the
  estimator follows a known height step. Record the step.
- At the end: the ground marks pass again (section 2) and the taped height and roll again (section 1).

## 5. What gets compared afterwards (so the recording is complete enough)
1. Estimated effective height against the taped height, per mounting, with the stretch-by-stretch spread and the accumulated median over time.
2. The same estimate re-run offline from the recorded rays and ego speed with wheel speed against GNSS speed (is the speed scale the limit?).
3. The ground-mark positions from the rays against the surveyed ones at 2, 3.5 and 5 m, fore and aft (range structure and rear/front camera offsets).
4. Effective height against measured roll: does the dependency match about 6 cm per degree at 3.5 m?
5. Dependence on mean speed, on the outward distance of the tracks, and on the shadow's own association (against `podTracks`).
6. Cost on the real pod: CPU of the shadow worker, memory, drops and exceptions during the whole drive (they must be zero or explained).
