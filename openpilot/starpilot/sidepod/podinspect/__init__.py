"""podinspect: the inspector for recorded side-pod data (design POD_LINK_DESIGN.md section 8).

One library, two faces: the CLI below and the Galaxy "Side pods" page (starpilot/galaxy/sidepod_http.py), which call the
same functions in `commands.py`. Reads a route's rlog (qlog as a fallback) with the fork's LogReader and the pod_*.hevc
files with its FrameReader; no other dependency. Data contract: the seven pod structs of custom.capnp.

  ./dev python -m openpilot.starpilot.sidepod.podinspect <command> [--json] [--limit N] [--root DIR]

A route is a name under the log root (LOG_ROOT, else the device default), `route/SEG`, `route/A:B` (B excluded), or the
path of a route / segment directory. Times are seconds from route start (the first event of the route's first segment),
on the comma clock. `--json` prints one JSON document with `schema_version` (1); errors go to stderr as
{"schema_version":1,"error":{"code","message"}}. Lists are bounded by `--limit` (default 1000; `routes` 20; 0 = no bound),
and the documents say when they were cut (`truncated`). No prompts. Exit codes: 0 ok, 1 findings (summary, streams, sync,
ledcheck), 2 error.

Commands
  routes [--route R] [--health] [--all]    routes and segments with pod data: cameras, files, per-segment health badge
                                           (ok / warn / bad, with --health)
  summary ROUTE                            per pod: versions, sessions, state timeline and share, faults, recovery steps,
                                           per-stream counts and losses, sync; findings and a health badge per segment;
                                           per pod the chip temperature (min / median / max, seconds at or above the
                                           95 / 100 / 105 C protection limits, protection level changes with their time,
                                           seconds without a valid reading, the course over time) and a finding when the
                                           protection stepped in or the maximum came within 10 C of the first limit
  streams ROUTE [--pod N --cam lf --stream K]
                                           per stream: rate, loss by cause (design 3.5: frame_id gaps, frames without DET /
                                           LANE, au_seq gaps, unwritten video, IMU batch gaps and tick discontinuities,
                                           from the log; seq gaps from the online counters), latency per stage (capture,
                                           ml_det, ml_lane, ml_link_*, encode, video_link, publish, link, total) as
                                           min / p50 / p95 / p99 / max in ms, period and arrival jitter, presence intervals
  sync ROUTE [--window S]                  online model (offset, drift, bound, sigma, state share, holdover episodes) and
                                           the offline CENTRED refit of the clock from the logged raw stamps: per 0.5 s bin
                                           the upper envelope of (pod tx stamp - comma rx stamp), a robust line per session
                                           and per +-window around each logged estimate; the difference refit - online is
                                           reported with its constant part (what up-samples alone cannot see) separated
  frame ROUTE --cam lf --t S [--overlay dets,lanes,tracks] [-o x.png] [--width W] [--calib FILE]
                                           decode the picture nearest S and draw detections (footprint, keypoints), lane
                                           points and, with a calibration JSON {"cameras": {"lf": {"K": 3x3,
                                           "T_cam_to_vehicle": 3x4}}}, the projected tracks; prints the metadata
  tracks ROUTE [--t0 --t1 --side left|right --lanes --csv]
                                           podTracks: tracks, zone states and reasons, optionally lane boundaries
  ledcheck ROUTE [--cam lf] [--edges FILE] section 5.6 step 2: the row of the brightness step in every decoded frame; with
                                           LED edge times (pod clock, JSON list) the predicted edge time is compared
  export ROUTE --csv [-o FILE]             flat per-frame table of every timestamp of every message of the frame
  usb ROUTE                                the USB timeline of the recording (usb.<k>.jsonl next to the podlog): link events (open, close,
                                           recovery steps, port reset, error bursts per endpoint), kernel / sysfs events of the pods' devices
                                           (enumeration, disconnect, reset, errors), per-endpoint byte / message counters, findings
  height [--pod SERIAL] [--file LOG]       the height-from-driving estimator's SHADOW records in the pod log (it publishes nothing): per
                                           stretch the fits, queue-gate values, counts, the accumulated median with valid / may-rise
                                           flags, state changes, clears and counters (no route needed)

Examples
  python -m openpilot.starpilot.sidepod.podinspect summary 0000002a--0123456789 --json
  python -m openpilot.starpilot.sidepod.podinspect frame 0000002a--0123456789/1 --cam lf --t 75.2 -o lf.png
"""
