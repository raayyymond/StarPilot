# Upload isolation: comma connect gets stock information only

Owner rule (2026-12-12): "comma connect uploads should be stock information only". The rule, the mechanism, the proof and the open questions are in
`docs/POD_UPLOAD_ISOLATION.md` of the pppilot planning repo (branch `pod-link`, commit 1d8e612). This file is what stays with the code: the short
form of the rule and the device checklist.

## The rule in one paragraph

Nothing about the side pods may be in anything comma connect can receive or return: rlog / qlog (also their `initData` and `logMessage`), the
swaglog files, `managerState`, `procLog`, `deviceState.usbState`, the bootlog (journal, launch log, pstore), the `crash/` folder and Sentry, the
athenad answers and the upload queue. The pod stack keeps its own log, crash store and video under `<pod root>` (`/data/media/0/podlog`), which is
never inside the stock log root.

Each kind of pod information is cut where its identity is a fact, not by a word filter:

| cut | identity |
|---|---|
| processes | the supervisor starts every pod process with `SIDEPOD_PROC=1` in the environment of the exec; `Paths.swaglog_ipc()` then returns the pod socket |
| USB | vendor / product ids OR the product / manufacturer strings of the registry (`common/pod_isolation.py`) |
| Params | the key prefix `SidePod` (all `DONT_LOG`, and removed from `initData` by `logger.cc`) |
| services | `POD_SERVICES` (`cereal/services.py`, built from a table that cannot express `should_log` or a decimation) |
| bootlog text | `pod_isolation::scrub` (token, port-session and orphan-identity rules) |
| crashes | `take_exception` (marker or a frame in the pod package), `take_tombstone` (executable / path of the report) |
| stock to pod calls | `pod_isolation.call(name, default, ...)`: any failure returns the default and is reported to the pod log only |

Stock files contain only `pod_isolation` calls marked `SIDEPOD` (at most about five lines each); the logic is in the pod module.

## The proof

`tests/isolation/`: `test_static.py` (T-SVC, T-PARAM, T-PROC, T-IMPORT, T-FLOW, T-GEN, T-BOUNDARY, T-RELEASE, T-SINKHASH), `test_scrub.py` (corpus),
`test_registry.py`, `test_sinks.py`, `test_bootlog.py`, `test_supervisor.py`, `test_podlog_robust.py`, and the world test `test_world.py` (real
sinks with a pod stack in simulation, a forbidden-token scan over everything uploadable, a with / without pod differential, stock canaries).
The world test must be started through `tests/isolation/run_world.sh` (own PID namespace, bare file name: proclogd reports every process of the machine, and the test runner's own command line names the pod package). `mutations.py` is the gate: it breaks one cut at a time and requires a named test to fail; it writes `sink_hashes.json` (T-SINKHASH). Run it after
every merge of upstream into the stock sink files: `python -m openpilot.starpilot.sidepod.tests.isolation.mutations`.

## Pod entry points

`podlogd`, `podtrackd` (through `entry_podtrackd`), the supervisor and the inspector refuse to start without `SIDEPOD_PROC=1`. By hand:
`SIDEPOD_PROC=1 python -m openpilot.starpilot.sidepod.podinspect ...`. podlinkd's `main()` needs the same check (a patch in the report; the
podlinkd tree belongs to another work package).

## Device checks (not provable on a PC)

Do them with the owner's hardware; append the results to the design document.

- [ ] **D1** Point uploader and athenad at a capture endpoint (a local server that stores every uploaded file and every athenad answer). Drive 10 min
  with both pods recording; crash podlinkd (`kill -SEGV`) and podtrackd (injected exception) during the drive; reboot once; let everything upload. Run
  the forbidden-token scan (`tests/isolation/scan.py`) over the capture. Pass: no forbidden token; stock canary routes complete.
- [ ] **D2** Save `journalctl -b`, `journalctl -k` and all of `/sys/fs/pstore` after: pod attach at boot, hot re-plug, hub power cycle, podlinkd
  crash, a reboot from a kernel panic. Add them to the scrub corpus. Pass: T-SCRUB green on the device texts; the pstore file format (plain or
  compressed) is handled.
- [ ] **D3** Real apport reports for podlinkd and for a Python pod daemon killed with SIGSEGV: file name, `ExecutablePath`, `ProcCmdline`,
  `ProcMaps`. Pass: `take_tombstone` takes both; a stock crash (kill loggerd) lands in `crash/`.
- [ ] **D4** `procLog` and `managerState` from the drive's qlog; `ps -eo comm` beside it; `/proc/<pid>/environ` readable for pod processes by
  proclogd's user. Pass: no pod row; kernel comm names of the Python pod daemons recorded in the design document.
- [ ] **D5** `deviceState.usbState` with hub and pods attached; panda and chestnut detection unchanged. Pass: pods absent, stock devices present.
- [ ] **D6** Supervisor under the real manager: onroad / offroad cycles, preference toggled, `kill -9` of the manager, update / reboot. Pass: no
  orphan pod process; nothing pod-related on the manager's terminal or in `/tmp/launch_log`.
- [ ] **D7** Disk: fill `/data` to the stock floor, drive with pods. Pass: the pod tree shrinks to G before the stock deleter removes a route that it
  would have kept without pods beyond G; video stops when the grant stops (needs the podlinkd grant patch).
- [ ] **D8** Sentry: DSN pointed at a capture server; pod crash and stock crash. Pass: only the stock crash arrives (Q4 default).
- [ ] **D9** CPU and memory of supervisor + podlogd on the comma, onroad. Pass: recorded; no stock process misses its rate.
- [ ] **D10** A device that ran the first implementation: remove old `crash/` files and legacy pod files in stock segment folders by hand before its
  next upload. Pass: the scan over `log_root()` is clean.
- [ ] **D11** Production USB ids, strings and hub: enter into the registry (`common/pod_isolation.py`), regenerate the header
  (`python common/pod_isolation.py --emit-header > common/pod_isolation_gen.h`), rerun D1, D2, D5. Pass: green.

Also before shipping: rebuild the tracked device binaries (`loggerd`, `bootlog`, `podlinkd`) from the sources of the commit that carries this file.

## Open owner questions (the meantime behaviour is implemented, nothing else)

- Q3 (pod-driven lane-change block): `blockLaneChange` stays as it is (default off); with it on, the pod can add a block to a stock lane-change
  decision. No code change.
- Q4 (other destinations): no pod crash goes to Sentry; the usage-stats collector skips `SidePod*` settings.
