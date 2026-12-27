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
The world test starts its five worlds (pods, no pod, branch `sidepod`, no row filter, pod package missing) itself, side by side, each as a `world_worker.py` in a PID namespace and a /tmp/launch_log of its own (`worldpool.py`; proclogd reports every process of its namespace, which is the world's own, and the runner's command line names no pod word): `cd tests/isolation && python -m pytest test_world.py -q` from `./dev shell` is enough (`run_world.sh` still works and is no longer needed). At most 6 worlds run on the machine at once (flock slots in /tmp/sidepod_world_slots) and none starts with less than 12 GB of memory available; `SIDEPOD_WORLD_SERIAL=1` runs them one at a time. `SIDEPOD_WORLD_PLANT=<pods|nopod|branch|nofilter|missing>` plants pod tokens in a stock path of that one world (the cross-talk check: only that world's checks may fail). `mutations.py` is the gate: it breaks one cut at a time and requires a named test to fail, each case in a private copy-on-write view of the tree (`--jobs N`, default 6; `--jobs 1` = one case at a time, in place, as before; `--verdicts FILE` writes the verdict and the catching test of every case); it writes `sink_hashes.json` (T-SINKHASH). Run it after
every merge of upstream into the stock sink files: `python -m openpilot.starpilot.sidepod.tests.isolation.mutations`.
The world refuses to start on a work tree with ANY uncommitted tracked file (`world.assert_clean_tree`, status read with `git status --porcelain --no-renames`, so a staged rename cannot hide a stock file behind a new name; staged-only edits and deletions count too). When the tests run in a `./dev` runtime copy, the checkout the copy was synced from must have no uncommitted tracked file at all (no exemption by name: `world.source_worktree`), and none of the copy's own dirty paths may carry a forbidden token; the copy itself is never clean, because its build rewrites tracked generated files (`acados_ocp_long.json`, the `c_generated_code` Makefile and `.c`, locationd `car` / `pose` sources, the committed `.so` / `.a` / `.o`). In a plain checkout accepted are only tracked build products by name (`.so`, `.so.N`, `.a`, `.o`) and the tracked replay binary `openpilot/tools/replay/replay` when it is deleted (not when it is modified). Reason: the stock manager's start runs `git update-index --refresh`, which prints the PATH of every edited tracked file into the terminal, launch log and boot log, and a world on uncommitted code would certify code that is not committed. The mutation gate alone sets `SIDEPOD_WORLD_DIRTY_OK=1` because it edits tracked files on purpose. Commit or stash first.

## Rules fixed by the second review (2026-12-13)

- **Process identity** (`pod_isolation.pid_is_pod`, used by proclogd; rules of the third check, 2026-12-13): a non-empty readable environment of a
  live process decides (marker or not). ONLY "pod" answers are remembered, by (pid, start time); "stock" is worked out again at every sample (between
  fork and exec a child has its parent's environment and the same start time as after the exec, so a remembered "stock" hid nothing for the life
  of the process: the supervisor's own row was listed in all procLog messages of one run). A process with NO readable environment (a zombie, a
  process in the middle of exiting, an empty or unreadable environment: `env -i`, kernel thread, another user) is pod when its stat names a pod
  executable (`native_names`) or its PARENT chain reaches a pod process; otherwise stock (`env -i` under a stock parent is still listed). A
  remembered pod answer survives the zombie state, so a crashed pod process never appears under its name. Residual: a zombie re-parented to pid 1
  with an unknown name is stock; a pid reused within one clock tick is misread (negligible on a device).
  The WORLD proves it with an ancestry record that does not depend on the logged rows (review rpl4 item 2: a compare by parent chain inside one
  message misses a transient or zombie GRANDCHILD whose parent row was correctly filtered, and the children of a RESTARTED supervisor):
  `tests/isolation/helpers/procwatch.py` samples `/proc` every 10 ms over the whole run, treats every process whose command line names
  `sidepod.supervisor` as an instance (restarts included) and records each descendant with its start time; `test_world.pod_family_rows` fails on any
  logged procLog row (pid and start time) that is a recorded process. Positive controls: `helpers/podplant.py` plants a transient grandchild, a zombie
  grandchild and a child of a restarted supervisor; the world without the row filter must show each of them, the real one none (mutants X32-X35).
- **No `setproctitle` in the pod tree** (`test_static.test_proctitle_*`): `setproctitle` / `getproctitle` / the stock `Ratekeeper` (which calls
  `getproctitle`) rewrite the process title, which overwrites the memory `/proc/<pid>/environ` reads: the marker is gone and the pod process reads as
  stock (listed in procLog, not reaped). The test walks every product Python file of the pod package (imports, names, attributes, strings) and
  checks that the pod Python processes use `supervisor.pod_launcher`. Today no pod file uses any of them; pod daemons pace themselves with
  `time.sleep` and need no rate helper.
- **Orphan reaping** (`supervisor.reap_orphans`): only a process whose environment is READABLE and holds the marker, with parent 1, is killed.
- **Native names** (`pod_isolation.native_names`): derived from the pod tree (SConscript / Makefile targets, built libraries and ELF executables), not
  hand-kept; they feed the scrub table (`pod_isolation_gen.h`, regenerate after adding a native target; a test fails otherwise), the tombstone check
  and the forbidden-token scan.
- **Bootlog scrub, USB identity lines**: a line is dropped only on positive pod evidence for that device: a pod id pair or string, a port session
  that is open (from the pod's enumeration up to the port's disconnect, or up to the port's next enumeration: a `new ... USB device number` or
  `New USB device found` line), or an orphan `Product` / `Manufacturer` / `SerialNumber` run (a ring that starts inside an attach) in which some line
  of the same port shows pod evidence. A stock device's orphan identity lines (the panda's) stay.
- **Bootlog scrub, rules of the third check (2026-12-13)**:
  (a) a port session (from the enumeration up to the port's disconnect or next enumeration) is a pod's when ANY line of that port inside it shows
  pod evidence: the registry's id pair, a pod string, or a known serial. A pod recognised by its strings only (production ids not yet in the
  table) loses the whole enumeration block, like one recognised by ids. (b) The pod's product / manufacturer strings are matched in every form
  `pod_isolation.usb_string_forms()` derives from the registry (as is, spaces as underscores: `usb-Rockchip_pppilot_side_pod_<serial>-if00`,
  spaces as dashes), case-insensitively; the C++ table is generated from it. (c) KNOWN SERIALS: podlogd writes every serial named by a
  podLinkState message to `<pod root>/known_serials` (one per line, append-only, kept across restarts, written whether or not a grant exists) but
  ONLY a value in the SoC-serial format (`pod_isolation.is_pod_serial`: podd takes the serial from the device tree / `/proc/cpuinfo`, 16 hex digits on
  a Rockchip SoC; accepted: 10 to 23 ASCII letters and digits, both kinds, at least 5 different characters; review rpl4 item 1: a short or word-like
  value such as "000000" or "device" would otherwise drop the kernel's `[0.000000]` lines or every USB line);
  bootlog reads it (`POD_LOG_ROOT`, else the pod root of the device / PC), re-validates every line with the same rule (a bad line is ignored) and
  passes it to `scrub`: any line that contains a known serial as a WHOLE TOKEN (bounded by non-alphanumeric characters or the line ends, never a
  substring; case-insensitive) is a pod line. A `Product` / `Manufacturer` / `SerialNumber` line with no enumeration earlier in the
  text (a ring that starts inside an attach) is also dropped when an earlier line of the same port, back to the port's last disconnect or
  enumeration, shows pod evidence. STATED RESIDUAL: a ring whose only pod line is a `SerialNumber:` (or `Manufacturer: Rockchip`) line of an
  UNKNOWN serial, with no pod evidence on that port before or after it, is kept: the serial of a pod that never reached podLinkState on this
  device (first power-up, a swapped pod, `known_serials` deleted) can then be readable in the bootlog of that one boot. Lines that the pod only
  causes, with no identity (retries, port resets, a numpy segfault of `python3`), pass by design.
- **modeld**: the hook is resolved once at initialisation (`pod_isolation.resolve`); an absent pod package is cached as absent. Measured on this PC,
  preference off, 5000 frames: before, first frame 150-190 ms (package present) and 76-88 us per frame (package absent); after, init 190-220 ms once
  outside the loop, first frame 0.03-0.05 ms, 0.3-0.5 us per frame (present) and 0.16-0.2 us (absent).

## W-DIFF, the lane-change scene (measured, pinned by `tests/isolation/test_lane_change_diff.py`)

The real stock `DesireHelper` through the real hook over a scripted lane change (30 m/s, auto lane change, left blinker, 160 frames of 50 ms). The owner has
ruled (2026-12-13): "Its about not adding more uploaded data. Changed paths and other similar changed data is expected." Changed VALUES of stock
messages are allowed; the test keeps asserting that no field and no message type is added (`test_no_pod_state_adds_a_field_or_a_frame...`, and the
world's event-type sets).

- Preference off (any pod verdict), preference on with a free zone, with no pod on the side (`disconnected`, not calibrated), or with nothing but
  stale messages: every stock output is content-identical to the stock fork's (pod package absent).
- Preference on, a pod on the left whose calibration is not measured (NO_VIEW: the automatic lane change is held back; one the driver steers goes
  ahead): exactly these outputs differ (frames of 160): `modelV2.meta.laneChangeState` (130), `modelV2.meta.laneChangeDirection` (60), the
  `laneChangeAssistWire` bytes (149) and `desire` (70). Before this rule an uncalibrated pod left every stock output identical.
- Preference on, left zone occupied and measured: exactly these outputs differ (frames of 160 in which they differ): `modelV2.meta.laneChangeState`
  (130), `modelV2.meta.laneChangeDirection` (60), the `laneChangeAssistWire` bytes, i.e. the phase blindspotBlocked instead of waitingForDelay (149),
  and `desire`, an INPUT of the driving model (70). Downstream, not replayed because the driving model and the controls are not in the scene: the
  modelV2 path / action, controlsState / carControl and the alert shown from the lane-change phase differ as a consequence. A later change of
  this list fails the test and must be written here.

## Pod entry points

`podlogd`, `podtrackd` (through `entry_podtrackd`), `podcalibd` (through `entry_podcalibd`), the supervisor and the inspector refuse to start without `SIDEPOD_PROC=1`. By hand:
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
- [ ] **D7** Disk: fill /data to the stock floor, drive with pods. Pass: the pod tree grows to 36 GB while the stock deleter removes its oldest routes;
  free space stays above 7 % + 1 GiB; video stops when the grant stops.
- [ ] **D8** Sentry: DSN pointed at a capture server; pod crash and stock crash. Pass: only the stock crash arrives (Q4 default).
- [ ] **D9** CPU and memory of supervisor + podlogd on the comma, onroad. Pass: recorded; no stock process misses its rate.
- [ ] **D10** A device that ran the first implementation: remove old `crash/` files and legacy pod files in stock segment folders by hand before its
  next upload. Pass: the scan over `log_root()` is clean.
- [ ] **D11** Production USB ids, strings and hub: enter into the registry (`common/pod_isolation.py`), regenerate the header
  (`python common/pod_isolation.py --emit-header > common/pod_isolation_gen.h`), rerun D1, D2, D5. Pass: green.

- [ ] **D12** (review 2) `procLog` stock rows against `ps -eo pid,stat,comm` taken at the same moment, onroad: every stock process is a row (no stock
  row missing, none renamed), a pod process is not. Then `kill -SEGV` podlinkd and a Python pod daemon and read the next procLog before the
  supervisor reaps them: no row under a pod name (the zombie rule, `pod_isolation.pid_is_pod`).
- [ ] **D13** (review 2) A real kernel text from a crash of a pod Python daemon inside `libpodtrack.so`, an OOM kill of a pod process and the
  audit lines of both, from `journalctl -k` and the pstore: add them to the scrub corpus. Pass: T-SCRUB green, no pod library or executable name
  left (`pod_isolation.native_names`, derived from the pod tree).
- [ ] **D14** (review 2) First-frame timing of modeld on the device with the preference off and with the pod package present: no stall in the first
  frames (the hook is resolved at initialisation by `pod_isolation.resolve`), `modelExecutionTime` and the frame drop counters unchanged against a
  build without the hook. Pass: recorded in the design document.
- [ ] **D15** (review 2) Run the scan over every log root the device can use, not only `log_root()`: the NVMe-fallback root and the konik root
  (`openpilot/starpilot/connect/provider.py`), and the `crash/` and `boot/` folders of each.
- [ ] **D16** (review 2) Scan the segment that the device was writing when it was powered off (a truncated `.zst` / `.bz2`) with a tolerant decoder
  that scans what decodes and reports the rest. The PC scanner (`scan.py`) FAILS on a file it cannot decode to its end; a truncated live file on the
  device is scanned by what is readable and its undecodable tail is listed, never skipped.

Side effect of the USB cut to remember at D5 and D11: the development ids of the registry (`2207:0020`, Rockchip's generic gadget id) hide ANY stock
device that carries them from `deviceState.usbState` (the stock `get_usb_state` skips it as a pod; the kernel lines of such a device are scrubbed too).
The production ids and strings of D11 replace them.

## Before any device test (updated 2026-12-13: the branch builds on the device)

HISTORY: the committed aarch64 `system/loggerd/loggerd` and `bootlog` (built 2026-12-06) contain none of the isolation code (none of the marker
strings of `tests/isolation/release_markers.py`), and the file `prebuilt` was tracked, so `launch_chffrplus.sh` skipped `build.py` and a device
that checked out the branch ran the old binaries and logged pod data into the stock sinks. NOW (owner decision 2026-12-13, "build it on the comma like
the comma does its own builds"): the `sidepod` branch is a SOURCE-BUILD branch. It tracks no `prebuilt` and none of the stale products (`loggerd`,
`bootlog`, `encoderd`, `liblogger.a`, `libcommon.a`, `libparams_c.so`, `libcereal.a`, `libsocketmaster.a`); the device builds them with the stock
path (`launch_chffrplus.sh` -> `build.py` -> scons). How, why the products had to go (scons calls a restored stale file up to date) and what a failed
build does: `sidepod/BUILD.md`. A start-up guard (`sidepod/isolation_guard.py`) makes the pod supervisor refuse to start any pod process when
`loggerd` or `bootlog` lack the marker strings, so a device that somehow runs stale stock binaries produces no pod data.

On the device, after the first start of this commit (BUILD.md has the full steps and the exact commands):
1. `prebuilt` must not exist; the build ran (spinner, no "failed to build" screen).
2. `loggerd`, `bootlog` and `podlinkd` carry their markers (`strings <binary> | grep -c -e /tmp/podlogmessage -e SIDEPOD_PROC` is non-zero; `strings
   bootlog | grep -e known_serials -e 'scrub error'` finds both), `libpodtrack.so` exists, `python3 openpilot/cereal/services.py | diff - openpilot/cereal/services.h`
   prints nothing; the same as one command: `SIDEPOD_DEVICE_RELEASE=1 python3 -m pytest openpilot/starpilot/sidepod/tests/isolation/device_release -q`
   (the group is not in the default suite; it fails on a stale or missing binary, on an existing `prebuilt`, on a tracked stale product).
3. With the pod preference on, `/data/media/0/podlog/log/supervisor_refused.log` must not exist (the guard's refusal line).
4. `tests/isolation/` default suite on the device (or the PC) is green, then the device checks D1 to D16 below. Only then connect the device to the real
   comma connect. After any later update or `git checkout`, repeat 1 and 2.

## Space budget and podlinkd's grant overshoot (third check, item 7)

The pod tree's limit is 36 GB (`POD_LIMIT_BYTES`; owner, 2026-12-23), in both disk states. The pods may displace stock recordings: the stock
deleter keeps its floor (10 % free) by deleting them as usual. Pod data yields before free space reaches the stock out-of-space alert: below
7 % + 1 GiB free (`yield_floor`) the oldest pod segments are deleted and nothing is granted. Segments of the drive in progress are deleted last.

podlinkd stops writing video only about 11 s after podlogd stops touching `<pod root>/.grant` (it reads the age once per second and uses a grace
period), and up to about 29 s if the clock steps back. That code is not part of this work package (`sidepod/podlinkd/**` is another agent's), so
podlogd reserves the overshoot instead: `OVERSHOOT_BYTES` = 30 s at the largest `linkBudgetKbps` (320000 kbit/s = 40 MB/s): 1.2 GB. It is added to the
margin above the stock floor (the limit falls to G when `free < stock floor + margin + overshoot`) and to the free space a grant needs
(`free >= min free + overshoot`), so video still being written after the grant stops cannot take the disk below the stock floor. The tree's own cap
Q and share G may be exceeded by at most that overshoot until the next retention pass (2 s) deletes the oldest segments.

Also before shipping: the device binaries (`loggerd`, `bootlog`, `podlinkd`) are built on the device from the sources of the commit that carries this
file and verified (see "Before any device test"); nothing is committed.

## Open owner questions (the meantime behaviour is implemented, nothing else)

- Q3 (pod-driven lane-change block): `blockLaneChange` stays as it is (default off); with it on, the pod can add a block to a stock lane-change
  decision. No code change.
- Q4 (other destinations): no pod crash goes to Sentry; the usage-stats collector skips `SidePod*` settings.

## USB activity record (dry run)

`podlogd` writes `usb.<k>.jsonl` into the pod segment directory (same tree and rotation as `podlog.<k>.zst`, so it is never in the stock log root and the
stock uploader does not see it). It holds podlinkd's link events, the kernel's USB lines for the pods' ports (read from the world-readable `/dev/kmsg`,
filtered to the pods) and the pod devices' sysfs state; the bootlog scrub is unchanged. Format and budget: `podlog/usbevents.py`.
