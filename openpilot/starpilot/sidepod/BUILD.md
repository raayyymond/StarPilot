# Building the `sidepod` branch on the comma

Owner decision 2026-12-13: "Let's build it on the comma like the comma does its own builds already." The `sidepod` branch is therefore a
SOURCE-BUILD branch: it carries no `prebuilt` flag and none of the committed aarch64 products that the pod work changes the sources of. The device
builds them from the checkout with the stock path described here. Everything below is read from the code (file:line, this branch) unless marked
*(inferred)*. Nothing here could be run on a device from the PC (no aarch64 toolchain, no device attached).

## How a comma builds this fork from source today

| Question | Answer |
|---|---|
| Trigger | `launch_chffrplus.sh:182-186`, at every start of the launcher (boot, or restart after an update): `cd openpilot/system/manager; if [ ! -f "$DIR/prebuilt" ]; then ./build.py; fi; ./manager.py`. The flag file `prebuilt` is the ONLY switch. |
| What an update does | `system/updated/updated.py:867` runs `git checkout --force -B <branch> <commit>` in an overlay whose lower dir is the running checkout (`:259`); it runs no scons (no `scons` / `build.py` in the file). The build happens at the next launcher start, i.e. after the reboot into the new tree. *(inferred from the absence of a build step.)* |
| What it runs | `openpilot/system/manager/build.py:21`: `scons` in `BASEDIR`, then `scons -j4`, then `scons -j1` (each retry only after a failure: "building with all cores can result in using too much memory", `:19`). Before: `HARDWARE.set_power_save(False)` (`:15`), CPU affinity 0-7 on AGNOS (`:17`). After success: `os.sync()` (`:53`). `SConstruct:21`: default jobs = half the CPUs. `SConstruct:19`: `Decider('MD5-timestamp')`. |
| What scons builds for the pod work | `SConstruct:333-334`: `starpilot/sidepod/podlinkd/SConscript` (the `podlinkd` binary, links `libusb-1.0`) and `starpilot/sidepod/track/native/SConscript` (`libpodtrack.so`; `-Werror`, `-Wshadow` and fast-math removed, `-std=c++17`; the leaf test API `PODTRACK_TEST_API` only when `arch != comma_arm64`). Stock: `common/SConscript` (`libcommon.a`, `libparams_c.so`), `cereal/SConscript` (capnp code to `cereal/gen`, `services.h` from `services.py`), `system/loggerd/SConscript` (`loggerd`, `encoderd`, `bootlog`), pandad, camerad, modeld, ui, native libs. |
| Where the output goes | In the source tree next to the sources (e.g. `openpilot/system/loggerd/loggerd`, `openpilot/starpilot/sidepod/podlinkd/podlinkd`); signatures in `.sconsign.dblite` at the repo root (git-ignored); a compile cache `CacheDir('/data/scons_cache')` on a comma (`SConstruct:256-258`, 2 GB limit), keyed by the inputs, so a repeat build of unchanged inputs restores files from the cache. |
| How long | The repo states no time (searched `docs/`, `README.md`, `RELEASES.md`, the build scripts). Unknown; not measured. The first build on a device that never built this tree compiles everything *(inferred: see the experiments below)*. |
| What the UI shows | `build.py:12-13` opens the stock spinner (`common/spinner.py` -> `system/ui/spinner.py`) at 0 %; scons prints `progress: N` lines (`SConstruct:372-384`), `build.py:34-37` feeds them to the spinner. No pod-specific screen. |
| When the build fails | `build.py:55-64`: the spinner is closed and `TextWindow("openpilot failed to build ...")` shows the scons error text with a "Reboot" button (`system/ui/text.py:66-73`: on a device the button calls `HARDWARE.reboot()`); `build.py` blocks in `wait_for_exit` (`common/text_window.py:31-35`) until the button is pressed, then `exit(1)`. With `CI` set (`build.py:61`) or when the text window cannot start (`text_window.py:9-14`, `text_proc` None: `wait_for_exit` returns at once) it exits 1 immediately. `launch_chffrplus.sh` has no `set -e`: after `build.py` exits 1 it still runs `./manager.py` (`:186`) until the reboot lands. After the reboot the build is retried (scons is incremental). |
| What `prebuilt` changes | With the file present the launcher skips `build.py` completely (`launch_chffrplus.sh:183`): the device runs whatever binaries the checkout holds. `common/version.py:34-46`: with the flag, `is_dirty` does not run the `git diff-index` check. `fast_update.py:305` accepts only prebuilt revisions for Fast Update. The release tooling sets it after a build (`tools/release/build_release.sh:78`, `scripts/laptop_device_build.sh:627`, `scripts/starpilot_build_flow.sh:45`); nothing on this branch sets it. `prebuilt.json` (the receipt, checked by CI only on the release branches, `.github/workflows/tests.yaml:51`) is left in place; it does not affect start-up. |

How the fork's other branches came by `prebuilt` and binaries: `git log` shows `0caa2f83cc` (2026-11-21) "Build device artifacts for the merged tree and
mark the branch prebuilt" and `5b1f5a020a` (2026-12-06) "Build device artifacts for the merged tree": the owner's other branches are built in upstream's ARM64
container (`scripts/laptop_device_build.sh build`, QEMU on x86) and committed with the flag. `origin/dev` and the upstream-style release branches are
prebuilt branches; this branch is not.

## Why the stale binaries are removed (evidence)

Question: with `prebuilt` absent, does scons rebuild a committed binary whose sources changed? Experiment (`Decider('MD5-timestamp')` as in
`SConstruct:19`, SCons 4.5.2, a one-rule SConstruct; reproduced by the last three tests of `tests/isolation/test_source_build.py`):

| State | Result |
|---|---|
| E1: committed (stale) target present, NO `.sconsign.dblite` (fresh clone) | rebuilt |
| E2: DB present, source edited | rebuilt |
| E3: DB present, source unchanged, the target replaced by a stale file (what `git checkout` / the updater's overlay does to a tracked product) | `scons: '.' is up to date`: the STALE FILE STAYS |
| E4: as E3, source mtime changed, same content | up to date, stale file stays |
| E5: DB present, source changed AND a stale target restored | rebuilt |
| E6/E7: the build action FAILS | the target is deleted (scons removes a target before running its action) and scons exits 2; targets scons never reached (it stops at the first error) keep whatever file was on disk |

So a committed product is safe only on a device with no signature DB; on a device that has built this tree before, any later `git checkout`/update
that restores the committed binary leaves a stale file that scons calls up to date, and after a failed build every product that was not reached stays
as committed. `launch_chffrplus.sh` then starts the manager (see "When the build fails"). The repo's own test harness records the same behaviour:
`tests/isolation/hostbin.py` ("scons would call the restored device binary up to date").

Therefore the branch no longer tracks (`git rm --cached`, files left in a working tree are ignored by git):

| Removed from the index | Why |
|---|---|
| `prebuilt` | the flag that skips the build |
| `openpilot/system/loggerd/loggerd`, `bootlog` | the binaries that carry the isolation code (pod log socket routing, text scrub); built 2026-12-06 without it |
| `openpilot/system/loggerd/encoderd`, `liblogger.a` | same directory, same sources changed (`logger.cc`, `encoderd.cc`); `loggerd`/`bootlog` link `liblogger.a` |
| `openpilot/common/libcommon.a`, `libparams_c.so` | `swaglog.cc` / `hw.h` (the pod log routing) is compiled into `libcommon.a`; `params_keys.h` gained the `SidePod*` keys, which the Python side loads through `libparams_c.so` (a stale one cannot know them) |
| `openpilot/cereal/libcereal.a`, `libsocketmaster.a` | `custom.capnp`, `log.capnp`, `services.py` changed; the generated `cereal/gen` is no longer tracked (`1bf82a631c`) so a rebuilt `loggerd` must not link a stale capnp library |

Other tracked aarch64 products (pandad, camerad, replay, msgq and opendbc libraries, the native UI and audio libraries, the vendored pulseaudio and
bluealsa binaries, the model pickles) are NOT touched: their sources are not isolation relevant, a stale one runs the stock code it was built from, and
`pandad`/`camerad` link their own copy of the older static libraries. If scons rebuilds them they relink against the new libraries.

Device-built files that are now untracked are git-ignored already (`*.a`, `*.so`, `loggerd/.gitignore`) except `podlinkd`, which `.gitignore` now
names (marked SIDEPOD). A rebuild on the device therefore does not make the tree dirty because of these files; the other still-tracked products
(pandad, camerad, ...) are rewritten by a rebuild and make the tree report "dirty" (`common/version.py:46`, `manager.py:134`: the `CLEAN` env marker is not set, the dirty flag goes
into log metadata). *(inferred)*

## The guard (does not depend on procedure)

`sidepod/isolation_guard.py`, called by `supervisor.main` before any pod process is started: it reads `system/loggerd/loggerd` and
`system/loggerd/bootlog` and requires the marker strings that only the isolation code compiles in (the same strings as
`tests/isolation/release_markers.py`; a test keeps both lists equal). If a binary is missing or lacks one, the supervisor starts NO pod process
(`podlinkd`, `podlogd`, `podtrackd`: nothing that could produce pod data), writes one line with the reason to `<pod root>/log/supervisor_refused.log`
(`/data/media/0/podlog/log/` on a device), to the supervisor's stdout (`.../log/stdout.log`) and to the pod log socket (lost, `podlogd` is not
running), and idles (it does not exit: the stock manager would respawn it every 5 s, `stock_api.py` `RESTART_AFTER_S`). `podlinkd` has its own
check (refuses to start without `SIDEPOD_PROC=1`). Stock start-up is not changed.
Test hook: `SIDEPOD_STOCK_ROOT` points the check at another `openpilot/` tree (unset on a device).

## What the owner does on the comma for the first device run

1. Put this branch's commit on the device (checkout or the usual branch switch). If the device has built an older tree before, its `.sconsign.dblite`
   stays: that is fine now, because the stale products are not in the commit. Make sure the file `prebuilt` is gone: `ls /data/openpilot/prebuilt` must say
   "No such file" (a checkout of this commit removes it; `rm -f` it if a device-side build script created one).
2. Reboot. The launcher runs `build.py`: spinner with a percentage. Wait for the manager to start. If the screen shows "openpilot failed to build",
   do not press Reboot yet: the text is the scons error; send it back. (Pressing Reboot retries the build.)
3. Verify (SSH, in `/data/openpilot`), all must hold:
   - `test ! -e prebuilt && echo ok`
   - `for f in openpilot/system/loggerd/loggerd openpilot/system/loggerd/bootlog openpilot/starpilot/sidepod/podlinkd/podlinkd; do echo $f; strings $f | grep -c -e /tmp/podlogmessage -e SIDEPOD_PROC; done` (non-zero for all three) and `strings openpilot/system/loggerd/bootlog | grep -e known_serials -e 'scrub error'` (both found);
   - `ls openpilot/starpilot/sidepod/track/native/libpodtrack.so`;
   - `python3 openpilot/cereal/services.py | diff - openpilot/cereal/services.h` prints nothing;
   - `SIDEPOD_DEVICE_RELEASE=1 python3 -m pytest openpilot/starpilot/sidepod/tests/isolation/device_release -q` (needs pytest on the device; otherwise the `strings` lines above are the same check);
   - after the pod preference is switched on: `ls /data/media/0/podlog/log/` must NOT contain `supervisor_refused.log`.
4. Only then connect the comma to the real comma connect and run the device checks D1-D16 of `podlog/UPLOADS.md`.
5. After any later update or `git checkout` on the device, repeat step 3 (the guard also refuses to run the pod software on stale binaries).

## What the PC showed, and what it could not

Done on the PC (2026-12-13, clean `git worktree` of commit `dd37e6aa5c`, host x86_64, `scons -j6 --cache-disable`, about 2 minutes):
`podlinkd`, `libpodtrack.so`, `loggerd`, `bootlog` (and `libparams_c.so`, the msgq extension modules, `services.h`, `cereal/gen`) build from scratch;
the three binaries carry their marker strings; `SIDEPOD_DEVICE_RELEASE=1 pytest tests/isolation/device_release` passes (6 tests) in that clone, and
`test_source_build.py` / `test_binary_guard.py` pass there (git state, scons behaviour, guard, supervisor end to end).

NOT shown, because there is no aarch64 toolchain and no device:
- The aarch64 build itself. On a comma `SConstruct:188-189` selects `clang`/`clang++` and `-Wshadow` (the PC uses g++ with `-Wshadow=local`, `SConstruct:144`); every
  stock and pod target is compiled with `-Werror` (`SConstruct:143`; `libpodtrack` removes `-Werror` and `-Wshadow`, `track/native/SConscript`). A clang-only or
  full-`-Wshadow` warning in `podlinkd/*.cc` or the vendored `link/*.hpp` fails the device build; the PC cannot see it (a g++ `-Wshadow` try stopped in stock `msgq`
  code first, which proves nothing about podlinkd). Nothing on this branch makes the device skip a failing target silently: see "When the build fails".
- `podlinkd` links `libusb-1.0` through the vendored `libusb` package (`SConstruct:63`, `_resolve_lib`); present on the device as it is for pandad *(inferred)*.
- `driving_warp_*_tinygrad.pkl` are tracked, but `modeld/SConscript:98` builds them with `compile_warp.py` (`DEV=QCOM`) unless the file is up to date for scons; on a device without
  a signature DB scons runs that step (the `dm_warp` / `dmonitoring` files are only verified, `preserve_stock_artifact`). Stock behaviour of a source build; time and success unknown.
- Pod Python code on the device image: `numpy`, `zstandard` are in `pyproject.toml`. `podinspect/render.py:40` imports `av` lazily; `pyproject.toml:79` excludes `av` on aarch64,
  so decoding pod video for the inspect view cannot work on the comma (not part of the build; the pod stack itself does not import it).
- Running the guard on a real `AGNOS` `/proc` and the 11 s / 29 s grant overshoot are device-only (see UPLOADS.md D1-D16).
- The `world` tests (`tests/isolation/test_world.py`; worlds side by side, see `podlog/UPLOADS.md`) are timing sensitive: on a loaded shared machine (load average 12) a few of them (procLog row comparison, ancestry sampler,
  canaries) fail on one run and pass on the next; the failures seen did not repeat in isolation.

## The prebuilt release (package R8)

`sidepod` stays the source-build branch. A generated, squashed branch `sidepod-release` (or `sidepod-staging`) carries the compiled products, `prebuilt`, the
receipt `prebuilt.json`, `sidepod_release.json` and the firmware slot `openpilot/starpilot/sidepod/firmware/`.

| Item | Rule |
|---|---|
| Build | on the bench comma, from a tag: `tools/release/build_sidepod_release.sh --tag sidepod-vX.Y.Z --out <empty dir> [--firmware-dir D] [--panda-cert F]`; any machine: add `--dry` (skips scons, mapd staging, vendor checks, device facts; a dry output is never publishable) |
| Release switch | `sidepod_release.json` (`sidepod/release.py: is_release()`), NOT `prebuilt` (`starpilot_build_flow.sh:45` also creates it on development builds). It records the release tag, source commit, build id, build facts, the pinned (placeholder until R1/R6) pod application and pod OS versions and the sha256 of the products and of `pod_versions.json` |
| Development switches | read only through `release.dev_env()` / `dev_environ()`; ignored whenever the file is present (valid or not). The allow-list with classes is `tools/release/sidepod_release_policy.json`; `tests/isolation/test_release_content.py` plants every item and requires the gate to fail |
| Message-library products | the two `.a` stay tracked as the fork has them (fork base tracks only those) and the release deletes them; the two `.so` (our stale binaries) are untracked and the release ships freshly built ones. A device checkout that already has `prebuilt` skips the build (`launch_chffrplus.sh:183`): rebuild once by hand after pulling |
| Firmware slot | `firmware/pod_versions.json` (placeholder until `--firmware-dir` supplies `podapp.pab`, `podos.json`, ...); the gate checks the bundle against its manifest and the receipt covers every file |
| Install | users install from the OWNER'S FORK URL: `starpilot/software/update_sources.py` rewrites only the official StarPilot origins (tested in `test_release_content.py`); the stock updater is not changed |
| Not done by the builder | pushing (it prints the command), anything on the Aura or the pod |
| Scanner scope | the gate catches the direct env-read forms used in reviewed code (aliases, `getattr`, copies, `dict()`, `**`, `.pyx`, per-read gating); it is not a defence against code written to hide a read |
| Dry builds | go to branch `sidepod-staging`, never `sidepod-release`; the fork base for the changed-file scan is `origin/dev` (`--fork-base` overrides) |
| Compile switch | the builder exports `SIDEPOD_RELEASE=1`; `SConstruct` turns it into `-DSIDEPOD_RELEASE`, which makes C++ `dev_getenv` inert and makes `podlinkd` refuse its test flags |

## Bench first run: development switches and tools (stripped from a release)

The first run of the whole chain with the real pod happens on the owner's comma from the side folder `/data/sidepod-wt`, under a private
`OPENPILOT_PREFIX`; our stack may write only there. Environment for such a run (all four paths under `/data/sidepod-wt/`):
`OPENPILOT_PREFIX=bench PARAMS_ROOT=$B/params LOG_ROOT=$B/realdata POD_LOG_ROOT=$B/podlog POD_CALIBRATION_DIR=$B/calibration`.

| Item | What | Release |
|---|---|---|
| `POD_CALIBRATION_DIR` | the calibration folder (default `/data/sidepod/calibration`), read in ONE place, `preferences.calibration_dir()`; `podtrackd`, `calibration.load` and the supervisor's `podlinkd --calibration-dir` all use it | read through `release.dev_env`: a release answers the default |
| test sessions | every pytest session gets a private pod log root AND a private calibration folder and fails at start if either effective one is the product location (`tests/podlog_guard.py`) | tests are stripped |
| `tools/bench_ego.py` | publishes a standing car (`carState`: speed 0, yaw rate 0, standstill, park) at 100 Hz; refuses to start without a non-empty `OPENPILOT_PREFIX` and in a release. `python -m openpilot.starpilot.sidepod.tools.bench_ego [--hz 100] [--seconds N]` | `sidepod/tools/` is stripped (policy path `bench-tools`) |
| `tools/bench_inspector.py` | the Galaxy page `#/sidepod` from a side folder on a chosen port against a chosen pod log root, no stock service touched (below) | stripped with `sidepod/tools/` |

Inspector from the side folder (run on the comma, look at it from the PC):

```
. /data/sidepod-wt/env.sh
$PY -m openpilot.starpilot.sidepod.tools.bench_inspector --port 8099 --pod-root $B/podlog --log-root $B/realdata --state-dir $B/inspector
# PC: ssh -L 8099:127.0.0.1:8099 comma      then open  http://127.0.0.1:8099/#/sidepod   (the password is in $B/inspector/password.txt, mode 0600, never printed)
```

It listens on 127.0.0.1 only, makes its own access record, pairing folder and parameter store (`PARAMS_ROOT`) inside `--state-dir`, forces `POD_LOG_ROOT` / `LOG_ROOT`
to the folders given, and passes stand-ins for the owners that would write to the stock `persist/starpilot` and the stock parameters (sentry notifications, FLM results,
pairing). On the comma every folder must be under `/data/sidepod-wt` or it refuses. **Pictures are not decoded on the comma** (no PyAV, no ffmpeg): the page then shows a
yellow note ("Camera pictures cannot be shown on this device ... open this page on the PC copy of the recording"), `GET /api/sidepod/capabilities` says
`video_decode: false`, and `frame.jpg` answers 501 `no_video_decoder`; health, timing, plots and the top-down view work. Run the same command on the PC against a copy of
the recording for pictures. Checked on generated data only (`tests/test_bench_inspector.py`); not yet run on the device.

## Tool gaps of the device (comma 4, found by running the build and the tests on it, 2026-12-14)

The device is aarch64 with clang only and a trimmed image. What is missing, and what the tree does about it (`tests/test_device_portability.py` keeps the
test code honest about the first three; the device round proves the rest):

| Missing on the comma 4 | What it broke | Handling |
|---|---|---|
| `g++` (only `clang++`; `c++` may be absent) | tests that compiled helper binaries with a literal `g++` (`tests/isolation/hostbin.py`: `test_scrub`, part of `test_world`) | every test compiles through `tests/cxx.py:cxx_command()` (`$CXX`, else `c++`, `g++`, `clang++`); a scan test fails on a hard-coded compiler name |
| PyAV (`av`; `pyproject.toml` excludes it on aarch64) | the inspector's video decode and the fake-route video encoder of `test_inspect_engine`, `test_inspect_http`, `test_inspect_podlog` | the inspector is a PC tool; nothing on the comma imports `av` (scan test); fixtures that need video skip with a reason (`make_fake_route`: `importorskip("av")`) |
| unprivileged PID namespaces (`unshare --user --map-root-user --pid --fork --mount-proc`: "Invalid argument") | each world of the world tests (`worldpool.py`) and `test_reap_orphans...` run inside one | `tests/isolation/pidns.py` probes once and the tests skip with the reason; the product's `supervisor.reap_orphans` uses `/proc/<pid>/stat` and the marker only (scan test); the mutation gate (`mutations.py`) needs namespaces and is a PC tool |
| `perf` | no profile of the tracker / podlinkd on the device | measure with `time.process_time`, `/proc/<pid>/stat` and the daemons' own counters (the `bench_*` scripts do); sampling profiles are a PC job |
| `/proc/<pid>/task/<tid>/children` (kernel built without `CONFIG_PROC_CHILDREN`) | `tests/isolation/test_registry.py` reads it to list a process's children | open item (not in the `cfix` branch): read children by scanning `/proc/*/stat` parents instead |
| `PODTRACK_TEST_API` in `libpodtrack.so` (not a missing tool: the device build omits it on purpose, `track/native/SConscript`) | tests calling `pt_test_*` symbols raised AttributeError | `tests/native_api.py` skips them with a reason; a scan test fails on an unguarded `pt_test_*` call |

Speed: the Python reference tracker core takes 5-8 s per cycle on the device, so files that run it long hit a per-file time cap. Markers `python_reference` and
`montecarlo` (tests/conftest.py) let a run select or deselect those files; nothing is deselected by default.

## Running the pod tests: namespace wrapper and merge proof (no lock)

- `tools/sidepod_test_ns.sh <command...>` runs the command in its own user + PID + mount namespace (`unshare --user --map-root-user --pid --mount --fork --kill-child
  --mount-proc`) with a private `/tmp` and `/dev/shm`, as your own uid (not root), with the `/mnt/*` entries removed from `PATH`. Inside it `supervisor.reap_orphans`
  (`supervisor.py:63-77`) sees only the run's own processes, the `/dev/shm` comparison of `test_podlinkd_grant.py` sees only the run's own files, the fixed `/tmp` paths are
  private, and everything (processes, mounts) is gone when the wrapper exits.
  **A wrapped run needs no `/tmp/sidepod_link.lock` and no `/tmp/sidepod_world.lock`**; several wrapped runs (also from different worktrees) may run at the same time.
  Proven 2026-12-16 (`rv_review_experiments/test-speed/`): the link files, `review_fixes`, `tests/isolation` without the world and the full pod package give the same counts
  inside as outside; two wrapped link-file runs side by side from two worktrees were both green and a planted pod orphan of one was neither seen nor killed by the
  other's `reap_orphans`.
- What the namespace does NOT isolate is CPU. The timing-sensitive steps (`test_podlinkd_review_fixes.py` at `-n0`, the link files, the soak) must not run beside
  another CPU-heavy job of your own proof; `tools/sidepod_merge_proof.sh` runs them first and alone and records the machine load.
- `tools/sidepod_merge_proof.sh` is the merge proof: clean environment, refuses a dirty tree, fixed steps (build; review_fixes; link files; full pod package; release tests
  and dry release build; isolation without the world; world twice; gate), one `proof_<head>.txt` whose last line is `PROOF PASS <head>` or `PROOF FAIL <head> <steps>`.
  It does not start while the CPUs it may use are busy (together over 25 %, or one of them over 50 %). `PROOF_ALLOW_LOADED=1` runs it anyway and the last line is then
  `PROOF LOADED <head>` (exit 6), never PASS: such a run is not a proof to push on.
  A failed step is never rerun by it.
- Exception: the world test and the mutation gate do NOT run inside the wrapper (they bring their own PID/mount namespaces) and still run under `/tmp/sidepod_link.lock` then `/tmp/sidepod_world.lock`.
  Reason (reproduced 2026-12-16): the gate keeps its scratch folders in `~/.cache/sidepod_gate`, shared by every gate of the user, and `mutations.clear_stale_runs` deletes the folder of a gate whose
  pid it cannot signal from its own PID namespace; a gate inside the wrapper is such a gate for any other gate on the machine (cases then end as "no verdict from the case process").
