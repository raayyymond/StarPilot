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

## What the PC cannot show (see the report of the work that wrote this file)

No aarch64 toolchain: the committed `loggerd`/`bootlog` could not be rebuilt here and the on-device build was not run. The closest proxy is a
host scons build of the pod targets from a clean clone of the commit (`podlinkd`, `libpodtrack.so`, `loggerd`, `bootlog`), done and listed in the
commit message.
