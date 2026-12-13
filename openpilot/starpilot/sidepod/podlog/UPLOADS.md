# Upload isolation: nothing pod-related reaches comma connect

Owner rule (2026-12-12): "comma connect uploads should be stock information only". Replaces POD_LINK_DESIGN D9 / 7.3 (pod files inside
loggerd's segment folders). Map of every path by which data leaves the device in this fork, and how each is closed.
Proof: `tests/test_upload_isolation.py` (real loggerd + fake pod publishers + podlog; negative controls).

## Pod tree
`/data/media/0/podlog/<route>--<segment>/` (PC: `~/.comma<prefix>/media/0/podlog`, env `POD_LOG_ROOT`), a sibling of the stock root
`/data/media/0/realdata/`. Holds `podlog.zst` (pod capnp events), `segment.json`, `pod_*.hevc|h264` (podlinkd, `--log-root`), `swaglog.txt`
(log lines of the pod stack). Directory names equal the stock segment of the same moment; podlog only LISTS the stock root.
Retention (podlogd): cap 16 GiB, oldest first, plus the stock deleter's floor (5 GiB and 10 % free); skips a directory podlinkd has
flock'ed; touches only `<route>--<n>` directories inside its own root; pauses writing if the disk is still tight.

## Paths and how they are closed
| path | what it can carry | closed by |
|---|---|---|
| loggerd rlog / qlog (`should_log`, `decimation` in `cereal/services.py`) | any service with should_log; qlog only with a decimation | every `pod*` service is `should_log=False`, no decimation; test iterates the table |
| uploader (`system/loggerd/uploader.py`) | files of route dirs under `Paths.log_root()` with the provider marker | pod data is not under that root; the listing is asserted stock-only |
| athenad `listDataDirectory`, `uploadFileToUrl(s)` | paths relative to `Paths.log_root()`; regex `DATA_PATH` forbids `..` and a leading `/`; `owns_recording` resolves symlinks and requires the path inside the root | pod tree is outside the root (`owns_recording`: `relative_to(log_root)` fails) and unreachable by `..`; tested |
| athenad `getMessage` (live read of any service) | any `SERVICE_LIST` entry | validator now excludes `pod*` (edit in athenad.py) |
| athenad `forwardLogs` (swaglog files in `/data/log`) and logMessage in rlog | log lines of every daemon, serials in `podlinkd` warnings | `logmessaged` diverts any line mentioning the pod stack to `<pod root>/swaglog.txt` (edit) |
| managerState (qlog), manager debug line | process names `podlinkd`, `podtrackd`, `podlogd` | manager filters pod names (edit) |
| procLog (qlog, decimated) | name, exe, cmdline of every process | proclogd skips pod processes (edit) |
| initData params / bootlog (`logger.cc`: `!(flag & DONT_LOG)`) | every Params key without DONT_LOG | all SidePod* keys are `DONT_LOG` (`SidePodPreferences`, `SidePodCalibration`, `SidePodCalibrationReset`, `SidePodMountOverride`, `SidePodImuOnlyZones`) |
| Sentry / Bugsink (`system/sentry.py`, tombstoned) | tag `daemon` = process name, traceback, exe path, newest qlog | NOT closed (crash of a pod process names it); qlog attachment is clean. See report |
| bootlog (`journalctl -b`, `/tmp/launch_log`) | journal text incl. process names | NOT closed |
| `starpilot/analytics` usage stats (stats.firestar.link) | Params that have a settings row | no SidePod* settings row exists; keep it so |
| Galaxy diagnostic bundle (user-initiated, Discord / log relay) | `ps` command lines, journals | NOT closed; user-initiated, not comma connect |
| Galaxy HTTP (local, session-guarded) | recordings under `Paths.log_root()`, crash dir, starport logs | pod tree not served; `/api/sidepod/*` takes route names only |
| sentry mode notifications | camera JPEGs of parked events | unrelated to pods |
