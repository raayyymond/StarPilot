"""The device binaries that must carry the upload-isolation code, and for each the strings that only that code compiles in (literals on purpose: the
proof must not import the registry it checks). `sources`: where each marker literally appears in the repository (checked by
`test_static.test_release_markers_exist_in_the_isolation_sources`, so a renamed string fails there and the device check never goes silently blind).

Since the 'build on the device' change (sidepod/BUILD.md) NONE of them is committed: the `sidepod` branch is a source-build branch, the device builds
them from the checkout. `tracked` stays in the table (False everywhere) so a test can assert it.
"""
DEVICE_BINARIES = [
  # loggerd: the pod log socket routing of common/swaglog.cc (hw.h) and the services.h table that does not log pod services
  {"path": "system/loggerd/loggerd", "tracked": False, "markers": ["/tmp/podlogmessage", "SIDEPOD_PROC"],
   "sources": ["common/pod_isolation_gen.h"]},
  # bootlog: the text scrub and its known-serials list
  {"path": "system/loggerd/bootlog", "tracked": False, "markers": ["[scrub error]", "known_serials", "/tmp/podlogmessage"],
   "sources": ["common/pod_isolation.h", "common/pod_isolation_gen.h"]},
  # podlinkd: the refusal to start without the marker and the pod log socket
  {"path": "starpilot/sidepod/podlinkd/podlinkd", "tracked": False, "markers": ["refusing to start without SIDEPOD_PROC=1", "/tmp/podlogmessage"],
   "sources": ["starpilot/sidepod/podlinkd/main.cc", "common/pod_isolation_gen.h"]},
]

# Repository-root relative paths that the `sidepod` branch must NOT track (they are produced by the on-device build; a tracked copy would be restored by
# a git checkout over the freshly built file and scons would call it up to date: BUILD.md, "Why the stale binaries are removed"). `prebuilt` is the flag
# that makes the stock launcher skip the build; the rest are the committed aarch64 products of 2026-12-06 whose sources changed afterwards.
UNTRACKED_ON_THIS_BRANCH = [
  "prebuilt",
  "openpilot/system/loggerd/loggerd",
  "openpilot/system/loggerd/bootlog",
  "openpilot/system/loggerd/encoderd",
  "openpilot/system/loggerd/liblogger.a",
  "openpilot/common/libcommon.a",
  "openpilot/common/libparams_c.so",
  "openpilot/cereal/libcereal.a",
  "openpilot/cereal/libsocketmaster.a",
  # the two message-library .so of the device round (R8; our own stale binaries, the fork tracks only the two .a files, which stay as the fork has them): the
  # release build rebuilds them and ships them; the release deletes the .a files (build_release.sh:70)
  "msgq_repo/msgq/_ipc.so",
  "msgq_repo/msgq/visionipc/_visionipc.so",
  "sidepod_release.json",
]
