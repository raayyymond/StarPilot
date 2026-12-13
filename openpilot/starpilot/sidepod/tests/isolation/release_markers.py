"""The device binaries that must carry the upload-isolation code, and for each the strings that only that code compiles in (literals on purpose: the
proof must not import the registry it checks). `sources`: where each marker literally appears in the repository (checked by
`test_static.test_release_markers_exist_in_the_isolation_sources`, so a renamed string fails there and the device check never goes silently blind).
"""
DEVICE_BINARIES = [
  # loggerd: the pod log socket routing of common/swaglog.cc (hw.h) and the services.h table that does not log pod services
  {"path": "system/loggerd/loggerd", "tracked": True, "markers": ["/tmp/podlogmessage", "SIDEPOD_PROC"],
   "sources": ["common/pod_isolation_gen.h"]},
  # bootlog: the text scrub and its known-serials list
  {"path": "system/loggerd/bootlog", "tracked": True, "markers": ["[scrub error]", "known_serials", "/tmp/podlogmessage"],
   "sources": ["common/pod_isolation.h", "common/pod_isolation_gen.h"]},
  # podlinkd: built on the device (not committed); the refusal to start without the marker and the pod log socket
  {"path": "starpilot/sidepod/podlinkd/podlinkd", "tracked": False, "markers": ["refusing to start without SIDEPOD_PROC=1", "/tmp/podlogmessage"],
   "sources": ["starpilot/sidepod/podlinkd/main.cc", "common/pod_isolation_gen.h"]},
]
