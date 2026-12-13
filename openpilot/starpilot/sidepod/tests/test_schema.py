"""Side-pod cereal schema and service table: every service builds, round-trips and is registered as designed."""

import pytest

from openpilot.cereal import custom, log, messaging
from openpilot.cereal.services import SERVICE_LIST, QueueSize

# service -> (Event ordinal, should_log, frequency, qlog decimation, queue size)
DESIGN = {
  "podLinkState": (154, True, 2., 1, QueueSize.SMALL),
  "podFrame": (155, True, 80., None, QueueSize.SMALL),
  "podDetections": (156, True, 80., None, QueueSize.MEDIUM),
  "podLanes": (157, True, 80., None, QueueSize.BIG),
  "podImu": (158, True, 100., None, QueueSize.MEDIUM),
  "podEncodeIdx": (159, True, 80., None, QueueSize.SMALL),
  "podTracks": (160, True, 20., 20, QueueSize.MEDIUM),
}

STAMPED = ("podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx")


def _populate(name, msg):
  if name == "podLinkState":
    state = msg.podLinkState
    state.version = 1
    pods = state.init("pods", 2)
    for i, pod in enumerate(pods):
      pod.slot = i
      pod.serial = f"serial{i}"
      pod.side = "left" if i == 0 else "right"
      pod.sync.state = "locked"
      pod.sync.offsetNs = -123456789012
      pod.sync.driftPpb = 21.5
      pod.sync.boundNs = 120000
      streams = pod.init("streams", 2)
      streams[0].kind = "detections"
      streams[0].total.p99Ns = 90_000_000
      streams[1].kind = "imu"
      streams[1].cam = -1
      pod.health.camFps = [20.0, 19.9]
      pod.init("cameras", 1)[0].position = "rear"
  elif name == "podFrame":
    msg.podFrame.frameId = 7
    msg.podFrame.sofPodNs = 2**63 + 5
    msg.podFrame.midExposureNs = 12345
    msg.podFrame.syncState = "holdover"
  elif name == "podDetections":
    dets = msg.podDetections.init("detections", 2)
    dets[0].cls = "parkedTwoWheeler"
    dets[0].kpX = [1., 2., 3., 4., 5.]
    dets[0].kpVisibility = [0.5] * 5
    msg.podDetections.donePodNs = 99
  elif name == "podLanes":
    lines = msg.podLanes.init("lines", 2)
    lines[1].kind = "roadEdge"
    lines[1].xs = [float(i) for i in range(1024)]
    lines[1].ys = [float(-i) for i in range(1024)]
  elif name == "podImu":
    msg.podImu.sampleNs = [1, 2, 3]
    msg.podImu.gyro = [0.1] * 9
    msg.podImu.accel = [9.8] * 9
  elif name == "podEncodeIdx":
    msg.podEncodeIdx.codec = "h265"
    msg.podEncodeIdx.segmentNum = -1
    msg.podEncodeIdx.fileOffset = 2**40
  elif name == "podTracks":
    msg.podTracks.init("tracks", 3)[2].id = 9
    msg.podTracks.right.state = "occupied"
    msg.podTracks.right.occupyingIds = [9]


@pytest.mark.parametrize("name", DESIGN)
def test_service_builds_and_round_trips(name):
  msg = messaging.new_message(name)
  assert msg.which() == name
  _populate(name, msg)
  with log.Event.from_bytes(msg.to_bytes()) as decoded:
    assert decoded.which() == name
    assert getattr(decoded, name).to_dict() == getattr(msg, name).to_dict()


@pytest.mark.parametrize("name", DESIGN)
def test_event_ordinal_and_service_entry(name):
  ordinal, should_log, frequency, decimation, queue_size = DESIGN[name]
  assert log.Event.schema.fields[name].proto.ordinal.explicit == ordinal
  service = SERVICE_LIST[name]
  assert (service.should_log, service.frequency, service.decimation, service.queue_size) == \
    (should_log, frequency, decimation, queue_size)
  assert not name.endswith("EncodeData")  # loggerd would treat it as an encoder


def test_new_ordinals_are_contiguous_and_unique():
  ordinals = [field.proto.ordinal.explicit for field in log.Event.schema.fields.values()
              if field.proto.which() == "slot"]
  assert len(ordinals) == len(set(ordinals))
  assert set(range(154, 161)) <= set(ordinals)


def test_custom_struct_ids_are_unique_and_explicit():
  names = ("PodLinkState", "PodFrame", "PodDetections", "PodLanes", "PodImu", "PodEncodeIdx", "PodTracks")
  ids = [getattr(custom, name).schema.node.id for name in names]
  assert len(set(ids)) == len(ids)
  assert all(i >> 63 for i in ids)  # `capnp id` always sets the top bit; derived ids would not collide, explicit ones do this


@pytest.mark.parametrize("name", STAMPED)
def test_raw_and_converted_stamps_kept(name):
  fields = set(getattr(custom, name[0].upper() + name[1:]).schema.fields)
  assert {"pod", "side", "syncState", "syncBoundNs", "stampBoundNs", "timeFlags", "timesConverted", "rxNs", "pubNs", "txPodNs", "txNs"} <= fields
  assert any(f.endswith("PodNs") for f in fields) and any(f.endswith("Ns") and not f.endswith("PodNs") for f in fields)


def test_zone_defaults_to_unknown_never_free():
  msg = messaging.new_message("podTracks")
  assert msg.podTracks.left.state == "unknown" and msg.podTracks.right.state == "unknown"
  assert list(custom.PodTracks.Zone.State.schema.enumerants)[0] == "unknown"
  assert "unknown" in custom.PodTracks.Zone.State.schema.enumerants


def test_loss_counters_and_stream_statistics_exist():
  loss = set(custom.PodLinkState.Pod.Loss.schema.fields)
  assert {"rtSeqGaps", "frameIdGaps", "auSeqGaps", "batchSeqGaps", "tickDiscontinuities", "crcErrors"} <= loss
  stream = set(custom.PodLinkState.Pod.Stream.schema.fields)
  assert {"count", "lost", "total", "link", "sofJitterStdNs", "sofJitterMaxNs", "rxJitterStdNs", "rxJitterMaxNs"} <= stream
  sync = set(custom.PodLinkState.Pod.Sync.schema.fields)
  assert {"offsetNs", "driftPpb", "tRefNs", "boundNs", "sigmaNs", "state", "bins"} <= sync
  bins = set(custom.PodLinkState.Pod.Sync.Bin.schema.fields)
  assert {"tBinNs", "downMinNs", "downT1Ns", "downCount", "upMaxNs", "upRxNs", "upCount", "accepted"} <= bins


def test_time_bound_terms_are_appended_only():
  # design 5.7: stampBoundNs / timeFlags appended after the last field of each stamped message; Sync gains three counters
  last = {"PodFrame": 23, "PodDetections": 21, "PodLanes": 21, "PodImu": 24, "PodEncodeIdx": 28}
  for name, n in last.items():
    f = getattr(custom, name).schema.fields
    assert f["stampBoundNs"].proto.ordinal.explicit == n + 1 and f["timeFlags"].proto.ordinal.explicit == n + 2, name
    assert f["stampBoundNs"].proto.slot.type.which() == "uint64" and f["timeFlags"].proto.slot.type.which() == "uint16", name
    msg = messaging.new_message(name[0].lower() + name[1:])
    body = getattr(msg, name[0].lower() + name[1:])
    assert body.stampBoundNs == 0 and body.timeFlags == 0  # a default message claims nothing: no bits, no calibrated terms
  sync = custom.PodLinkState.Pod.Sync.schema.fields
  assert {"modelViolations", "txRegressions", "eMapNs"} <= set(sync)
  assert [sync[k].proto.ordinal.explicit for k in ("bins", "modelViolations", "txRegressions", "eMapNs")] == [12, 13, 14, 15]


def test_review_fields_are_appended_with_their_conventions():
  pod = custom.PodLinkState.Pod.schema.fields
  assert {"effectiveConfig", "configBadOffset", "recording", "protocolMismatch", "daemonProtoVersion"} <= set(pod)
  assert pod["loss"].proto.ordinal.explicit == 27
  assert pod["effectiveConfig"].proto.ordinal.explicit == 28 and pod["daemonProtoVersion"].proto.ordinal.explicit == 32
  assert "midExposureValid" in custom.PodFrame.schema.fields and custom.PodFrame.schema.fields["midExposureValid"].proto.ordinal.explicit == 23
  stream = custom.PodLinkState.Pod.Stream.schema.fields
  assert {"totalValid", "linkValid"} <= set(stream)
  rec = set(custom.PodLinkState.Pod.Recording.schema.fields)
  assert {"active", "segment", "directory", "files", "queueDepth", "queuePeak", "dropped", "diskErrors", "partialWrites"} <= rec
  msg = messaging.new_message("podLinkState")
  st = msg.podLinkState.init("pods", 1)[0]
  assert not st.effectiveConfig.valid and not st.protocolMismatch and not st.recording.active


def test_absent_latency_and_unconverted_defaults():
  st = messaging.new_message("podLinkState").podLinkState.init("pods", 1)[0].init("streams", 1)[0]
  assert not st.totalValid and not st.linkValid      # a stream with no sample says so; readers must not show 0 ms
  frame = messaging.new_message("podFrame").podFrame
  assert not frame.timesConverted and not frame.midExposureValid          # unconverted until a publisher says otherwise
