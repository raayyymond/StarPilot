"""Side-pod cereal schema and service table: every service builds, round-trips and is registered as designed."""

import pytest

from openpilot.cereal import custom, log, messaging
from openpilot.cereal.services import SERVICE_LIST, QueueSize

# service -> (Event ordinal, should_log, frequency, qlog decimation, queue size)
# should_log is False and decimation None for every pod service: upload isolation (podlog/UPLOADS.md); podlog records them instead
DESIGN = {
  "podLinkState": (154, False, 2., None, QueueSize.SMALL),
  "podFrame": (155, False, 80., None, QueueSize.SMALL),
  "podDetections": (156, False, 80., None, QueueSize.MEDIUM),
  "podLanes": (157, False, 80., None, QueueSize.BIG),
  "podImu": (158, False, 100., None, QueueSize.MEDIUM),
  "podEncodeIdx": (159, False, 80., None, QueueSize.SMALL),
  "podTracks": (160, False, 20., None, QueueSize.MEDIUM),
  "podCalibration": (161, False, 4., None, QueueSize.SMALL),
}

STAMPED = ("podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx")


def _fill(builder, schema):
  """Set every field of a struct to a non-default value (recursively, lists of two elements)."""
  for fname, field in schema.fields.items():
    kind = field.proto.slot.type.which()
    if kind == "struct":
      _fill(getattr(builder, fname), field.schema)
    elif kind == "list":
      element = field.proto.slot.type.list.elementType.which()
      lst = builder.init(fname, 2)
      for i in range(2):
        if element == "struct":
          _fill(lst[i], field.schema.elementType)
        else:
          lst[i] = _scalar(element, field.schema.elementType if element == "enum" else None, i)
    else:
      setattr(builder, fname, _scalar(kind, field.schema if kind == "enum" else None, 0))


def _scalar(kind, enum_schema, i):
  if kind == "text":
    return f"text{i}"
  if kind == "bool":
    return True
  if kind == "enum":
    names = list(enum_schema.enumerants)
    return names[-1 - i]
  if kind in ("float32", "float64"):
    return 1.5 + i
  bits = {"int8": 7, "uint8": 255, "int16": 1000, "uint16": 65535, "int32": 70000, "uint32": 2**32 - 1}
  return bits.get(kind, 2**40 + i) + (0 if kind.startswith("u") else 0)


def _nonzero(value):
  if isinstance(value, dict):
    return all(_nonzero(v) for v in value.values())
  if isinstance(value, list):
    return len(value) > 0 and all(_nonzero(v) for v in value)
  return value not in (0, 0.0, "", False)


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
  elif name == "podCalibration":
    _fill(msg.podCalibration, custom.PodCalibration.schema)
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
  assert set(range(154, 162)) <= set(ordinals)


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


def test_factory_fields_take_the_next_free_ordinals_and_a_default_message_claims_no_record():
  pod = custom.PodLinkState.Pod.schema.fields
  assert [pod[k].proto.ordinal.explicit for k in ("factoryState", "factoryRecord", "factoryCrc")] == [33, 34, 35]
  assert pod["factoryRecord"].proto.slot.type.which() == "data" and pod["factoryCrc"].proto.slot.type.which() == "uint32"
  states = dict(custom.PodLinkState.Pod.FactoryState.schema.enumerants)
  assert states == {"unknown": 0, "unsupported": 1, "none": 2, "open": 3, "sealed": 4, "corrupt": 5, "rejected": 6, "wrongSerial": 7}
  st = messaging.new_message("podLinkState").podLinkState.init("pods", 1)[0]
  assert st.factoryState == "unknown" and bytes(st.factoryRecord) == b"" and st.factoryCrc == 0     # an old podlinkd's message reads as "no record"
  # the record is a field of the existing 2 Hz message: the service table gains nothing
  assert SERVICE_LIST["podLinkState"].frequency == 2.


def test_absent_latency_and_unconverted_defaults():
  st = messaging.new_message("podLinkState").podLinkState.init("pods", 1)[0].init("streams", 1)[0]
  assert not st.totalValid and not st.linkValid      # a stream with no sample says so; readers must not show 0 ms
  frame = messaging.new_message("podFrame").podFrame
  assert not frame.timesConverted and not frame.midExposureValid          # unconverted until a publisher says otherwise


def test_pod_calibration_every_field_survives_a_round_trip_and_none_is_left_default():
  msg = messaging.new_message("podCalibration")
  _fill(msg.podCalibration, custom.PodCalibration.schema)
  sent = msg.podCalibration.to_dict()
  # the filler really sets every field: an untouched (default) field anywhere would show as a zero / empty value here
  assert _nonzero(sent), sent
  with log.Event.from_bytes(msg.to_bytes()) as decoded:
    assert decoded.which() == "podCalibration"
    assert decoded.podCalibration.to_dict() == sent


def test_pod_calibration_empty_message_is_the_safe_default():
  body = messaging.new_message("podCalibration").podCalibration
  assert body.version == 0 and list(body.pods) == [] and not body.commaCalibrated
  pod = messaging.new_message("podCalibration").podCalibration.init("pods", 1)[0]
  assert pod.status == "uncalibrated" and pod.side == "unassigned" and pod.sideSource == "none"
  assert pod.laneMount == "notJudged"
  assert pod.positionSource == "prior" and pod.progress == 0 and not pod.sideConfirmed and list(pod.reasons) == []


def test_podcal_python_enums_equal_the_capnp_enums():
  from openpilot.starpilot.sidepod.podcal import msg as pymsg
  pairs = ((pymsg.Status, custom.PodCalibration.Status), (pymsg.SideSource, custom.PodCalibration.SideSource),
           (pymsg.Source, custom.PodCalibration.Source), (pymsg.Req, custom.PodCalibration.Req),
           (pymsg.Reason, custom.PodCalibration.Reason), (pymsg.LaneMount, custom.PodCalibration.LaneMount))
  for py_enum, capnp_enum in pairs:
    capnp_values = dict(capnp_enum.schema.enumerants)
    assert {e.name: int(e) for e in py_enum} == capnp_values, py_enum.__name__


def test_podcal_python_dataclass_fields_equal_the_capnp_fields():
  import dataclasses
  from openpilot.starpilot.sidepod.podcal import msg as pymsg
  for py_cls, capnp_struct in ((pymsg.PodCalibration, custom.PodCalibration), (pymsg.Pod, custom.PodCalibration.Pod),
                               (pymsg.Camera, custom.PodCalibration.Camera), (pymsg.Requirement, custom.PodCalibration.Requirement)):
    assert {f.name for f in dataclasses.fields(py_cls)} == set(capnp_struct.schema.fields), py_cls.__name__
  assert pymsg.PodCalibration().version == 2


def test_podcal_ids_and_ordinals_are_append_only_as_designed():
  assert custom.PodCalibration.schema.node.id == 0x94fc195041b90f22
  pod = custom.PodCalibration.Pod.schema.fields
  assert pod["refinement"].proto.ordinal.explicit == 21 and pod["tiltMaxDeg"].proto.ordinal.explicit == 22
  assert pod["laneMount"].proto.ordinal.explicit == 28
  assert custom.PodCalibration.Requirement.schema.fields["group"].proto.ordinal.explicit == 3
  assert SERVICE_LIST["podCalibration"].frequency == 4.


def test_no_pod_service_is_logged_or_in_qlog():
  """Upload isolation: loggerd must never write a pod message (rlog) nor decimate one into qlog."""
  pods = [name for name in SERVICE_LIST if name.lower().startswith("pod")]
  assert set(DESIGN) <= set(pods) and len(pods) >= len(DESIGN)
  for name in pods:
    assert not SERVICE_LIST[name].should_log and SERVICE_LIST[name].decimation is None, name
  # every Event member that is a pod message is a registered service (nothing escapes the check by lacking an entry)
  for name in log.Event.schema.union_fields:
    if name.lower().startswith("pod"):
      assert name in SERVICE_LIST, name
