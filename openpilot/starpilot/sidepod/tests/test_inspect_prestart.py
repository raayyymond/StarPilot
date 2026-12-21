"""podinspect: "before start" units are judged against the route's start and end windows, so a camera that records nothing is a finding.

The recorder flags a unit it did not write before the camera's first file of the route as preStart (not a loss). Four causes keep a camera from ever
(or for a long time) getting that first file; they all look like `lost = 0` unless the inspector bounds the pre-start units:
  grant       no space grant for the whole drive (podlogd dead / disk nearly full)
  open        the first open of the file fails (disk error: only recording.diskErrors shows it)
  folder      the segment folder never appears
  nokey       the pod never sends a key frame with parameter sets
Each ends the same way in the log: the units are there, flagged preStart, none written. A cause that heals late shows as a late first written unit."""
import pytest

from openpilot.starpilot.sidepod.podinspect import analyze
from openpilot.starpilot.sidepod.tests.prestart_util import analysis_of

HZ = 20
CAUSES = ["grant", "open", "folder", "nokey"]


def drive(seconds, *, first_written_s=None, tail_s=0.0, written_until_s=None):
  """Units at 20/s for `seconds`. Before first_written_s (None = never) the units are preStart; from it to written_until_s (default: the end
  minus tail_s) they are written; the last tail_s are preStart again (the route's tail)."""
  n = int(seconds * HZ)
  end = (seconds - tail_s) if written_until_s is None else written_until_s
  out = []
  for i in range(n):
    t = i / HZ
    w = first_written_s is not None and first_written_s <= t < end
    out.append((t, w, not w))
  return out


def codes(a):
  return {(f["code"], f["cam"]): f for f in a.findings()}


@pytest.mark.parametrize("cause", CAUSES)
def test_camera_that_wrote_nothing_all_drive_is_a_finding(cause, monkeypatch):
  """Every cause, whole drive: 0 written, every unit preStart, lost = 0 -> still a finding (video_never_written), count = units received."""
  a = analysis_of({0: drive(60, first_written_s=None), 1: drive(60, first_written_s=0.0)}, monkeypatch)
  f = codes(a)
  assert ("video_never_written", 0) in f, cause
  assert f[("video_never_written", 0)]["count"] == 60 * HZ and f[("video_never_written", 0)]["severity"] == "warn"
  assert not any(c == "video_never_written" and cam == 1 for c, cam in f)        # the camera that recorded is clean
  s = a.streams[("video", 0, 0)]
  assert s.lost.get("not_written", 0) == 0 and s.before_start == 60 * HZ         # the loss counters alone would show nothing


@pytest.mark.parametrize("cause,heals_s", [("grant", 12.0), ("open", 31.0), ("folder", 7.5), ("nokey", 4.5)])
def test_cause_that_heals_late_is_a_start_late_finding(cause, heals_s, monkeypatch):
  """The first file opens long after the first unit arrived (grant stale, open retried with back-off 1/2/4/.. s, folder late, first key late):
  more than VIDEO_START_WINDOW_S -> video_start_late counting the pre-start units older than the window."""
  a = analysis_of({0: drive(60, first_written_s=heals_s)}, monkeypatch)
  f = codes(a)
  assert ("video_start_late", 0) in f, cause
  late = [u for u in range(int(heals_s * HZ)) if heals_s - u / HZ > analyze.VIDEO_START_WINDOW_S]
  assert f[("video_start_late", 0)]["count"] == len(late)
  assert ("video_never_written", 0) not in f


def test_normal_start_and_tail_are_clean(monkeypatch):
  """The smoke2 shape: file from the first key frame about 1.4 s after the first unit, a tail of 9 units after the end: no finding."""
  a = analysis_of({0: drive(60, first_written_s=1.4, tail_s=0.45), 1: drive(60, first_written_s=0.0, tail_s=0.4)}, monkeypatch)
  assert not [f for f in a.findings() if f["code"].startswith("video_")], a.findings()
  s = a.streams[("video", 0, 0)]
  assert s.pre_head == int(1.4 * HZ) and s.pre_tail == 9 and s.pre_mid == 0
  assert s.n_written == 60 * HZ - s.pre_head - s.pre_tail


def test_start_window_edges(monkeypatch):
  at_limit = analysis_of({0: drive(30, first_written_s=analyze.VIDEO_START_WINDOW_S)}, monkeypatch)
  assert ("video_start_late", 0) not in codes(at_limit)
  over = analysis_of({0: drive(30, first_written_s=analyze.VIDEO_START_WINDOW_S + 0.5)}, monkeypatch)
  assert ("video_start_late", 0) in codes(over)


def test_tail_longer_than_the_end_window_is_a_finding(monkeypatch):
  """Units flagged preStart long after the last written one: the recording stopped while the pod went on (the route did not end)."""
  a = analysis_of({0: drive(60, first_written_s=0.0, tail_s=10.0)}, monkeypatch)
  f = codes(a)
  assert ("video_end_late", 0) in f
  assert 150 <= f[("video_end_late", 0)]["count"] <= 161      # a 10 s tail at 20/s, minus the 2 s of the window
  ok = analysis_of({0: drive(60, first_written_s=0.0, tail_s=analyze.VIDEO_END_WINDOW_S - 0.1)}, monkeypatch)
  assert ("video_end_late", 0) not in codes(ok)


def test_pre_start_between_written_units_is_a_finding(monkeypatch):
  """The recorder cannot flag a unit preStart after it wrote one, except after the route end: a gap inside the recording is a recorder fault."""
  units = drive(30, first_written_s=0.0)
  units[200] = (units[200][0], False, True)
  a = analysis_of({0: units}, monkeypatch)
  f = codes(a)
  assert f[("video_before_start_inside", 0)]["count"] == 1


def test_stream_doc_reports_the_new_fields(monkeypatch):
  from openpilot.starpilot.sidepod.podinspect import commands
  a = analysis_of({0: drive(30, first_written_s=1.0, tail_s=0.5)}, monkeypatch)
  d = commands._stream_doc(a, a.streams[("video", 0, 0)], 10)
  assert d["written"] == 30 * HZ - 20 - 10 and d["before_start_head"] == 20 and d["before_start_tail"] == 10 and d["before_start_inside"] == 0
  assert d["before_start_head_s"] == pytest.approx(1.0, abs=0.06) and d["before_start_tail_s"] == pytest.approx(0.45, abs=0.06)


def test_times_not_converted_is_timed_at_its_first_message(monkeypatch):
  """The finding's first_t used to be the end of the data (= the run length): it is the first unconverted message after the lock."""
  from types import SimpleNamespace
  from openpilot.starpilot.sidepod.tests import prestart_util as U
  rows = [{"k": "link", "t": U.T0, "pods": [{"slot": 0, "connected": True, "sessionId": 1, "state": "active", "sync": {"state": "locked", "boundNs": 1}}]}]
  for i in range(200):
    r = U.video_row(i * 0.5, i, 0, True, False)
    r["conv"] = i < 60 or i >= 70           # 10 messages unconverted after the lock, at 30.0 .. 34.5 s
    rows.append(r)
  data = U._Data(rows)
  monkeypatch.setattr(analyze, "load_segment", lambda sel, seg: data)
  monkeypatch.setattr(analyze, "route_t0", lambda sel: U.T0)
  a = analyze.Analysis(SimpleNamespace(segs=[0]))
  f = [x for x in a.findings() if x["code"] == "times_not_converted"][0]
  assert f["count"] == 10 and f["first_t"] == pytest.approx(30.0, abs=0.01), f
