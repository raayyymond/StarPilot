"""The outline learner's wire (capability bit 15: EGO_STATE, OUTLINE_CONTEXT, OUTLINE_STATUS, OUTLINE) with the real link program, which
neither sends nor reads any of them yet: a pod that offers the bit gets nothing, switch off or on, and what such a pod says is ignored."""
import time

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc  # noqa: F401

WITHOUT, WITH = "e7f", "8e7f"   # the made-up pod's default feature bits, and the same with bit 15


def run_active(make_bench, features, on):
  b = make_bench()
  pod = b.add_pod("PA", features=features)
  b.set_prefs(prefs_doc({"PA": "left"}))
  if on is not None:
    b.params.put_bool("SidePodOutlineLearner", on, block=True)
  b.start()
  b.wait_active("PA")
  return b, pod


def lines(pod, word):
  return [ln for ln in pod.out if ln.startswith(word)]


def test_the_vectors_are_the_last_four():
  assert (LINK_DIR / "vectors" / "index.txt").read_text().split()[27:] == ["28_ego_state", "29_outline_context", "30_outline_status", "31_outline"]


@pytest.mark.parametrize("features", [WITHOUT, WITH])
@pytest.mark.parametrize("on", [None, False, True])
def test_nothing_of_the_outline_is_sent(make_bench, features, on):
  _, pod = run_active(make_bench, features, on)
  time.sleep(2.5)                                            # longer than the context's 2 s beat
  assert not lines(pod, "outline-ego") and not lines(pod, "outline-context")


def test_outline_messages_disturb_nothing(make_bench):
  """A link program that knows nothing of them ignores them: the session, the streams and the sequence accounting stand."""
  b, pod = run_active(make_bench, WITH, True)

  def marks():
    s = b.pod_state("PA")
    return s.linkUpCount, s.sessionId, s.loss.crcErrors, s.loss.resyncs, s.loss.rtSeqGaps

  before = marks()
  for n in range(1, 4):
    pod.cmd("outline unasked")
    b.wait_for(lambda k=n: len(lines(pod, "outline-unasked-sent")) >= k, 10, "outline messages sent")
  mark = len(b.collector.events("podFrame"))
  b.wait_for(lambda: len(b.collector.events("podFrame")) > mark + 40, 10, "frames after them")
  assert marks() == before and b.pod_state("PA").connected and b.pod_state("PA").state == "active"
  assert not lines(pod, "outline-ego") and not lines(pod, "outline-context")
