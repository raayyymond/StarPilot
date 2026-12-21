"""Run the podinspect analysis over video units given as plain tuples (no route on disk): the shared helper of the "before start" tests.

A unit is (t_s, written, pre): the log time in seconds, whether it is in a file, whether it is flagged preStart. `analysis_of(units_by_cam)`
returns the finished Analysis (findings(), streams) of one pod with one video stream per camera, 20 units/s in whatever times are given."""
from types import SimpleNamespace

from openpilot.starpilot.sidepod.podinspect import analyze

NS = 1_000_000_000
T0 = 1_000 * NS


class _Data:
  def __init__(self, rows):
    self.rows = rows
    self.t_first = min((r["t"] for r in rows), default=0)
    self.t_last = max((r["t"] for r in rows), default=0)
    self.n_events = len(rows)


def video_row(t_s, au, cam, written, pre, side="left"):
  return {"k": "video", "t": T0 + int(t_s * NS), "pod": 0, "side": side, "cam": cam, "fid": au, "au": au, "seq": au, "codec": "h265",
          "flags": 3 if au % 20 == 0 else 0, "written": written, "pre": pre, "segnum": 0 if written else -1, "offset": 0, "length": 1000,
          "w": 0, "h": 0, "sof_p": au * 50_000_000, "enc_p": 0, "tx_p": 0, "conv": True, "mid_ok": False, "sof": 0, "mid": 0, "enc": 0,
          "tx": 0, "rx": 0, "written_ns": 0, "sync": "locked", "bound": 0, "sbound": 0, "tflags": 0, "pub": 0}


def analysis_of(units_by_cam, monkeypatch):
  rows = []
  for cam, units in units_by_cam.items():
    rows += [video_row(t, i, cam, w, p) for i, (t, w, p) in enumerate(units)]
  rows.sort(key=lambda r: r["t"])
  data = _Data(rows)
  monkeypatch.setattr(analyze, "load_segment", lambda sel, seg: data)
  monkeypatch.setattr(analyze, "route_t0", lambda sel: T0)
  return analyze.Analysis(SimpleNamespace(segs=[0]))


def units_from_index(events):
  """podEncodeIdx entries of the recorder test bench ((auSeq-ordered) capnp readers) -> (t_s, written, pre) with the receive time as the log time."""
  out = []
  base = None
  for x in events:
    if x.rxNs == 2**64 - 1:
      continue
    base = x.rxNs if base is None else base
    out.append(((x.rxNs - base) / 1e9, bool(x.written), bool(x.preStart)))
  return out
