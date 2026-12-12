"""Write the parity fixture's inputs as a raw replay file for `podtrack_bench` (no numpy / npz reader needed in C++).

    python export_replay.py [out.bin]        (default: native/build/replay.bin)

Format (little endian, structs = the pt_* structs of podtrack.h byte for byte):
  "PTRP1\\0\\0\\0"  i32 n_cam  pt_camera_calib[n_cam]  pt_config  i32 n_cycles
  per cycle: f64 t  i32 new_sequence  i32 n_ego  pt_ego_sample[n_ego]  i32 has_comma
             [4 x (i32 n_pts, f64 x[n], f64 y[n]), f64 prob[4], f64 std[4]]  i32 n_frames
             per frame: pt_camera_frame  pt_detection[n_det]  (n_lane >= 0: per line i32 kind, f64 score, i32 n_pts, f64 pts[2 n])
"""
import ctypes as C
import struct
import sys
from pathlib import Path

import numpy as np

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.track import TrackerConfig
from openpilot.starpilot.sidepod.track import native as N


def export(path):
  F = TP.load_fixture()
  cams = TP.make_calibs(F)
  trk = N.NativePodTracker(TrackerConfig(), cams)
  out = bytearray(b'PTRP1\0\0\0')
  out += struct.pack('<i', len(trk._names))
  for n in trk._names:
    out += bytes(N.make_calib(trk.cams[n]))
  out += bytes(trk._cfg_c)
  out += struct.pack('<i', len(F['c_t']))
  cur, fed = None, -np.inf
  for ci in range(len(F['c_t'])):
    si = int(F['c_seq'][ci])
    new = si != cur
    if new:
      cur, fed = si, -np.inf
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    m, es, keep = trk._marshal(TP.cycle_measurements(F, ci), ego)
    out += struct.pack('<di', t, int(new))
    out += struct.pack('<i', len(ego)) + bytes(es)[:len(ego) * C.sizeof(N.EgoSampleC)]
    out += struct.pack('<i', m.has_comma)
    if m.has_comma:
      for k in range(4):
        n = m.comma.n_pts[k]
        out += struct.pack('<i', n) + C.string_at(m.comma.x[k], 8 * n) + C.string_at(m.comma.y[k], 8 * n)
      out += struct.pack('<4d', *m.comma.prob) + struct.pack('<4d', *m.comma.std)
    out += struct.pack('<i', m.n_frames)
    for i in range(m.n_frames):
      cf = m.frames[i]
      out += bytes(cf)
      out += C.string_at(cf.det, cf.n_det * C.sizeof(N.Detection))
      for j in range(max(cf.n_lane, 0)):
        ln = cf.lanes[j]
        out += struct.pack('<idi', ln.kind, ln.score, ln.n_pts) + C.string_at(ln.pts, 16 * ln.n_pts)
  Path(path).parent.mkdir(parents=True, exist_ok=True)
  Path(path).write_bytes(bytes(out))
  return len(out)


if __name__ == '__main__':
  dst = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).parents[1] / 'build' / 'replay.bin')
  print('wrote', dst, export(dst), 'bytes')
