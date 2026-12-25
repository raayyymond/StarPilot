"""Camera view footprints on the ground, in the vehicle frame of the cycle end.

`make_fov_fn`: npu/track/pandaset_io.py Seq.fov_fn (in-view test of a ground point, used for the existence decay of a
coasting track).  `make_vis_fn`: npu/bevtrack/lane_sys.py make_vis (is a station in the lane model's image band of at
least one camera, within the ground range limit; used for the miss ageing of lane stations).

The research builds both from the world poses of the cameras at their image times and the vehicle pose at the frame
end.  Here each view is a `CamView`: the camera -> vehicle rotation R (3x3) and position t (3,) of the image time,
already moved into the vehicle frame of the cycle end by the ego motion since the image (`CamView.at_cycle_end`), the
intrinsics K, the ground height zg and the image size.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class CamView:
  K: np.ndarray
  R: np.ndarray            # camera -> vehicle (cycle end frame), 3x3
  t: np.ndarray            # camera position in that frame, (3,)
  zg: float                # ground height in that frame
  width: int
  height: int
  ego_row: float | None    # rows from here down show the ego body (None: no mask)

  @staticmethod
  def at_cycle_end(K, T_cam_to_vehicle, D, plane_h, width, height, ego_row):
    """T_cam_to_vehicle: 3x4 [R | t] of the image time (vehicle frame of that time); D: 3x3 2D transform from the
    vehicle frame of the image time to the one of the cycle end (inv(T_end) @ T_image)."""
    T = np.asarray(T_cam_to_vehicle, float)
    Dr, dd = D[:2, :2], D[:2, 2]
    R = T[:, :3].copy()
    R[:2, :] = Dr @ R[:2, :]
    t = np.array([*(Dr @ T[:2, 3] + dd), T[2, 3]])
    return CamView(np.asarray(K, float), R, t, float(T[2, 3] - plane_h), width, height, ego_row)

  def to_cam(self, p):
    """ground point p (2,) of the cycle-end frame -> camera frame."""
    return self.R.T @ (np.array([p[0], p[1], self.zg]) - self.t)


def make_fov_fn(views):
  """in-view test of a vehicle-frame point (on the ground) for the cameras of this cycle."""
  def fn(p):
    for v in views:
      P = v.to_cam(p)
      if P[2] < 0.5:
        continue
      u = v.K[0, 0] * P[0] / P[2] + v.K[0, 2]
      w = v.K[1, 1] * P[1] / P[2] + v.K[1, 2]
      if -100 <= u < v.width + 100 and 0 <= w < v.height + 40:
        return True
    return False
  return fn


def make_vis_fn(views, r_max, band_top):
  """-> fn(ego-frame ground point) = the point lies in the lane model's image band (rows band_top .., above the ego
  body rows) of at least one camera, within the ground range limit r_max of that camera."""
  def fn(p):
    for v in views:
      if math.hypot(p[0] - v.t[0], p[1] - v.t[1]) > r_max:
        continue
      P = v.to_cam(p)
      if P[2] < 0.5:
        continue
      u = v.K[0, 0] * P[0] / P[2] + v.K[0, 2]
      w = v.K[1, 1] * P[1] / P[2] + v.K[1, 2]
      row = float(v.height) if v.ego_row is None else v.ego_row
      if 0 <= u <= v.width - 1 and band_top <= w < row:        # the columns project_lines keeps: the same on both sides
        return True
    return False
  return fn
