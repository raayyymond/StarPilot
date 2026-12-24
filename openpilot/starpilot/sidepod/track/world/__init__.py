"""Python REFERENCE of the new vehicle tracker and side-zone logic (branch e2e-trk-ref; e2e-review/trk-design/DESIGN.md sections 3-8 with the
changes of e2e-review/trk-review/REVIEW.md).  Not wired into podtrackd: the old tracker stays the product until a new drive has passed.
To be frozen and ported to C++; module list, state, update order and cost: PORTING.md in this folder."""
from .config import WorldConfig
from .edge import EdgeFilter, NearEdge
from .hook import lane_change_rule
from .tracker import Picture, WorldTracker
from .zone import SideZone, ZoneAnswer

__all__ = ["WorldConfig", "EdgeFilter", "NearEdge", "lane_change_rule", "Picture", "WorldTracker", "SideZone", "ZoneAnswer"]
