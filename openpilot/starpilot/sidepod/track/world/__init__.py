"""Python REFERENCE of the new vehicle tracker and side-zone logic (branch e2e-trk-ref; e2e-review/trk-design/DESIGN.md sections 3-8 with the
changes of e2e-review/trk-review/REVIEW.md).  podtrackd reaches it only through the switch in wiring.py, which is OFF by default: the old tracker stays the product until a new drive has passed.
Ported to C++ (track/native/world.py and track/native/src/world_*); this Python code is what the C++ is checked against, so a change here needs the same
change there.  Module list, state, update order and cost: PORTING.md in this folder."""
from .config import WorldConfig
from .edge import EdgeFilter, NearEdge
from .hook import lane_change_rule
from .rules import ZoneRules
from .tracker import Picture, WorldTracker
from .zone import SideZone, ZoneAnswer

__all__ = ["WorldConfig", "EdgeFilter", "NearEdge", "lane_change_rule", "Picture", "WorldTracker", "SideZone", "ZoneAnswer", "ZoneRules"]
