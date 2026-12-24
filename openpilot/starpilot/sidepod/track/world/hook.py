"""The lane-change rule of REVIEW 4.3 as one table.  `narrow` is a flag beside the state and never blocks.

The wiring into blindspot.py / desire_helper.py is NOT here: the other session's branch zone-hold-rule already gives `unknown` the meaning
"no automatic change, a steered one goes ahead" (its NO_VIEW).  `unknown_blocks_auto` is the one switch of that decision."""


def lane_change_rule(state, unknown_blocks_auto=True):
  """zone state ('occupied' | 'free' | 'unknown') -> (block a driver-requested change, block the START of an automatic one)."""
  if state == "occupied":
    return True, True
  if state == "free":
    return False, False
  return False, bool(unknown_blocks_auto)       # unknown, and anything unexpected
