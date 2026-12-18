"""The "Comma display while driving" setting: what the comma's own onroad screen shows.

It is the ``driveRender`` field of the OnroadCustomizations document; an absent field is the default. StarPort's car
screen does not read it: StarPort always composes from its own layout (Galaxy's StarPort layout editor and its presets).

- ``normal``: the usual camera composition.
- ``render``: the 3D drive render in place of the camera; only on the large profile (comma 3 / 3X), elsewhere it acts
  as normal.
- ``hidden``: a black screen with the safety alerts only, on every profile.

Documents saved by older builds carry the former values: ``off`` and ``starport`` (the render on the car screen,
which is now a StarPort layout preset) read as normal, ``device`` as render.
"""

FIELD = "driveRender"
NORMAL, RENDER, HIDDEN = "normal", "render", "hidden"
VALUES = (NORMAL, RENDER, HIDDEN)
LEGACY = {"off": NORMAL, "starport": NORMAL, "device": RENDER}
STORED = (*VALUES, *LEGACY)   # what a saved document may hold
DEFAULT = NORMAL

KEY = "DriveRender"
LABEL = "Comma display while driving"
LABELS = {NORMAL: "Normal", RENDER: "3D drive render", HIDDEN: "Hidden"}


def normalize(value) -> str:
  """A saved value as one of the three choices; the default when it is absent or unknown."""
  if type(value) is not str:
    return DEFAULT
  return value if value in VALUES else LEGACY.get(value, DEFAULT)


def effective(value, large_profile: bool) -> str:
  """The choice this device acts on: ``render`` needs the large profile."""
  value = normalize(value)
  return NORMAL if value == RENDER and not large_profile else value


def choices(large_profile: bool) -> tuple[str, ...]:
  return VALUES if large_profile else (NORMAL, HIDDEN)


def description(large_profile: bool) -> str:
  render = " 3D drive render draws a rendered view of the road, lanes and traffic in place of the camera." if large_profile else ""
  return ("What the comma's own screen shows while driving. Normal shows the usual driving screen." + render +
          " Hidden keeps the screen black and shows only safety alerts. The car screen (StarPort) has its own layout " +
          "and presets in the StarPort layout editor.")


def read(params) -> str:
  """The saved choice; needs only the read interface (ProjectionParams works)."""
  from openpilot.starpilot.ui.onroad_customization import read_customization
  return normalize(read_customization(params).get(FIELD))
