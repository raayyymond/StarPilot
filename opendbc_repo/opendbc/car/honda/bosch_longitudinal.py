import math
from collections import deque

import numpy as np
from opendbc.car import ACCEL_MAX_TAKEOFF

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, structs
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
BOSCH_BRAKE_FORCE_ON = -0.12
BOSCH_BRAKE_FORCE_RELEASE = -0.02

CLASSIC_BOSCH_CARS = frozenset((
  CAR.HONDA_NBOX_2G,
  CAR.HONDA_ACCORD,
  CAR.HONDA_CIVIC_BOSCH,
  CAR.HONDA_CIVIC_BOSCH_DIESEL,
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_CRV_5G,
  CAR.HONDA_CRV_HYBRID,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.ACURA_RDX_3G,
  CAR.ACURA_RDX_3G_MMR,
  CAR.HONDA_INSIGHT,
  CAR.HONDA_E,
  CAR.HONDA_E_ADVANCE,
  CAR.ACURA_MDX_4G,
  CAR.HONDA_ODYSSEY_5G_MMR,
  CAR.ACURA_TLX_2G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))
HONDA_BOSCH_RADARLESS = frozenset((
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))

# Below 2 m/s the Accord's idle creep holds or gains speed with no gas (flat ground, driver off both pedals, 1,426
# logged segments: +0.30 m/s^2 at 0.5-1 m/s, ~0 at 1-2 m/s); a coast only decelerates like cruise (-0.27) from 3 m/s.
ACCORD_COAST_BAND_BP = [2.0, 3.0]

# The Accord's PCM shuts out ACC gas for the rest of the drive if the gas command starts while its own brake switch
# (POWERTRAIN_DATA BRAKE_SWITCH) is on and the VSA stopped braking a second or more before.  Routes bd, c2, c4, c7
# (2026-12-18/19): all 4 such gas starts latched it (VSA idle 1.0-8.9 s, residual pressure 0.03-0.08); the PCM then
# held torque at fuel cut against any GAS_COMMAND and dropped ACC_STATUS whenever no gas was sent, braking still
# worked, and only a new drive cleared it.  70 starts with the switch on but the VSA braking within 0.65 s, and 652
# with the switch off, were all fine.  So no gas command while the switch is on: it clears 0.2 s (max 0.55 s, 74
# releases) after the brake request ends.  Not at a crawl, where the VSA holds the car until it sees torque.
ACCORD_GAS_HOLD_MIN_SPEED = 2.0  # m/s


def bosch_brake_force_thresholds(fingerprint, v_ego: float) -> tuple[float, float]:
  """(brake-mode ON, RELEASE) force thresholds in m/s^2, per car."""
  if fingerprint == CAR.HONDA_ACCORD:
    # Brake mode on this car has a FLOOR: a request between 0 and -0.25 m/s^2 is delivered at -0.3 to -0.4 with a
    # -0.7 bite on entry (route bb, 2026-10-21, 21 entries in 5 min of no-lead cruise, each a 3-6 mph sag at ~18 s
    # period = the "ping-pong").  With gas reaching zero at force -0.2 and the brake arming at -0.12 the car never
    # coasted at all.  Arm the brake only once the request is at the floor, where it cannot overdeliver, and let it
    # go as soon as the request rises back to what a coast gives, so the band in between is a coast (gas 0, no brake).
    # At a crawl that coast is a creep: route 98 rolled 0.33 -> 0.97 m/s into a stopped car with requests of
    # -0.2..-0.6 unbraked (and gas sent above -0.2), so the band closes to the shared thresholds below 2 m/s.
    return (float(np.interp(v_ego, ACCORD_COAST_BAND_BP, [BOSCH_BRAKE_FORCE_ON, -0.45])),
            float(np.interp(v_ego, ACCORD_COAST_BAND_BP, [BOSCH_BRAKE_FORCE_RELEASE, -0.20])))
  return BOSCH_BRAKE_FORCE_ON, BOSCH_BRAKE_FORCE_RELEASE


def update_honda_bosch_braking(braking: bool, gas_pedal_force: float, stopping: bool, long_active: bool,
                               on: float = BOSCH_BRAKE_FORCE_ON, release: float = BOSCH_BRAKE_FORCE_RELEASE) -> bool:
  if not long_active:
    return False
  if stopping:
    return True
  if braking:
    return gas_pedal_force <= release
  return gas_pedal_force < on


# Platforms whose gas and brake gains are learned as per-speed tables with a memory of recent driving near each
# knot, instead of the single integrating gas factor below.
BOSCH_TABLE_LEARNER_CARS = frozenset((CAR.HONDA_ACCORD,))
# Accord knot defaults: medians of steady-command pid frames over 1,422 logged segments (5.7 h of openpilot
# longitudinal, 2026-11-06).  Gas: table force the sent gas stood for / net force the powertrain produced (aEgo +
# grade + aero), at speeds 1-5 m/s 0.57-0.68, 5-10 0.53, 10-32 0.48-0.52, 32-36 0.37.  Brake: aEgo / commanded accel
# while the Bosch brake was in charge; it tracks vehicle acceleration itself, so grade is NOT added back.
# The 1.5 m/s knot, 2026-11-09 (routes 0000002b-2d): with the gas held steady the car delivered 0.59 of the command
# in the first 3 s after a stop and 0.69 after, at 1-3 m/s, on a factor of 0.64; 0.82 at 3-5 m/s. That is gain, not lag,
# and the 0 and 3 m/s knots could not hold it. 0.64 / 0.63 = 1.0 is the factor the whole 1-3 m/s range needs; the table
# interpolates to neighbours near 0.7, so the knot itself is 1.3 to average 1.06 across that range. It rarely sees a
# learnable frame, so this start is what the car runs on for a long time.
# 2026-12-11 (routes 000000a4, a7, a8, a9: 42 min of openpilot long, 29 of them on a near-steady gas): the gas is not
# proportional to the force asked.
# The gas the table sends for zero force already gives ACCORD_GAS_FREE of net force (idle and converter torque; gone
# by 30 m/s), every unit of force above that costs the factor in table force, and below it the closing throttle takes
# only ACCORD_GAS_CLOSING_SLOPE (8-15 m/s, table force -> net force: -0.15 -> -0.36, -0.06 -> -0.02, 0.06 -> 0.16,
# 0.17 -> 0.37, 0.36 -> 0.63, 0.56 -> 0.89, 1.09 -> 1.70). One factor through the origin fitted the light throttle the
# car cruises on and left a firm one short: +0.08 m/s^2 over the request at -0.25..0.25, -0.22 to -0.39 under it at
# 0.9-1.4 (3-15 m/s). The factors from 3 m/s up are the same median, table force / (net force - free force), on
# those routes; fitted on either pair of routes and judged on the other the steady error falls from 0.196 to 0.171
# and 0.169 to 0.129 m/s^2 rms, and with the values below from 0.179 to 0.142 on all four (predicted from the logged
# gas, undriven). Under 3 m/s there are 30 s of steady gas, so the 1.5 m/s knot keeps its 1.3 and the 0 knot becomes
# 0.7, which asks the gas the old 0.64 did at 1 m/s^2; 35 m/s has no data and takes its neighbour's.
ACCORD_GAS_FACTOR_BP = [0.0, 1.5, 3.0, 6.0, 10.0, 20.0, 30.0, 35.0]
ACCORD_GAS_FACTOR_V = [0.7, 1.3, 0.9, 0.75, 0.65, 0.63, 0.61, 0.6]
ACCORD_GAS_FREE_BP = [20.0, 30.0]
ACCORD_GAS_FREE_V = [0.08, 0.0]  # m/s^2 of net force at table force zero
ACCORD_GAS_CLOSING_SLOPE = 0.35  # table force per m/s^2 below the free force
# The saved gas table under 'gas' holds factors through the origin; they are 0.7 of these and are not read.
GAS_TABLE_STATE_KEY = 'gas_over_free'
ACCORD_BRAKE_RATIO_BP = [0.0, 5.0, 15.0, 25.0, 35.0]
ACCORD_BRAKE_RATIO_V = [0.95, 1.08, 1.13, 1.07, 1.10]
TABLE_UPDATE_HZ = 50  # update() runs on every other 100 Hz control frame
TABLE_HORIZON = 30 * 60 * TABLE_UPDATE_HZ  # each knot remembers about the last 30 minutes of driving near it
TABLE_PRIOR_WEIGHT = 60 * TABLE_UPDATE_HZ  # the logged default counts as one minute of fresh evidence
STEADY_FRAMES = TABLE_UPDATE_HZ  # a command held for 1 s is steady: the launch lag of the 2.0T + 10AT is not gain
STEADY_GAS_UNITS = 60.0  # 0.08 m/s^2 of table force
STEADY_BRAKE_MPS2 = 0.1
BRAKE_SCALE_FULL = -2.0  # the learned brake ratio corrects requests down to here ...
BRAKE_SCALE_NONE = -3.0  # ... and fades to a pass-through by here, where the data runs out
GAS_FACTOR_LIMITS = (0.1, 3.0)
BRAKE_RATIO_LIMITS = (0.7, 1.5)


class SpeedTable:
  """Per-speed-knot running estimate whose memory is driving time spent near each knot.

  Every update() frame decays the two bracketing knots by their interpolation weight over TABLE_HORIZON, whether or
  not that frame taught anything, so a knot forgets at the pace the car drives through its speeds.  A learnable
  frame adds its sample with the same weight.  The logged default sits under the estimate as TABLE_PRIOR_WEIGHT of
  evidence, so a fresh install starts on the corpus value and a knot with little data stays near it.
  """

  def __init__(self, bp, defaults, limits, horizon=TABLE_HORIZON, prior_weight=TABLE_PRIOR_WEIGHT):
    self.bp = [float(x) for x in bp]
    self.defaults = [float(x) for x in defaults]
    self.limits = (float(limits[0]), float(limits[1]))
    self.horizon = float(horizon)
    self.prior_weight = float(prior_weight)
    self.sums = [0.0] * len(self.bp)
    self.weights = [0.0] * len(self.bp)

  def _knots(self, v):
    v = float(np.clip(v, self.bp[0], self.bp[-1]))
    i = int(np.searchsorted(self.bp, v, side='right')) - 1
    if i >= len(self.bp) - 1:
      return ((len(self.bp) - 1, 1.0),)
    w = (v - self.bp[i]) / (self.bp[i + 1] - self.bp[i])
    return ((i, 1.0 - w), (i + 1, w))

  def values(self):
    return [float(np.clip((self.prior_weight * d + s) / (self.prior_weight + w), *self.limits))
            for d, s, w in zip(self.defaults, self.sums, self.weights, strict=True)]

  def value(self, v) -> float:
    return float(np.interp(v, self.bp, self.values()))

  def observe_driving(self, v):
    for k, w in self._knots(v):
      keep = 1.0 - w / self.horizon
      self.sums[k] *= keep
      self.weights[k] *= keep

  def learn(self, v, sample):
    if not math.isfinite(sample) or not self.limits[0] <= sample <= self.limits[1]:
      return
    for k, w in self._knots(v):
      self.sums[k] += w * sample
      self.weights[k] += w

  def state(self):
    return {'bp': list(self.bp), 'sums': list(self.sums), 'weights': list(self.weights)}

  def load(self, state) -> bool:
    """Take a saved table.  Its knots must all be knots of this table; a knot added since the save starts on its
    default, so what the car learned at the old knots survives a new one being put between them."""
    try:
      saved_bp = [float(x) for x in state['bp']]
      sums = [float(x) for x in state['sums']]
      weights = [float(x) for x in state['weights']]
    except (KeyError, TypeError, ValueError):
      return False
    if (not saved_bp or len(set(saved_bp)) != len(saved_bp) or not all(x in self.bp for x in saved_bp) or
        len(sums) != len(saved_bp) or len(weights) != len(saved_bp) or
        not all(math.isfinite(x) and 0.0 <= x <= 10.0 * self.horizon for x in weights) or
        not all(math.isfinite(x) for x in sums)):
      return False
    self.sums, self.weights = [0.0] * len(self.bp), [0.0] * len(self.bp)
    for knot, total, weight in zip(saved_bp, sums, weights, strict=True):
      index = self.bp.index(knot)
      self.sums[index], self.weights[index] = total, weight
    return True


def accord_gas_free_force(v_ego: float) -> float:
  return float(np.interp(v_ego, ACCORD_GAS_FREE_BP, ACCORD_GAS_FREE_V))


def accord_gas_table_force(force: float, v_ego: float, factor: float) -> float:
  """The table force whose gas gives `force` on the Accord: the factor above the free force, the closing slope below."""
  over = force - accord_gas_free_force(v_ego)
  return over * (factor if over >= 0.0 else ACCORD_GAS_CLOSING_SLOPE)


def brake_command(accel: float, ratio: float) -> float:
  """Divide a brake request by the learned delivery ratio, fading to pass-through for hard braking."""
  if accel >= 0.0 or ratio <= 0.0:
    return accel
  blend = float(np.clip((accel - BRAKE_SCALE_NONE) / (BRAKE_SCALE_FULL - BRAKE_SCALE_NONE), 0.0, 1.0))
  return accel * (blend / ratio + (1.0 - blend))


def bosch_gas_learn_speed(fingerprint) -> float:
  """Frames of unit accel error x unit force per unit of gas-factor change (50 Hz)."""
  if fingerprint == CAR.HONDA_INSIGHT:
    return 150.0
  if fingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR):
    return 300.0
  if fingerprint == CAR.HONDA_ACCORD:
    # 2.0T + 10AT: during a launch the accel error is LAG (turbo spool, then each upshift's torque dip, ~2 s
    # per gear), not gain.  At 50 the factor wound 0.24 -> 1.75 in 3 s and then crashed to the floor at boost,
    # and the gas cut it produced re-armed the next cycle on every upshift (routes b5-b9, 2026-10-21).  A gain
    # estimator has to average over the slowest plant dynamic, so it learns 40x slower: at most ~0.05/s at a
    # 1 m/s^2 error and 2 m/s^2 force, i.e. under 0.1 across a whole launch.
    return 2000.0
  return 50.0


def bosch_gas_learning_allowed(last_gas: float, gas_rail: float) -> bool:
  """No learning against the gas rail: with the command already pinned there, a larger factor cannot change
  the gas, so the error integrates as pure wind-up that is paid back as a cut when the error flips."""
  return last_gas < gas_rail


def get_honda_bosch_wind_brake_mps2(v_ego: float) -> float:
  return float(np.interp(v_ego, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))

def qualified(cp):
  return (cp.brand == "honda" and cp.carFingerprint in CLASSIC_BOSCH_CARS and cp.flags & HondaFlags.BOSCH and
          not cp.flags & HondaFlags.BOSCH_CANFD and cp.openpilotLongitudinalControl and
          not cp.passive and not cp.dashcamOnly and not cp.notCar and
          bool(cp.flags & HondaFlags.BOSCH_RADARLESS) == (cp.carFingerprint in HONDA_BOSCH_RADARLESS))


class BoschLongitudinal:
  def __init__(self, cp, params):
    if not qualified(cp):
      raise ValueError("Honda road load requires its admitted classic Bosch profile")
    self.CP = cp
    self.params = params
    self.pitch = 0.0
    self.accel = 0.0
    self.gas = 0.0
    self.bosch_braking = False
    self.gas_hold = False
    self.bosch_last_gas = 0.0
    self.command_accel = 0.0
    self.gas_table = self.brake_table = None
    if cp.carFingerprint in BOSCH_TABLE_LEARNER_CARS:
      self.gas_table = SpeedTable(ACCORD_GAS_FACTOR_BP, ACCORD_GAS_FACTOR_V, GAS_FACTOR_LIMITS)
      self.brake_table = SpeedTable(ACCORD_BRAKE_RATIO_BP, ACCORD_BRAKE_RATIO_V, BRAKE_RATIO_LIMITS)
    self.gas_history = deque(maxlen=STEADY_FRAMES)
    self.brake_history = deque(maxlen=STEADY_FRAMES)
    self.set_factors(1.0, 1.0)

  def tables_state(self):
    if self.gas_table is None:
      return None
    return {GAS_TABLE_STATE_KEY: self.gas_table.state(), 'brake': self.brake_table.state()}

  def load_tables(self, state) -> bool:
    if self.gas_table is None or not isinstance(state, dict):
      return False
    brake = self.brake_table.load(state.get('brake', {}))
    gas = self.gas_table.load(state.get(GAS_TABLE_STATE_KEY, {}))
    return bool(brake or gas)

  def set_factors(self, gas, wind):
    self.bosch_gas_factor = float(gas) if math.isfinite(gas) and 0.01 <= gas <= 3.0 else 1.0
    self.bosch_wind_factor = float(wind) if math.isfinite(wind) and 0.1 <= wind <= 5.0 else 1.0
    self.bosch_wind_factor_before_brake = self.bosch_wind_factor
    self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
    self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]

  def update(self, CC, CS, accel):
    actuators = CC.actuators
    hill_brake = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
    wind_brake_mps2 = get_honda_bosch_wind_brake_mps2(CS.out.vEgo)
    min_gas = self.params.BOSCH_GAS_LOOKUP_BP[0]
    self.accel = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    gas_pedal_force = self.accel + hill_brake
    v_ego = CS.out.vEgo
    if self.gas_table is not None:
      self.gas_table.observe_driving(v_ego)
      self.brake_table.observe_driving(v_ego)
      self.bosch_gas_factor = self.gas_table.value(v_ego)
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      gas_pedal_force += wind_brake_mps2 * self.bosch_wind_factor
      if actuators.longControlState == LongCtrlState.pid and (not CS.out.gasPressed):
        gas_error = self.accel - CS.out.aEgo
        if self.gas_table is not None:
          self._learn_tables(CS, gas_pedal_force, wind_brake_mps2)
        elif (gas_error != 0.0 and gas_pedal_force > min_gas and
            bosch_gas_learning_allowed(self.bosch_last_gas, self.params.BOSCH_GAS_LOOKUP_V[-1])):
          gas_learn_speed = bosch_gas_learn_speed(self.CP.carFingerprint)
          gas_learn_force = gas_pedal_force
          self.bosch_gas_factor = float(np.clip(self.bosch_gas_factor + gas_error / gas_learn_speed * gas_learn_force, 0.1, 3.0))
        if gas_error != 0.0 and (not CS.out.brakePressed) and (CS.out.vEgo > 0.0):
          wind_learn_speed = 100.0 if self.CP.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR) else 1000.0
          wind_adjust = 1.0 + wind_brake_mps2 / wind_learn_speed
          if gas_error > 0.0:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor * wind_adjust, 0.1, 3.0))
          else:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor / wind_adjust, 0.1, 3.0))
        if gas_pedal_force <= 0.0:
          self.bosch_wind_factor = max(self.bosch_wind_factor, self.bosch_wind_factor_before_brake)
        else:
          self.bosch_wind_factor_before_brake = self.bosch_wind_factor
        if gas_pedal_force >= ACCEL_MAX_TAKEOFF:
          self.bosch_gas_factor = min(self.bosch_gas_factor, self.bosch_gas_factor_before_gasmax)
          self.bosch_wind_factor = min(self.bosch_wind_factor, self.bosch_wind_factor_before_gasmax)
        else:
          self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
          self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor
    if self.gas_table is not None:
      gas_lookup_input = accord_gas_table_force(gas_pedal_force, v_ego, self.bosch_gas_factor)
    else:
      gas_lookup_input = gas_pedal_force * self.bosch_gas_factor
    self.gas = float(np.interp(gas_lookup_input, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    self.bosch_last_gas = self.gas
    stopping = actuators.longControlState == LongCtrlState.stopping
    brake_on, brake_release = bosch_brake_force_thresholds(self.CP.carFingerprint, v_ego)
    self.bosch_braking = update_honda_bosch_braking(self.bosch_braking, gas_pedal_force, stopping, CC.longActive,
                                                    brake_on, brake_release)
    self.gas_hold = (self.CP.carFingerprint == CAR.HONDA_ACCORD and not self.bosch_braking and
                     v_ego >= ACCORD_GAS_HOLD_MIN_SPEED and bool(getattr(CS, 'pcm_brake_switch', False)))
    if self.gas_hold:
      # a force at the gas floor sends GAS_COMMAND -30000 (create_acc_commands); the ramp restarts from zero
      self.gas = self.bosch_last_gas = 0.0
      gas_pedal_force = min(gas_pedal_force, CarControllerParams.BOSCH_GAS_LOOKUP_BP[0])
    self.command_accel = self.accel
    if self.brake_table is not None and self.bosch_braking and not stopping:
      self.command_accel = float(np.clip(brake_command(self.accel, self.brake_table.value(v_ego)),
                                         self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
    self.gas_history.append(self.gas)
    self.brake_history.append(self.command_accel if self.bosch_braking else 0.0)
    return self.command_accel, self.gas, gas_pedal_force, self.bosch_braking

  def _learn_tables(self, CS, gas_pedal_force, wind_brake_mps2):
    """Teach the per-speed tables from what the last command did, on steady commands only.

    Gas sample: the table force the gas sent one frame ago stood for, over the net force the powertrain produced
    (aEgo plus grade plus aero) beyond its free force.  Brake sample: aEgo over the accel sent while the Bosch brake
    was in charge.
    """
    v_ego = CS.out.vEgo
    if CS.out.brakePressed or v_ego <= 1.0:
      return
    gas_rail = self.params.BOSCH_GAS_LOOKUP_V[-1]
    if (len(self.gas_history) == STEADY_FRAMES and max(self.gas_history) - min(self.gas_history) < STEADY_GAS_UNITS and
        40.0 < self.bosch_last_gas < gas_rail - 50.0 and gas_pedal_force > self.params.BOSCH_GAS_LOOKUP_BP[0]):
      bp, lookup = self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V
      table_force = float(np.interp(self.bosch_last_gas, lookup, bp))
      net_force = (CS.out.aEgo + math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY +
                   wind_brake_mps2 * self.bosch_wind_factor - accord_gas_free_force(v_ego))
      if table_force > 0.05 and net_force > 0.15:
        self.gas_table.learn(v_ego, table_force / net_force)
    if (self.bosch_braking and self.bosch_last_gas <= 0.0 and len(self.brake_history) == STEADY_FRAMES and
        max(self.brake_history) < -0.3 and max(self.brake_history) - min(self.brake_history) < STEADY_BRAKE_MPS2):
      self.brake_table.learn(v_ego, CS.out.aEgo / self.command_accel)
