# StarPilot longitudinal control vs openpilot 1.0, and what the Galaxy toggles do

Source: `gitlab/stable` (StarPilot 7.1.2, commit `ca8a590ed6`), read with `git show`; working tree not read.
Paths below are relative to `openpilot/` unless they start with `opendbc_repo/`.
Target car: 2020 Accord (`HONDA_ACCORD`, Bosch, `openpilotLongitudinalControl=True`, no radar, vision leads).

Evidence key: **V** = verified in code; **W** = from a web fetch (summarised by a small model, treat as medium confidence); **U** = unverified / inferred.

## 0. Method and limits

- openpilot 1.0 release notes (W, `raw.githubusercontent.com/commaai/openpilot/master/RELEASES.md`): 1.0 (2026-12-15) makes "Autospeed" always on (stops at red lights, goes at green, slows for curves, set speed is a maximum; was Experimental mode), retunes personalities to be more distinct.
- Upstream master planner and longcontrol live under `openpilot/selfdrive/controls/lib/` in commaai (W). The summary said: `A_CRUISE_MIN = -0.5`, `A_FORCE_DECEL_MIN = -1.2`, candidates = min(MPC, cruise, e2e), `accel_boost` + `curve_offset` applied to the e2e candidate, personality only feeds MPC; stopping ramp `output_accel -= 1.0 * DT_CTRL` down to `CP.stopAccel`.
- StarPilot ships a frozen stock-planner copy: `starpilot/longitudinal/upstream/{planner,mpc,plannerd}.py` with `provenance.json` (upstream commit `521db4c825`, "Stock tuning and planner arithmetic unchanged", only SLC cap, developer tuning, predicted-speed cruise accel added). That copy is the best in-tree proxy for stock (V). It still has `A_CRUISE_MIN = -1.2` and still gates e2e behind `experimentalMode`, so it predates or differs from the 1.0 "Autospeed always on" change (U: I did not diff it against the 1.0 tag).
- I could not fetch the 1.0 tag's planner in full (summary only). Any "StarPilot differs from 1.0" statement about stock constants below is checked against the in-tree stock copy and flagged where it conflicts with the web summary.

## 1. Architecture: two planners, one selector

- `Use StarPilot Longitudinal Planner` (`UseStarPilotLongitudinalPlanner`, default On, V `common/params_keys.h`). `selfdrive/controls/plannerd.py:main()` -> `starpilot/longitudinal/planner_selection.py:run_selected()`. Off => `starpilot/longitudinal/upstream/plannerd.py` (stock-like planner, still supports SLC cap and developer tuning). Read once at planner start; applies next drive. (V)
- On => `plannerd.starpilot_main()` builds `LongitudinalPlanner` in `selfdrive/controls/lib/longitudinal_planner.py` (793 lines, vs ~200 in the stock copy) plus a stack of hosts (profiles, lane-gap, lead approach, Enhanced Stop, conditional mode, Curve, SLC, traffic mode, wheel coast). (V)
- `controlsd.py` / `longcontrol.py`: `LongControl` keeps stock state machine + PID but adds a `LongitudinalExtension` (`starpilot/longitudinal/extension.py`) for per-vehicle policies; final command capped by `starpilot/longitudinal/output_max.py:final_output` at 4.0 m/s^2 (`LongitudinalMaxOutputAcceleration` default 4.0, UI row refuses edits). Developer params (`longdev:*`, `developer_tuning.py`) can override actuator delay, max accel, start accel/speed, stop accel, stopping rate, stop speed per vehicle scope. (V)

## 2. Differences vs stock, by component

### 2.1 Planner (`longitudinal_planner.py` vs `upstream/planner.py`)

| Area | Stock copy | StarPilot | Ev |
|---|---|---|---|
| Cruise brake floor `A_CRUISE_MIN` | -1.2 | -0.5 (`A_CRUISE_MIN`), `A_FORCE_DECEL_MIN = -1.2` only when `forceDecel`. Upstream master reportedly also -0.5 (W), so this may not be a fork difference. | V/W |
| Cruise accel ceiling | `A_CRUISE_MAX_VALS=[1.6,1.2,0.8,0.6]` @ `[0,10,25,40]` m/s | Same base table, but replaced by selected acceleration profile / profile curve when active (min with `ACCEL_MAX` or `ACCEL_MAX_TAKEOFF`) | V |
| Cruise speed error | `v_cruise - v_ego` (or predicted speed) | Speed error divided by `CRUISE_ACCEL_RESPONSE_TIME=2.0` when v>=2.5 m/s and error>0 and not e2e/takeoff; SLC overshoot braking eased (jerk 0.15 m/s^3 until -0.3) | V |
| Throttle gate | `gasPressProbs[1] > 0.4` | Same on Honda (the 250 ms hold gate is Ioniq 6 only) | V |
| Personality follow time | 1.25/1.45/1.75 s (aggressive/standard/relaxed) | Same defaults, replaceable by profile (see 2.2) | V |
| MPC cost weights | `J_EGO=5`, `A_CHANGE=200`, `DANGER=100`, danger factor fixed | Same constants; per-profile factors 0.25-2.0 on accel-change, speed jerk and danger cost; `stop_jerk_scale` 0.32 (or 0.8 Elantra) during Enhanced Stop; `acceleration_change_scale` 1-2 for GV70 only | V |
| MPC lead model | radar/vision lead extrapolated with `aLeadK` | Adds `build_model_lead_trajectory`: fuses model lead trajectory with the radar/vision lead, requires prob>0.5, matching x/y/v, pessimistic blend near the stop distance; falls back to stock extrapolation. | V |
| MPC obstacles | lead 0, lead 1 | Adds optional Enhanced Stop stop line (`stop_line_m + STOP_DISTANCE`=6 m) and `extra_stopped_gap_m` (0-3.048 m, reduces lead obstacle below 5 m/s lead speed) | V |
| Follow time input | personality only | Accepts 0.5-3.0 s override | V |
| Candidates | min(MPC, cruise, [e2e if experimental]) | Adds Enhanced Stop distance target (Ioniq/Kona only), curve offset, accel boost, personality boost, encouragement; then post-processing chain (see 2.5) | V |
| FCW | `crash_cnt > 2` | Same (Subaru-only lead gate) | V |
| Downstream | clip to `[ACCEL_MIN, ACCEL_MAX]` | clip to accel ceiling (takeoff/dev max); `starpilotLongitudinalPlan` companion message published | V |

### 2.2 Profiles / "personalities" (`profile_runtime.py`, `profile_document.py`, `accel_profile.py`)

- Only active when: system long, `selfdriveState.enabled`, `carControl.longActive` (V). Otherwise stock behaviour.
- Defaults (fresh install, V `profile_document.py`): every personality's acceleration and braking = `selected_profile` (inherit global); global acceleration = `dom_default` ("StarPilot Default" = native/stock curve), global deceleration = `eco` ("Comfort"). Following = `dom_default`.
- **The Comfort default is not inert**: global braking `eco` => cruise brake magnitude 0.6 m/s^2 (global scale; 1.2 normal, 2.4 sport). In `longitudinal_planner.py` this sets `global_floor = -0.6` only when no braking-relevant lead, not stopping, no force-stop, no `shouldStop`, not standstill, no pedal press (V). Else floor is `A_CRUISE_MIN=-0.5`.
- Acceleration presets (m/s^2 at 0,5,10,15,20,25,40 m/s breakpoints in the 7-point table; gas, Akima interpolation): Comfort `[1.50,1.30,1.10,0.90,0.75,0.55,0.35]`, Normal `[2.00,1.80,1.55,1.30,1.05,0.85,0.55]`, Sport `[2.50,2.25,1.95,1.60,1.30,1.05,0.75]`, Sport+ `[3.50,3.20,2.80,2.35,1.90,1.55,1.15]`; Traffic `[1.10,0.87,0.67,0.53,0.44,0.34,0.23]`. EV and truck variants exist. Applied cap is also min'd with `ACCEL_MAX` / takeoff max (V `accel_profile.py`).
- Explicit personality braking presets are 0.5/1.0/2.0 m/s^2 (Comfort/Normal/Sport); global inherit uses 0.6/1.2/2.4 (V).
- Following presets: `close` 1.25->1.0 s (45->70 mph), `medium` 1.45->1.2, `far` 1.6->1.4, `traffic` 0.75->1.6 over 0-25 m/s (V). Param defaults (`CustomPersonalities` on): Aggressive 1.25/1.0, Standard 1.45/1.2, Relaxed 1.6/1.4 s; Traffic 0.75 s.
- Jerk factors (% of base weight, 25-200 %): defaults Aggressive 50, Standard 100, Relaxed 100, Traffic 50 (danger 100 everywhere) (V `params_keys.h`; stock jerk factor aggressive 0.5 otherwise 1.0).
- Changes fade in: follow +/-1 s/s, accel and brake +/-2 m/s^2 per s, jerk +/-2 per s (`ProfileSmoother`) (V).
- Lead / forceDecel / stop contexts keep native braking; profile cannot widen car accel range (V README).

### 2.3 Following / lead behaviour

- `follow_jerk.py`: GV70-only tracked-lead cost scale (V; `tracked_lead_scale` is Hyundai GV70). Not Honda.
- `lead_approach.py` (toggle `LeadApproachBuffer`): adds up to +0.162 s follow (`MAX_DELTA`) when closing >=0.75 m/s or lead braking >=0.2 m/s^2 and gap < desired + max(6 m, 0.35 v). For vision leads (radar False) needs `modelProb >= 0.85` and adds up to +0.216 s extra (gap deficit, slow-lead, closing). Rate +1.0 s/s up, -0.6 s/s down, total capped 3.0 s. Pure add-on, never reduces follow below base. Active only while long active, not standstill, no pedals, not `shouldStop`. (V)
- `lead_behavior.py:adjust` (always on when planner on, only with `conditional_handoff` key present, i.e. Driving Modes CEM/CCM selected, `traffic_mode is False`): in experimental mode, departure floor up to ~0.25-0.55 m/s^2 when stopped/slow with a pulling-away lead; inside-gap cap -0.65 m/s^2 max when closing and gap deficit > max(3 m, 15 %). (V)
- `lead_takeoff.py` + `lead_takeoff_preferences.py` (toggle `FasterLeadTakeoff`, default off, disabled in SafeMode): lead-departure floor 0.35 m/s^2 (0.18 creep), max-accel breakaway pulse at standstill; takeoff accel uses `ACCEL_MAX_TAKEOFF`; takeoff table `[3.5,3.5,3.5,1.7,3.2]` for total-accel limit. Needs Enhanced Stop perception frame (`takeoff_light_observed`). (V)
- `lane_change_gap.py` (toggle `lane_change:close_gap`, 0.75-1.0 s): follow ramps down at 0.6 s/s, back at 4 s/s; aborted by blindspot, standstill, lead braking >=0.8 m/s^2, stop intent. (V)
- `traffic_coast.py`: Corolla TSS2 only. `slc_coast`, `downhill_coast`: see toggles.

### 2.4 Stopping (`enhanced_stop*.py`, `longcontrol.py`)

- Enhanced Stops (`ForceStops`, default On): stops at model-predicted red lights and stop signs; builds a model-horizon distance, forces speed ceiling `sqrt(2*decel*(distance+offset-handoff))` with decel 0.65 (model) or 1.0 m/s^2 (sign), handoff 6.0 m for default tune, MPC stop-line obstacle `0.93*distance + offset`, MPC accel-change cost scaled 0.32 while forcing. `StopTune()` default applies to Honda; distance-braking `distance_control` is Ioniq/Kona only (V). `AlwaysHoldEnhancedStops` keeps hold until manual resume.
- Honda stop ramp: `vehicle_policy.stopping_decel_rate` -> `opendbc.car.honda.parameter_profiles.stopping_decel_rate` = **0.3 m/s^2 per s** for any eligible Honda long car (stock 1.0 m/s^2 per s, W). Applies in `LongControl.update` stopping state (`output_accel -= stopping_decel_rate*DT_CTRL` until `CP.stopAccel`). (V)
- Honda City 7G only: custom `forecast_should_stop` (not Accord). (V)

### 2.5 Post-processing chain (end of `LongitudinalPlanner.update`)

Order (V): experimental release -> `adjust_lead_behavior` -> Faster Takeoff -> far-follow (Niro) -> vision stop buffer (HKG) -> Traffic coast (Corolla) -> Ford/VW stop approach -> Tesla Model Y -> clip. Most car-specific hooks are no-ops for Honda.

### 2.6 e2e / experimental

- `ExperimentalMode` default On (V params). In StarPilot, e2e candidate = model `desiredAcceleration`, then adds `curve_offset` (gentle curve slowdown, -0.5 m/s^2 when lat accel >= 2.8 m/s^2 within 6 s, jerk 0.5), `AccelBoost` (gas press override boost, max +0.2), `PersonalityAccelBoost` (Aggressive bias +0.3 m/s^2 and +20 % of positive model accel; Standard 0.15 and 10 %; Relaxed 0), and `Encouragement` (below). Stock has only the gas-press `AccelBoost`.
- `encouragement.py`: "Add Extra Boost" / Converge to set speed. Up to +0.6 m/s^2 boost (plus up to +0.4 fast recovery) to climb to set speed when model coasts on clear road, v>=4.5 m/s, lateral accel <0.5 (converge: <2.0). Experimental mode only.
- Conditional mode (`conditional_mode/`, default `ModeChoice.STOCK`): switches Chill/E2E automatically; CEM defaults: lead, slower lead, stopped lead, stop lights on; `model_stop_s=7.7`; speeds 0. (V `preferences.py`)

### 2.7 controlsd / longcontrol changes

- `LongControl` accepts a `LongitudinalExtension` (Honda gets one only because `stopping_decel_rate != 1.0`, V `create_extension`). PID kp/ki come from `CP.longitudinalTuning` for Honda (Bosch kiBP `[0,5,35]`, kiV `[1.2,0.8,0.5]`, no kp; V `honda/interface.py`).
- Takeoff-eligible cars get a `TakeoffStart` state (`takeoffs.py`): U whether Honda qualifies (`takeoff_eligible`, not read).
- `controlsd`: `pid_accel_limits` from `CI.get_pid_accel_limits(..., faster_takeoffs)`; Honda Bosch: `(BOSCH_ACCEL_MIN=-3.5, 2.0 or ACCEL_MAX_TAKEOFF)` (V `honda/interface.py`, `values.py`). Final cap 4.0.
- Honda-side long (stable): `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py` road-load model (gas factor learning, wind brake table `[0,.049,.136,.267,.441]` at `[0,13.4,22.4,31.3,40.2]` m/s, brake-on threshold -0.12, release -0.02). (V)

## 3. Galaxy toggles that touch longitudinal

Galaxy pages come from `ui/feature_settings_owner.py` (snapshot builder) and descriptions from `galaxy/setting_descriptions.py`. Hub (V): Long Planner, Driving Modes, Curve Speed Controller, Speed Limit Controller, Wheel Controls, Developer Parameters (longitudinal), Driving Personalities (Aggressive/Standard/Relaxed/Traffic), Vehicle Settings (car-specific). Availability gate `authority("long")`: `openpilotLongitudinalControl` and not passive/dashcam/notCar (V, `galaxy/settings.py:_qualified`). The Accord with openpilot long passes.

Legend: "Honda" = applies to Accord on openpilot long, no radar.

### 3.1 Long Planner page (`FeaturePage.PROFILES`)

| Galaxy label | Param (default) | Read by | Behaviour | Honda |
|---|---|---|---|---|
| Use StarPilot Longitudinal Planner | `UseStarPilotLongitudinalPlanner` (1) | `planner_selection.run_selected` | Off runs `upstream/plannerd.py` (stock constants, A_CRUISE_MIN -1.2, personality T_FOLLOW, no profiles/stops/etc.). Next drive. Advanced level. | Yes |
| Enhanced Stops | `ForceStops` (1) | `enhanced_stop_runtime.EnhancedStopRuntime._preferences` | See 2.4. Needs long active; disabled in SafeMode. | Yes (generic tune) |
| Stop Distance Adjustment | `ForceStopDistanceOffset` (0, -20..20 "ft") | same, passed to `EnhancedStop.step(offset_ft)` | Added to the stop distance and MPC obstacle. Code adds the integer straight to a metres quantity (lines ~444/473 of `enhanced_stop.py`); unit conversion U. | Yes |
| Always Hold Enhanced Stops | `AlwaysHoldEnhancedStops` (0) | `enhanced_stop_runtime` (`always_hold_selected`) | Keeps stop held until manual resume even if light turns green. | Yes |
| Approaching lead buffer | `LeadApproachBuffer` (0) | `lead_approach_runtime.LeadApproachPreferences` -> `lead_approach.LeadApproach` | See 2.3: adds up to 0.162 s (radar) / 0.378 s (vision, prob>=0.85) of follow time. Accord is vision-only, so the vision branch applies. | Yes |
| Faster Takeoffs | `FasterLeadTakeoff` (0) | `lead_takeoff_preferences.TakeoffPreferences`, `LeadTakeoff`, `LongControl` | Raises cruise/plan accel ceilings to `ACCEL_MAX_TAKEOFF`, lead-departure floor 0.35 m/s^2, breakaway pulse. Accord interplay with its custom launch (`takeoff_eligible`) U. | Yes (partly U) |
| Add Extra Boost | `ConvergeToSetSpeed` (1) | `encouragement.NudgePreferences`/`Encouragement` | Experimental mode only; see 2.6. | Yes if experimental |
| Coast Downhills | `CoastDownhills` (0) | `downhill_coast.read_surplus`, planner `downhill_error` | Lets speed exceed set speed on descents (pitch -20..-0.57 deg); no throttle above set speed; speed error `limit-(v+a*delay)`. Needs StarPilot planner. | Yes (needs `deviceMotion` pitch) |
| Maximum Speed Above Set Speed | `DownhillSpeedSurplus` (0, 0-25 mph) | same | Allowance. | Yes |
| Low-Speed Cruise Start | `LowSpeedCruiseOnSet` (0) | `selfdrive/car/card.py` -> `cruise.VCruiseHelper.low_speed_on_set` | SET at current speed down to car's minimum engagement speed. | Yes |
| Disengage on Accelerator Pedal | `DisengageOnAccelerator` (0) | Safety/Panda (`opendbc safety`, `sd.disengage_on_accelerator`) | Gas press cancels openpilot. Shown only in Galaxy. | Honda safety support U |
| Selected Acceleration Profile | document `LongitudinalPersonalityProfiles.selectedAccelerationProfile` (`dom_default`) | `profile_runtime.resolve_selected_profiles` | See 2.2 tables. StarPilot Default = native curve. | Yes (gas tables) |
| Selected Deceleration Profile | `selectedDecelerationProfile` (`eco`) | same + planner `global_floor` | Cruise brake floor 0.6/1.2/2.4 m/s^2 for Comfort/Normal/Sport; default Comfort = -0.6 floor. Not applied with relevant lead/stop. | Yes |
| Extra stopped-lead distance | `extraStoppedGapM` in document (0, 0-3.048 m) | `long_mpc.update(extra_stopped_gap_m)` | Shrinks lead obstacle by gap x (1 - v_lead/5 clipped) so you stop farther back... see code: obstacle reduced, i.e. stop earlier behind slow/stopped leads. | Yes |
| Custom Following and Jerk | `CustomPersonalities` (0) | `profile_runtime.read_settings` | Master switch for per-personality follow/jerk values and legacy curves (3.3). | Yes |
| (hidden) Drive mode profiles | `DriveModeProfiles` etc. | `drive_mode.py` | Ioniq 6 only. | No |

### 3.2 Driving Modes (Conditional), Curve, SLC, Wheel

| Label | Param | Behaviour | Honda |
|---|---|---|---|
| Driving Modes (Auto/Chill/E2E) | `ConditionalModeConfig` JSON (default mode STOCK) | `conditional_mode/*`, planner host `ConditionalPlannerHost`; CEM triggers: speed, lead, slower lead, stopped lead, stop lights (`model_stop_s` 7.7 s), curves, signal; CCM (Chill) 45 mph / 35 mph with lead, margin 3 mph. | Yes, needs `longitudinal_supported` |
| Curve Speed Controller | `CurveSpeedController` (0) | `curve_speed/*` host; learns cornering comfort from your driving, caps cruise via `CurveCeiling`; NUDGE 0.15, active thresholds 0.5/0.25 m/s | Yes (`feature_longitudinal_supported`) |
| Pause while following a lead | `CurveSpeedControllerNoLead` (0) | Suppress curve cap with lead | Yes |
| Gentle Curve Slowdown | `GentleCurveSlowdown` (1) | Planner `CurveSpeed.update` -0.5 m/s^2 offset on e2e candidate, experimental mode only | Yes |
| Show Curve status | `ShowCSCStatus` (0) | Display only | Yes |
| Speed Limit Controller | `SpeedLimitController` (0) | `speed_limits/*`; planner `CruiseCeiling` caps cruise target to limit+offset below SET; offsets schedule `SLCOffsetSchedule`; sources `SLCPriority1..3` default Vision, Map Data, Off | Yes; Dashboard source not for Honda U |
| Match Speed Limit on Engage / confirmation / override / wheel override | `SLCOnEngage`, `SLCConfirmation`, `SLCOverrideMode`, `SLCWheelOverride` | Mostly set-speed/UX (card.py) | SLCOnEngage only shown when `not pcmCruise`; Accord on op-long qualifies |
| Custom cruise increments | `CustomCruise` (1.0), `CustomCruiseLong` (5.0) | `cruise_intervals.read_cruise_intervals` -> card set-speed step | Yes |

### 3.3 Driving Personalities (Aggressive / Standard / Relaxed / Traffic pages)

Only effective when `CustomPersonalities` is On (Traffic uses frozen defaults even when off).

- Per personality: Low-speed follow `{Name}Follow` (A 1.25 / S 1.45 / R 1.6 s) below 45 mph, High-speed follow `{Name}FollowHigh` (1.0 / 1.2 / 1.4 s) above 70 mph, linear between; range 0.5-3.0 s. (V `LEGACY_FOLLOW_BP`)
- Acceleration jerk, Deceleration jerk, Speed jerk, Speed decrease jerk, Danger jerk `{Name}Jerk*` (percent, 25-200). Accel-change weight uses acceleration_jerk when `aEgo>=0` else deceleration_jerk; speed weight uses speed_jerk when accelerating else speed_decrease_jerk; danger factor scales `DANGER_ZONE_COST`. (V planner `set_weights` call)
- End to End Boost Strength `{Name}PersonalityBoostStrength` (A 100, S 50, R 0, Traffic `TrafficPersonalityBoost` 200): scales `PersonalityAccelBoost` (clear road, experimental mode only).
- Per-category Preset pages (acceleration / braking / following) with 10 mph point editors (`LONG_PREFIX` keys): see 2.2 bounds: accel 0-3.5, braking 0.5-2.0 (Traffic 0.35), following 0.5-3.0.
- Traffic mode: toggled by wheel/UI gesture (`TrafficOwner`); follow 0.75 s at 0 m/s rising to the Aggressive value by 25 m/s, cruise brake 0.42 m/s^2, traffic accel table, all jerk 50 %.
- Which personality is live: `selfdriveState.personality` (stock follow-distance button / `LongitudinalPersonality` default standard). Honda wheel mapping of the distance button U.

### 3.4 Other

- Developer Parameters (longitudinal), key prefix `longdev:`, saved per vehicle scope in `LongitudinalDeveloperPreferences`: Actuator Delay 0.01-1.0 s (planner `action_t`), Maximum Acceleration 0.1-3.5, Start Acceleration 0.1-3.5 (below Start Speed), Stop Acceleration -4..-0.05 (CP.stopAccel override), Stopping Rate 0.05-2.0 m/s^2/s (overrides the Honda 0.3), Start Speed 0.01-1.0 m/s (longcontrol), Stop Speed 0.01-1.0 m/s (`should_stop`). (V `developer_tuning.py`, `longcontrol.py`, planner `__init__`)
- Use vision-only ACC (`UseVOACC`, 0, device settings): `radard.py:462`; leads built only from `modelV2.leadsV3` via `get_lead` with `{}` tracks, `low_speed_override=False`. Takes precedence over the `honda_bosch_a` radar lead builder. Next drive. For a radarless Accord it should be a no-op vs the normal path; relevant only if the radar path were active. (V)
- Alpha Longitudinal (`AlphaLongitudinalEnabled`): enables openpilot long on the car; next drive (V description).
- Vehicle Settings page (Toyota auto-hold, GM, Subaru, Tesla, etc.): none are Honda (V list in `feature_settings_owner.py`). `LongPitch` (Grade Compensation) is GM-only (V `_long_pitch_capability`), not Honda; Honda's grade term is in `bosch_longitudinal.py` and is always on.
- Wheel Controls / Traffic Mode toggle / Force Coast / Pulse and Glide (`wheel:*`, `PulseGlideSpeedDelta` 5.0): `controllers/coast.py` `CoastRuntime`; assignable wheel actions that cap speed ceiling or brake floor (`coast_plan`). Honda button availability U.
- Driver-state GM/Hyundai/Toyota/Ford/VW items in `DESCRIPTIONS` (VoltSNG, GMAutoHold, Subaru*, ToyotaAutoHold, Ford*, Tesla*, EVTuning, TruckTuning, GMLongitudinalTune, etc.) do not apply to the Accord.

## 4. Top items for the Accord

1. `UseStarPilotLongitudinalPlanner` - master switch; Off gives stock constants.
2. Selected Deceleration Profile (default Comfort = -0.6 m/s^2 cruise brake floor) and `A_CRUISE_MIN=-0.5`: caps non-lead braking; lead/stop paths exempt.
3. Selected Acceleration Profile (default StarPilot Default = stock table 1.6/1.2/0.8/0.6).
4. Enhanced Stops (+ offset, hold): model-based stop lines with 0.32 accel-change cost, 6 m handoff, plus Honda 0.3 m/s^2/s stop ramp.
5. Approaching lead buffer: vision-lead branch up to +0.378 s follow time.
6. Faster Takeoffs: 0.35 m/s^2 departure floor and takeoff accel ceilings.
7. Custom Following and Jerk + personality Follow / Jerk values.
8. Extra stopped-lead distance (0-3.048 m).
9. Add Extra Boost + End to End Boost Strength + Driving Modes (experimental mode only).
10. Curve Speed Controller / Gentle Curve Slowdown / Speed Limit Controller (cruise ceilings).
11. Developer Parameters (actuator delay, stopping rate, start accel).
12. Coast Downhills, Low-Speed Cruise Start, custom cruise increments.

## 5. Not traced or unverified

- Whether `takeoffs.takeoff_eligible` / `TakeoffStart` admits the Accord (file not read).
- Unit handling of `ForceStopDistanceOffset` (stated "ft"; code adds raw value).
- Honda handling of Disengage on Accelerator in Panda safety, wheel/coast gesture availability, distance-button personality mapping.
- Exact Speed Limit Controller / Curve Speed Controller internals (`speed_limits/*`, `curve_speed/*`) beyond defaults and ceilings.
- Whether the stock copy equals upstream 1.0 (A_CRUISE_MIN and experimental gating conflict with the web summary of master).
- Operator branch `render-sim` has Accord-specific changes (radar policy, lead handling, gas factor) that are not in `gitlab/stable`; this report covers only stable.
