"""The Accord's lead with Array B on: vision and the radar's own tracks. The CAN object feed does not reach it."""
import pytest

from opendbc.car import structs
from openpilot.cereal import messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import RadarD
from openpilot.starpilot.car.honda import radar_array_b
from openpilot.starpilot.car.honda.radar_array_b import TRACK_ID, ArrayBLeadPolicy
from openpilot.starpilot.car.honda.radar_range_only import RangeOnlyLeadPolicy
from openpilot.starpilot.car.honda.tests.test_radar_pipeline import source_tick

SEEN = 3.95          # where vision puts the stopped car, in the radar's frame
REAR, SECOND, AHEAD = 8, 15, 10   # the slots of route 00000091 at the stoplight: its rear, a second return, the car ahead


def slot(number, d, v_rel=0.0, y=0.0, **more):
  return dict(dict(slot=number, rtid=300 + number, age=40, stage="measured", ghost=False, flags=0xE040, dRel_m=d, yRel_m=y,
                   vRel_mps=v_rel, ax_mps2=0.0, kin_age_ms=20.0, lat_valid=True, trust_accel=True, op_track_id=None), **more)


def can_object(d, v_rel=0.0):
  rr = structs.RadarData()
  point = rr.init('points', 1)[0]
  point.trackId, point.dRel, point.yRel, point.vRel = 30, d, -0.4, v_rel
  point.deprecated.measured = True
  return rr


class Drive:
  def __init__(self, speed=0.0, seen=SEEN, lead_speed=None):
    self.sm = messaging.SubMaster(['modelV2', 'carState', 'radarTracks'])
    self.radar = RadarD(honda_bosch_a_radar=True, honda_bosch_a_range_only=True, honda_bosch_a_xcp_assist=True)
    self.policy = self.radar.honda_bosch_a
    self.policy._xcp_path = None
    self.tick, self.speed, self.seen, self.lead_speed, self.sure, self.lateral = 0, speed, seen, lead_speed, 0.99, 0.0

  def step(self, slots, can=None, cycles=1):
    """Run radard cycles with these slots in the snapshot, each read anew, and this CAN object. Returns leadOne."""
    for _ in range(cycles):
      stamp = 1_000_000_000 + self.tick * 50_000_000
      listed = None if slots is None else [dict(s, kin_updated_ns=stamp - 20_000_000) for s in slots]
      self.policy.set_xcp_snapshot(None if listed is None else {"mono_ns": stamp, "targets": listed})
      source_tick(self.sm, self.tick, can if can is not None else structs.RadarData(), speed=self.speed, probability=self.sure,
                  distance=self.seen, standstill=self.speed == 0.0, lead_speed=self.lead_speed, lateral=self.lateral)
      self.radar.update(self.sm, self.sm['radarTracks'])
      self.tick += 1
    return self.radar.radar_state.leadOne


def test_radard_gives_the_accord_this_policy_only_with_array_b_on():
  assert type(Drive().policy) is ArrayBLeadPolicy
  assert type(RadarD(honda_bosch_a_radar=True, honda_bosch_a_range_only=True).honda_bosch_a) is RangeOnlyLeadPolicy


def test_a_can_object_born_beyond_the_stopped_car_is_never_the_lead():
  drive = Drive()
  lead = drive.step([slot(REAR, 4.2), slot(SECOND, 5.8), slot(AHEAD, 13.9)], cycles=10)
  assert lead.radar and lead.radarTrackId == TRACK_ID + REAR and lead.dRel == pytest.approx(4.2, abs=0.01)
  for _ in range(12):                                           # the feed's object at 7.94 m, 0.6 s
    lead = drive.step([slot(REAR, 4.2), slot(SECOND, 5.8), slot(AHEAD, 13.9)], can_object(7.94))
    assert lead.radarTrackId == TRACK_ID + REAR and lead.dRel == pytest.approx(4.2, abs=0.01)
  assert 30 in drive.radar.tracks and TRACK_ID + REAR not in drive.radar.tracks   # the CAN tracks stay what the feed gave


def test_with_no_slot_the_lead_is_the_vision_lead_whatever_the_feed_says():
  drive = Drive()
  for slots in ([], None):                                      # nothing listed; no snapshot at all
    lead = drive.step(slots, can_object(7.94), cycles=10)
    assert lead.present and not lead.radar and lead.dRel == pytest.approx(SEEN, abs=0.01)


def test_the_lead_carries_the_slots_range_and_doppler_speed():
  drive = Drive(speed=25.0, seen=41.0)                          # vision: 41 m, holding our speed
  lead = drive.step([slot(33, 40.0, v_rel=-2.0)], can_object(38.0, v_rel=-6.0), cycles=40)
  assert lead.radar and lead.radarTrackId == TRACK_ID + 33
  assert lead.dRel == pytest.approx(40.0 - 2.0 * 0.02, abs=0.01)   # the read, moved on by its 20 ms of age
  assert lead.vRel == pytest.approx(-2.0) and lead.vLead == pytest.approx(23.0)
  assert lead.vLeadK == pytest.approx(23.0, abs=0.05) and abs(lead.aLeadK) < 0.1


def test_a_nearer_slot_is_taken_at_once_and_a_further_one_only_when_the_nearer_went_unseen():
  drive = Drive()
  assert drive.step([slot(SECOND, 5.8)], cycles=10).radarTrackId == TRACK_ID + SECOND
  assert drive.step([slot(REAR, 4.2, age=3), slot(SECOND, 5.8)]).radarTrackId == TRACK_ID + SECOND   # too young a track
  assert drive.step([slot(REAR, 4.2), slot(SECOND, 5.8)], cycles=3).dRel == pytest.approx(4.2, abs=0.01)
  held = int(radar_array_b.COAST_S / DT_MDL)
  for _ in range(held):                                         # the rear's read goes stale: it is not listed
    assert drive.step([slot(SECOND, 5.8)]).dRel == pytest.approx(4.2, abs=0.01)
  assert drive.step([slot(SECOND, 5.8)], cycles=2).radarTrackId == TRACK_ID + SECOND


def test_an_unread_slot_coasts_at_its_last_speed():
  drive = Drive(speed=20.0, seen=30.0, lead_speed=18.0)
  drive.step([slot(33, 30.0, v_rel=-2.0)], cycles=20)
  lead = drive.step([], cycles=10)
  assert lead.radar and lead.dRel == pytest.approx(30.0 - 2.0 * 0.02 - 2.0 * 10 * DT_MDL, abs=0.02) and lead.vRel == pytest.approx(-2.0)
  assert not drive.step([], cycles=int(radar_array_b.COAST_S / DT_MDL)).radar


def test_a_range_that_steps_is_not_taken_until_it_stays():
  drive = Drive(speed=20.0, seen=30.0)
  drive.step([slot(33, 30.0)], cycles=20)
  stays = int(radar_array_b.STEP_S / DT_MDL)
  for _ in range(stays):                                        # another class of the same object: 5.8 m further on
    assert drive.step([slot(33, 35.8)]).dRel == pytest.approx(30.0, abs=0.01)
  assert drive.step([slot(33, 30.0)], cycles=3).dRel == pytest.approx(30.0, abs=0.01)   # its flags were read: back
  drive.step([slot(33, 35.8)], cycles=stays)
  lead = drive.step([slot(33, 35.8)], cycles=5)                 # it stayed: the object is there
  assert lead.radar and lead.dRel == pytest.approx(35.8, abs=0.01)


def test_a_slot_outside_radards_bounds_of_the_vision_lead_is_not_that_lead():
  drive = Drive(speed=20.0, seen=30.0)
  lead = drive.step([slot(AHEAD, 45.0)], cycles=10)             # 15 m beyond: more than a quarter of the range
  assert lead.present and not lead.radar and lead.dRel == pytest.approx(30.0, abs=0.01)
  lead = drive.step([slot(REAR, 34.0)], cycles=10)
  assert lead.radar and lead.dRel == pytest.approx(34.0, abs=0.01)


def test_the_leads_track_is_kept_for_a_while_after_vision_stops_agreeing_with_it():
  drive = Drive(speed=20.0, seen=40.0)
  assert drive.step([slot(33, 40.0)], cycles=20).radarTrackId == TRACK_ID + 33
  drive.seen = 80.0                                             # vision goes to something far beyond; no slot there
  for _ in range(int(radar_array_b.KEEP_S / DT_MDL)):
    lead = drive.step([slot(33, 40.0)])
    assert lead.radar and lead.radarTrackId == TRACK_ID + 33 and lead.dRel == pytest.approx(40.0, abs=0.01)
  lead = drive.step([slot(33, 40.0)], cycles=3)
  assert lead.present and not lead.radar and lead.dRel == pytest.approx(80.0, abs=0.01)


def test_the_lead_does_not_hop_to_a_further_return_but_takes_a_nearer_track_at_once():
  drive = Drive(speed=20.0, seen=40.0)
  assert drive.step([slot(33, 40.0)], cycles=20).radarTrackId == TRACK_ID + 33
  drive.seen = 43.5                                             # vision now fits the second return better
  for _ in range(60):
    assert drive.step([slot(33, 40.0), slot(34, 43.0)]).radarTrackId == TRACK_ID + 33
  drive.seen = 36.0                                             # a car cuts in
  lead = drive.step([slot(33, 40.0), slot(34, 43.0), slot(35, 36.0)], cycles=1)
  assert lead.radarTrackId == TRACK_ID + 35 and lead.dRel == pytest.approx(36.0, abs=0.01)


@pytest.mark.parametrize("refused", [dict(stage="coasting"), dict(ghost=True), dict(flags=0xF040), dict(flags=0xE060),
                                     dict(lat_valid=False), dict(dRel_m=0.0)])
def test_a_slot_radard_would_refuse_is_no_track(refused):
  drive = Drive()
  lead = drive.step([slot(REAR, 4.2, **refused)], cycles=10)
  assert not lead.radar and not drive.policy.array_tracks


def test_stopped_behind_a_car_the_lead_is_not_left_for_the_car_beyond_when_vision_goes_there():
  drive = Drive(seen=7.0)                                       # route 00000091, 264 s: slots 7 and 39
  cars = [slot(7, 7.4), slot(39, 11.4, y=0.3)]
  assert drive.step(cars, cycles=10).radarTrackId == TRACK_ID + 7
  drive.seen = 12.6
  for _ in range(40):
    lead = drive.step(cars)
    assert lead.radar and lead.radarTrackId == TRACK_ID + 7 and lead.dRel == pytest.approx(7.4, abs=0.01)
  lead = drive.step([slot(39, 11.4, y=0.3)], cycles=int(radar_array_b.COAST_S / DT_MDL) + 3)   # the near car left
  assert lead.radarTrackId == TRACK_ID + 39


def r97_turn():
  """Route 00000097 at 801.5 s: in a turn, a stopped return 11.6 m out in our path; vision's lead 15 m out, 7.6 m aside."""
  drive = Drive(speed=7.0, seen=16.7 - 1.52, lead_speed=8.1)
  drive.lateral = -7.6
  return drive, [slot(31, 11.6, v_rel=-7.0, y=-0.9)]


def test_vision_is_not_matched_to_a_track_off_to_its_side():
  drive, stopped = r97_turn()
  lead = drive.step(stopped, cycles=10)
  assert lead.present and not lead.radar and lead.dRel == pytest.approx(drive.seen, abs=0.01)
  assert not drive.radar.radar_state.leadTwo.radar


def test_radards_own_match_still_takes_it():
  from openpilot.selfdrive.controls import radard
  drive, stopped = r97_turn()
  drive.step(stopped, cycles=10)
  vision = drive.sm['modelV2'].leadsV3[0]
  tracks = drive.policy.array_tracks
  stock = radard.get_lead(7.0, True, tracks, vision, 7.0, 0.99)
  assert stock['radar'] and stock['radarTrackId'] == TRACK_ID + 31
  assert stock == radard.get_lead(7.0, True, tracks, vision, 7.0, 0.99, match=radard.match_vision_to_track)
  assert radard.get_lead(7.0, True, tracks, vision, 7.0, 0.99, match=radar_array_b.match_beside)['radar'] is False


def test_far_out_a_track_aside_by_more_than_keep_dy_still_matches():
  drive = Drive(speed=25.0, seen=80.0)
  drive.lateral = -0.3
  lead = drive.step([slot(33, 80.0, y=3.2)], cycles=10)        # 2.9 m aside, inside 5% of 80 m
  assert lead.radar and lead.radarTrackId == TRACK_ID + 33


def test_close_in_the_radar_lead_reads_no_further_than_vision_allows():
  drive = Drive(seen=4.0)
  lead = drive.step([slot(REAR, 7.0)], cycles=10)               # 3 m beyond the rear bumper
  assert lead.radar and lead.radarTrackId == TRACK_ID + REAR and lead.dRel == pytest.approx(4.5, abs=0.01)
  assert lead.vRel == pytest.approx(0.0) and lead.vLead == pytest.approx(0.0)


def test_the_bound_meets_radards_gate_at_20_m():
  drive = Drive(speed=10.0, seen=14.0, lead_speed=10.0)
  assert drive.step([slot(33, 18.0)], cycles=10).dRel == pytest.approx(14.0 + 2.75, abs=0.01)   # 0.5 + 4.5 * 6/12
  drive = Drive(speed=10.0, seen=22.0, lead_speed=10.0)
  assert drive.step([slot(33, 25.0)], cycles=10).dRel == pytest.approx(25.0, abs=0.01)


def test_unsure_vision_does_not_bound_the_radar_lead():
  drive = Drive(seen=4.0)
  drive.sure = 0.4
  lead = drive.step([slot(REAR, 7.0)], cycles=10)               # radard's low-speed lead: no vision to bound it by
  assert lead.radar and lead.dRel == pytest.approx(7.0, abs=0.01)


def test_a_short_read_vision_never_vouched_for_is_floored():
  drive = Drive(speed=2.0, seen=6.9, lead_speed=0.1)            # route 0000009b at 142.10 s: radar 1.8 m, vision 6.9 m
  lead = drive.step([slot(15, 1.8)], cycles=10)
  assert lead.radar and lead.radarTrackId == TRACK_ID + 15 and lead.dRel == pytest.approx(6.9 - 2.0, abs=0.01)
  assert lead.vRel == pytest.approx(0.0)                        # the track and its speed stay


def test_a_track_from_the_side_is_not_floored_until_it_has_been_in_the_path_a_while():
  drive = Drive(speed=2.0, seen=6.9)
  assert not drive.step([slot(15, 1.8, y=3.0)], cycles=10).radar
  assert drive.step([slot(15, 1.8)]).dRel == pytest.approx(1.8, abs=0.01)                  # cutting in: as read
  assert drive.step([slot(15, 1.8)], cycles=int(radar_array_b.CUT_IN_S / DT_MDL)).dRel == pytest.approx(4.9, abs=0.01)


def test_a_track_is_not_floored_while_vision_itself_comes_nearer():
  drive = Drive(speed=2.0, seen=12.0)
  drive.step([], cycles=10)
  drive.seen = 6.9                                              # vision finds the nearer car too
  assert drive.step([slot(15, 3.0)]).dRel == pytest.approx(3.0, abs=0.01)
  assert drive.step([slot(15, 3.0)], cycles=int(radar_array_b.CUT_IN_S / DT_MDL)).dRel == pytest.approx(4.9, abs=0.01)


def test_a_vouched_track_is_floored_once_it_is_only_coasting():
  drive = Drive(speed=3.0, seen=7.0, lead_speed=0.0)
  assert drive.step([slot(15, 6.0, v_rel=-3.0)], cycles=2).dRel == pytest.approx(6.0, abs=0.2)
  lead = drive.step([], cycles=15)                              # unread: it coasts on toward 3.7 m
  assert lead.radar and lead.dRel == pytest.approx(5.0, abs=0.01)


def test_no_vision_no_far_class_low_speed_lead():
  drive = Drive(speed=2.0)
  drive.sure = 0.3
  assert not drive.step([slot(12, 4.0, flags=0xE240)], cycles=10).present   # route 0000009b at 865 s: driven through
  lead = drive.step([slot(13, 4.0)], cycles=10)
  assert lead.radar and lead.radarTrackId == TRACK_ID + 13 and lead.dRel == pytest.approx(4.0, abs=0.01)


def pulling_away(drive, rear_v_rel, second, cycles):
  """Route 000000a3 at 68783 s: the car ahead pulls away from the stop; its rear slot opens, a second return stays."""
  lead = None
  for _ in range(cycles):
    drive.seen += (drive.lead_speed - drive.speed) * DT_MDL
    lead = drive.step([slot(REAR, drive.seen, v_rel=rear_v_rel), second])
  return lead


def test_a_coasting_stopped_return_vision_says_is_moving_does_not_take_the_low_speed_lead():
  drive = Drive()
  drive.step([slot(REAR, SEEN), slot(SECOND, 4.9)], cycles=20)   # stopped behind it: both returns read 0 m/s
  drive.speed, drive.lead_speed = 0.5, 1.8
  lead = pulling_away(drive, 1.3, slot(SECOND, 4.9, v_rel=-0.5, coasted=True), cycles=30)   # the rear opens past it
  assert drive.seen > 4.9 + 0.5
  assert lead.radar and lead.radarTrackId == TRACK_ID + REAR and lead.vLead == pytest.approx(1.8, abs=0.1)
  assert TRACK_ID + SECOND in drive.policy.array_tracks, 'hidden from the choice, still a track'


def test_a_measured_stopped_return_keeps_radards_low_speed_override():
  drive = Drive()
  drive.step([slot(REAR, SEEN), slot(SECOND, 4.9)], cycles=20)
  drive.speed, drive.lead_speed = 0.5, 1.8
  lead = pulling_away(drive, 1.3, slot(SECOND, 4.9, v_rel=-0.5), cycles=30)   # its Doppler is measured: it stands
  assert lead.radarTrackId == TRACK_ID + SECOND and lead.modelProb == 0.0


def test_unsure_vision_leaves_radards_low_speed_override_as_it_was():
  drive = Drive()
  drive.step([slot(REAR, SEEN), slot(SECOND, 4.9)], cycles=20)
  drive.sure, drive.speed, drive.lead_speed = 0.8, 0.5, 1.8
  lead = pulling_away(drive, 1.3, slot(SECOND, 4.9, v_rel=-0.5, coasted=True), cycles=30)
  assert lead.radarTrackId == TRACK_ID + SECOND and lead.modelProb == 0.0


def test_a_coasting_track_stays_the_lead_when_vision_jumps_to_the_car_beyond():
  # Route 000000a3 at 68019 s: creeping behind a car at 6 m, vision jumped from 7.5 to 17 m (to the car beyond).
  drive = Drive(speed=0.7, seen=6.6, lead_speed=0.7)
  assert drive.step([slot(REAR, 6.6)], cycles=20).radarTrackId == TRACK_ID + REAR
  drive.lead_speed = 1.7
  for seen in (12.7, 16.7):                                   # 6-10 m out, in 0.15 s each
    drive.seen = seen
    lead = drive.step([slot(REAR, 6.6, v_rel=-0.7, coasted=True)], cycles=3)
    assert lead.radar and lead.radarTrackId == TRACK_ID + REAR


def test_a_stopped_track_nearer_than_vision_still_takes_the_low_speed_lead():
  drive = Drive(speed=3.0, seen=12.0, lead_speed=3.0)
  lead = drive.step([slot(AHEAD, 12.0), slot(SECOND, 5.0, v_rel=-3.0, coasted=True)], cycles=10)   # 7 m nearer: another car
  assert lead.radar and lead.radarTrackId == TRACK_ID + SECOND and lead.vLead == pytest.approx(0.0, abs=0.05)


def test_a_coasted_lead_slot_vision_says_is_pulling_away_is_left_for_vision():
  # Route 000000a3 at 68706 s: the lead's slot coasted at -0.1 m/s and closed to 3.4 m; vision had it at 7 m, 2-3.8 m/s.
  drive = Drive(speed=3.0, seen=6.0, lead_speed=3.0)
  assert drive.step([slot(REAR, 6.0)], cycles=10).radarTrackId == TRACK_ID + REAR
  drive.lead_speed = 2.5
  lead = drive.step([slot(REAR, 6.0, v_rel=-3.1, coasted=True)], cycles=5)
  assert lead.present and not lead.radar and lead.vLead == pytest.approx(2.5, abs=0.05)
  drive.lead_speed = 3.0
  lead = drive.step([slot(REAR, 6.0)], cycles=2)                # measured again, and vision agrees
  assert lead.radar and lead.radarTrackId == TRACK_ID + REAR


def test_at_speed_a_measured_track_off_visions_speed_stays_the_lead():
  drive = Drive(speed=9.3, seen=7.0, lead_speed=9.9)            # route a3 at 68202 s: Doppler 8.6 m/s, vision 9.9
  lead = drive.step([slot(REAR, 7.0, v_rel=-0.7)], cycles=10)
  assert lead.radar and lead.radarTrackId == TRACK_ID + REAR and lead.vLead == pytest.approx(8.6, abs=0.05)


def falling(drive, slot_number, d, v_rel, cycles, decel=8.0, **more):
  """The slot's Doppler speed falls at `decel` and its range follows it, read anew each cycle. Returns leadOne."""
  for _ in range(cycles):
    v_rel -= decel * DT_MDL
    d += v_rel * DT_MDL
    lead = drive.step([slot(slot_number, d, v_rel=v_rel, **more)])
  return lead, d, v_rel


def test_a_measured_track_that_falls_away_from_a_steady_vision_lead_is_left_for_vision():
  # Route 000000a9 at 63459 s: 14 m/s behind a car 25 m out; its track swung to -8.7 m/s and 6 m short in 0.9 s.
  drive = Drive(speed=14.1, seen=24.7, lead_speed=12.5)
  assert drive.step([slot(22, 24.7, v_rel=-1.6)], cycles=30).radarTrackId == TRACK_ID + 22
  lead, d, v_rel = falling(drive, 22, 24.7, -1.6, cycles=12)
  assert d < 24.7 - 2.0 and v_rel < -6.0
  assert lead.present and not lead.radar and lead.vLead == pytest.approx(12.5, abs=0.05)
  assert lead.dRel == pytest.approx(24.7, abs=0.01)
  second = drive.radar.radar_state.leadTwo
  assert not second.radar, 'the second vision lead is the same car'
  lead = drive.step([slot(22, d, v_rel=v_rel, coasted=True)], cycles=5)   # the radar coasts it,
  assert not lead.radar
  for _ in range(round(radar_array_b.COAST_S / DT_MDL)):                 # drops it, and `unread` carries it on
    lead = drive.step([])
    assert not lead.radar and lead.dRel == pytest.approx(24.7, abs=0.01)


def test_a_lead_that_really_brakes_takes_visions_range_with_it_and_stays_the_radar_lead():
  drive = Drive(speed=14.1, seen=24.7, lead_speed=12.5)
  drive.step([slot(22, 24.7, v_rel=-1.6)], cycles=30)
  d, v_rel = 24.7, -1.6
  for _ in range(16):
    v_rel -= 8.0 * DT_MDL
    d += v_rel * DT_MDL
    drive.seen = d + 0.3                                        # vision follows the car, a frame or two behind
    lead = drive.step([slot(22, d, v_rel=v_rel)])               # and still reads its speed as it was
    assert lead.radar and lead.radarTrackId == TRACK_ID + 22
  assert lead.vLead < 12.5 - 5.0 and lead.dRel == pytest.approx(d, abs=0.5)


def test_a_track_vision_left_for_the_car_beyond_is_not_one_that_fell():
  # The lead slows to turn off and vision moves on to the car ahead of it: the track is nearer and slower, and stays.
  drive = Drive(speed=14.1, seen=24.7, lead_speed=12.5)
  drive.step([slot(22, 24.7, v_rel=-1.6)], cycles=30)
  drive.seen, drive.lead_speed = 45.0, 14.0
  lead, d, v_rel = falling(drive, 22, 24.7, -1.6, cycles=16)
  assert lead.radar and lead.radarTrackId == TRACK_ID + 22 and lead.dRel == pytest.approx(d, abs=0.5)


def test_a_fallen_track_is_the_lead_again_once_its_speed_is_visions():
  drive = Drive(speed=14.1, seen=24.7, lead_speed=12.5)
  drive.step([slot(22, 24.7, v_rel=-1.6)], cycles=30)
  lead, d, v_rel = falling(drive, 22, 24.7, -1.6, cycles=12)
  assert not lead.radar
  drive.seen, drive.lead_speed = d, 14.1 + v_rel                # vision comes to where the track is, at its speed
  lead = drive.step([slot(22, d, v_rel=v_rel)], cycles=8)
  assert lead.radar and lead.radarTrackId == TRACK_ID + 22


def test_a_coasted_slot_hidden_from_the_lead_is_not_the_second_lead_either():
  # Route 000000a3 at 68707 s: hidden from leadOne only, the coasting slot was leadTwo down to 2.8 m; the planner brakes for both.
  drive = Drive(speed=3.0, seen=6.0, lead_speed=3.0)
  drive.step([slot(REAR, 6.0)], cycles=10)
  assert drive.radar.radar_state.leadTwo.radarTrackId == TRACK_ID + REAR
  drive.lead_speed = 2.5
  drive.step([slot(REAR, 6.0, v_rel=-3.1, coasted=True)], cycles=5)
  second = drive.radar.radar_state.leadTwo
  assert not second.radar and (not second.present or second.vLead == pytest.approx(2.5, abs=0.05))
