from types import SimpleNamespace
from typing import Any

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.acspilot.selfdrive.controls.controlsd_ac import ControlsAC
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.latcontrol import LatControl


class FakeSubMaster(dict):
  def __init__(self, **services):
    super().__init__({
      'carState': car.CarState.new_message(vCruiseCluster=V_CRUISE_UNSET),
      'radarState': log.RadarState.new_message(),
      'driverMonitoringState': log.DriverMonitoringState.new_message(),
      'driverAssistanceAC': custom.DriverAssistanceAC.new_message(),
      'onroadEventsAC': custom.OnroadEventsAC.new_message(),
    })
    self.update(services)
    self.valid = dict.fromkeys(self, True)


def _sm(**services) -> Any:
  return FakeSubMaster(**services)


def make_controls(override_speed=None, metric=True, op_long=True):
  params = Params()
  params.put_bool("IsMetric", metric, block=True)
  if override_speed is not None:
    params.put("StockAccOverrideSpeed", override_speed, block=True)
  return ControlsAC(car.CarParams.new_message(openpilotLongitudinalControl=op_long), params)


class TestStockAccOverride(OpenpilotTestCase):
  @parameterized.expand([(None,), (0,)])
  def test_never_armed_when_unset_or_zero(self, speed):
    CS = car.CarState.new_message(vCruiseCluster=145., vEgoCluster=60.)
    assert not make_controls(speed).state_control_ac(_sm(carState=CS), True).stockAccOverrideArmed

  @parameterized.expand([(True, 99., False), (True, 101., True), (False, 160., False), (False, 162., True)])
  def test_arms_on_set_speed(self, metric, v_cruise_kph, armed):
    # ego speed is irrelevant once a set speed exists
    CS = car.CarState.new_message(vCruiseCluster=v_cruise_kph, vEgoCluster=0. if armed else 80.)
    CC_AC = make_controls(100, metric).state_control_ac(_sm(carState=CS), True)
    assert CC_AC.stockAccOverrideArmed == armed
    assert CC_AC.stockAccOverrideActive == armed

  def test_ego_speed_without_set_speed(self):
    ctrl = make_controls(100)
    for v_kph, armed in ((99., False), (101., True)):
      CS = car.CarState.new_message(vCruiseCluster=V_CRUISE_UNSET, vEgoCluster=v_kph * CV.KPH_TO_MS)
      assert ctrl.state_control_ac(_sm(carState=CS), True).stockAccOverrideArmed == armed

  def test_armed_but_inactive_when_disengaged(self):
    CS = car.CarState.new_message(vCruiseCluster=120.)
    CC_AC = make_controls(100).state_control_ac(_sm(carState=CS), False)
    assert CC_AC.stockAccOverrideArmed and not CC_AC.stockAccOverrideActive

  def test_requires_openpilot_longitudinal(self):
    CS = car.CarState.new_message(vCruiseCluster=120.)
    assert not make_controls(100, op_long=False).state_control_ac(_sm(carState=CS), True).stockAccOverrideArmed

  def test_override_event_blocks_longitudinal(self):
    sm = _sm()
    assert not ControlsAC.override_longitudinal_ac(sm)
    sm['onroadEventsAC'] = custom.OnroadEventsAC.new_message(events=[{"name": "stockAccOverride", "overrideLongitudinal": True}])
    assert ControlsAC.override_longitudinal_ac(sm)


class TestCarFeed(OpenpilotTestCase):
  @parameterized.expand([
    ((True, 30.), (False, 0.), 30.),
    ((True, 30.), (True, 20.), 20.),
    ((True, 20.), (True, 30.), 20.),
    ((False, 0.), (True, 25.), 25.),
    ((False, 10.), (False, 10.), 0.),
  ])
  def test_closest_lead(self, one, two, expected):
    rs = log.RadarState.new_message(leadOne={"present": one[0], "dRel": one[1], "aLeadK": -1.},
                                    leadTwo={"present": two[0], "dRel": two[1], "aLeadK": -1.})
    sm = _sm(radarState=rs)
    hud = make_controls().state_control_ac(sm, True).hudControl
    assert hud.leadDistance == expected
    assert hud.leadAccel == (-1. if expected else 0.)

    sm.valid['radarState'] = False
    assert make_controls().state_control_ac(sm, True).hudControl.leadDistance == 0.

  @parameterized.expand([(True, False, True, False), (True, True, True, True), (True, False, False, True), (False, False, True, True)])
  def test_stock_driver_monitoring(self, valid, distracted, face, expected):
    sm = _sm()
    sm['driverMonitoringState'].visionPolicyState.isDistracted = distracted
    sm['driverMonitoringState'].visionPolicyState.faceDetected = face
    sm.valid['driverMonitoringState'] = valid
    for op_long in (True, False):
      assert make_controls(op_long=op_long).state_control_ac(sm, True).stockDriverMonitoring == expected

  def test_lane_visibility(self):
    hud = SimpleNamespace(leftLaneVisible=True, rightLaneVisible=True)
    sm = _sm(driverAssistanceAC=custom.DriverAssistanceAC.new_message(leftLaneVisible=True, rightLaneVisible=False))
    sm.valid['driverAssistanceAC'] = False
    ControlsAC.update_lane_visibility(sm, hud)
    assert hud.leftLaneVisible and hud.rightLaneVisible
    sm.valid['driverAssistanceAC'] = True
    ControlsAC.update_lane_visibility(sm, hud)
    assert hud.leftLaneVisible and not hud.rightLaneVisible


class TestSaturating(OpenpilotTestCase):
  def test_warns_after_half_the_saturation_timer(self):
    class Dummy(LatControl):
      def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
        pass

    dt = 0.01
    lac = Dummy(car.CarParams.new_message(steerLimitTimer=0.4), None, None, dt)
    CS = car.CarState.new_message(vEgo=20.)
    results = [lac._check_saturating(True, CS) for _ in range(40)]
    assert results.index(True) in (19, 20)

    lac.saturating = True
    lac.reset()
    assert not lac.saturating and not lac._check_saturating(True, CS)

    CS.steeringPressed = True
    assert not any(lac._check_saturating(True, CS) for _ in range(40))
