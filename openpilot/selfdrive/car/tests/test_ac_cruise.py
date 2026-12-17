from openpilot.cereal import custom
from opendbc.car.structs import car, car_custom
from openpilot.common.constants import CV
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_INITIAL

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


class TestACCruiseExtensions(OpenpilotTestCase):
  """ACSPilot: car-param-driven ACC setpoint controls (replaces the sunnypilot custom-increment feature)."""

  def _make_helper(self, **ac_kwargs):
    CP = car.CarParams(pcmCruise=False)
    CP_SP = custom.CarParamsSP(pcmCruiseSpeed=False)
    CP_AC = car_custom.CarParamsAC.new_message(**ac_kwargs)
    helper = VCruiseHelper(CP, CP_SP, CP_AC)
    # clear any previous cruise speed
    for _ in range(2):
      helper.update_v_cruise(car.CarState(cruiseState={"available": False}), enabled=False, is_metric=True)
    return helper

  def _set_initial(self, helper, v_cruise_kph):
    helper.v_cruise_kph = v_cruise_kph
    helper.v_cruise_cluster_kph = v_cruise_kph

  def _press_short(self, helper, button_type, enabled=True):
    CS = car.CarState(cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=button_type, pressed=True)]
    helper.update_v_cruise(CS, enabled=enabled, is_metric=True)
    CS.buttonEvents = [ButtonEvent(type=button_type, pressed=False)]
    helper.update_v_cruise(CS, enabled=enabled, is_metric=True)

  def _press_long(self, helper, button_type, enabled=True):
    CS = car.CarState(cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=button_type, pressed=True)]
    helper.update_v_cruise(CS, enabled=enabled, is_metric=True)
    CS.buttonEvents = []
    for _ in range(50):
      helper.update_v_cruise(CS, enabled=enabled, is_metric=True)
    CS.buttonEvents = [ButtonEvent(type=button_type, pressed=False)]
    helper.update_v_cruise(CS, enabled=enabled, is_metric=True)

  def test_short_press_is_unit_increment(self):
    helper = self._make_helper()
    self._set_initial(helper, 50)
    self._press_short(helper, ButtonType.accelCruise)
    assert helper.v_cruise_kph == 51

  @parameterized.expand([5, 10])
  def test_long_press_uses_cruise_large_step(self, large_step):
    helper = self._make_helper(cruiseLargeStep=large_step)
    self._set_initial(helper, 50)  # multiple of both steps, so no interval rounding
    self._press_long(helper, ButtonType.accelCruise)
    assert helper.v_cruise_kph == 50 + large_step

  def test_long_press_reverse_swaps_steps(self):
    # With cruiseLongPressReverse, a short press applies the large step and a long press the unit step
    helper = self._make_helper(cruiseLongPressReverse=True, cruiseLargeStep=5)
    self._set_initial(helper, 50)
    self._press_short(helper, ButtonType.accelCruise)
    assert helper.v_cruise_kph == 55  # short press -> large step

    self._set_initial(helper, 50)
    self._press_long(helper, ButtonType.accelCruise)
    assert helper.v_cruise_kph == 51  # long press -> unit step

  def test_speed_settable_while_not_engaged(self):
    # ACSPilot: the driver can set/adjust the speed before activating ACC (cruise available, not engaged)
    helper = self._make_helper()
    self._set_initial(helper, 50)
    self._press_short(helper, ButtonType.accelCruise, enabled=False)
    assert helper.v_cruise_kph == 51

    self._press_short(helper, ButtonType.decelCruise, enabled=False)
    assert helper.v_cruise_kph == 50

  def test_set_button_sets_to_current_speed_while_not_engaged(self):
    helper = self._make_helper()
    self._set_initial(helper, 50)
    CS = car.CarState(vEgo=80 * CV.KPH_TO_MS, cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=ButtonType.setCruise, pressed=True)]
    helper.update_v_cruise(CS, enabled=False, is_metric=True)
    CS.buttonEvents = [ButtonEvent(type=ButtonType.setCruise, pressed=False)]
    helper.update_v_cruise(CS, enabled=False, is_metric=True)
    self.assertAlmostEqual(helper.v_cruise_kph, 80, delta=0.5)

  def _engage(self, helper, engage_button, v_ego_kph):
    # Mirror card.py: update_v_cruise every frame, then initialize_v_cruise(CS_prev) on the enable edge.
    v_ego = v_ego_kph * CV.KPH_TO_MS
    cs_prev = car.CarState(vEgo=v_ego, cruiseState={"available": True})

    def step(buttons, enabled, prev_enabled):
      nonlocal cs_prev
      CS = car.CarState(vEgo=v_ego, cruiseState={"available": True})
      CS.buttonEvents = buttons
      helper.update_v_cruise(CS, enabled=enabled, is_metric=True)
      if enabled and not prev_enabled:
        helper.initialize_v_cruise(cs_prev, V_CRUISE_INITIAL)
      cs_prev = CS

    step([], False, False)
    step([ButtonEvent(type=engage_button, pressed=True)], False, False)   # press
    step([ButtonEvent(type=engage_button, pressed=False)], True, False)   # release -> enable edge

  @parameterized.expand([ButtonType.resumeCruise, ButtonType.setCruise, ButtonType.accelCruise])
  def test_resume_sets_default_engages_to_current_speed(self, engage_button):
    # ACSPilot: with resumeButtonSetsDefaultVCruise (VW MQB) engaging must set the set speed to the current
    # speed. Regression: the accel-button path used to restore the stale UNSET (255) sentinel instead, because
    # card re-runs initialize_v_cruise after _update_v_cruise_non_pcm already initialized this frame.
    helper = self._make_helper(resumeButtonSetsDefaultVCruise=True)
    self._engage(helper, engage_button, v_ego_kph=100)
    self.assertAlmostEqual(helper.v_cruise_kph, 100, delta=0.5)

  def test_resume_restores_setpoint_on_reengage(self):
    # ACSPilot: resume sets the speed to the current speed only when no setpoint is set yet. When a setpoint
    # already exists (cruise stayed available through the disengage, so v_cruise stays initialized at 100),
    # re-engaging with resume must restore that setpoint rather than jumping to the current speed.
    helper = self._make_helper(resumeButtonSetsDefaultVCruise=True)
    self._engage(helper, ButtonType.resumeCruise, v_ego_kph=100)
    self.assertAlmostEqual(helper.v_cruise_kph, 100, delta=0.5)
    # disengage (cancel) without dropping cruise availability -> v_cruise stays initialized
    for pressed in (True, False):
      CS = car.CarState(vEgo=80 * CV.KPH_TO_MS, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.cancel, pressed=pressed)]
      helper.update_v_cruise(CS, enabled=False, is_metric=True)
    assert helper.v_cruise_initialized  # still 100, not reset
    # resume again at 80 km/h: the setpoint is still 100, so resume restores it (v_cruise_kph_last == 100)
    CS = car.CarState(vEgo=80 * CV.KPH_TO_MS, cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=ButtonType.resumeCruise, pressed=True)]
    helper.initialize_v_cruise(CS, V_CRUISE_INITIAL)
    self.assertAlmostEqual(helper.v_cruise_kph, 100, delta=0.5)

  def test_resume_restores_previous_setpoint_by_default(self):
    # Without the flag (non-VW default) the stock behavior is preserved: resume restores the previous setpoint.
    helper = self._make_helper()  # resumeButtonSetsDefaultVCruise defaults to False
    self._set_initial(helper, 120)
    helper.v_cruise_kph_last = 120
    CS = car.CarState(vEgo=60 * CV.KPH_TO_MS, cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=ButtonType.resumeCruise, pressed=True)]
    helper.initialize_v_cruise(CS, V_CRUISE_INITIAL)
    assert helper.v_cruise_kph == 120


class TestVCruiseHelperAC(OpenpilotTestCase):
  # ACSPilot: VCruiseHelper takes a CarParamsAC and adds cruise-control extensions configured by it:
  #  - SET button sets the cruise speed to the current vEgo
  #  - accelButtonResumesCruise: treat ACCEL like RESUME at standstill (don't bump set speed)
  #  - decelButtonLimitedToVEgoWhenOverriding: only clip DECEL up to vEgo while overriding when enabled
  def _helper(self, **ac_kwargs):
    CP = car.CarParams(pcmCruise=False)
    CP_SP = custom.CarParamsSP(pcmCruiseSpeed=True)
    CP_AC = car_custom.CarParamsAC.new_message(**ac_kwargs)
    helper = VCruiseHelper(CP, CP_SP, CP_AC)
    for _ in range(2):  # two resets clear previous cruise speed (mirrors TestVCruiseHelper)
      helper.update_v_cruise(car.CarState(cruiseState={"available": False}), enabled=False, is_metric=False)
    return helper

  @staticmethod
  def _press_release(helper, btn, v_ego=0.0, gas=False, standstill=False):
    for pressed in (True, False):
      CS = car.CarState(cruiseState={"available": True, "standstill": standstill}, vEgo=float(v_ego), gasPressed=gas)
      CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]
      helper.update_v_cruise(CS, enabled=True, is_metric=False)

  def test_set_button_sets_cruise_to_vego(self):
    helper = self._helper()
    helper.initialize_v_cruise(car.CarState(vEgo=10.0), V_CRUISE_INITIAL)
    self._press_release(helper, ButtonType.setCruise, v_ego=20.0)
    self.assertAlmostEqual(helper.v_cruise_kph, 20.0 * CV.MS_TO_KPH, delta=0.5)

  def test_resume_buttons_reflects_accel_resumes_flag(self):
    # accelButtonResumesCruise adds RESUME to the set of buttons that silently exit standstill;
    # ACCEL is always in that set (stock behavior)
    on = self._helper(accelButtonResumesCruise=True).resume_buttons
    off = self._helper(accelButtonResumesCruise=False).resume_buttons
    assert ButtonType.accelCruise in on and ButtonType.accelCruise in off
    assert ButtonType.resumeCruise in on
    assert ButtonType.resumeCruise not in off

  @parameterized.expand([(True, True), (False, False)])
  def test_decel_overriding_clip_gated_by_flag(self, limited, expect_clipped_to_vego):
    helper = self._helper(decelButtonLimitedToVEgoWhenOverriding=limited)
    helper.initialize_v_cruise(car.CarState(vEgo=5.0), V_CRUISE_INITIAL)
    self._press_release(helper, ButtonType.decelCruise, v_ego=20.0, gas=True)
    clipped = helper.v_cruise_kph >= 20.0 * CV.MS_TO_KPH - 0.5
    assert clipped == expect_clipped_to_vego
