from openpilot.cereal import custom, log
from opendbc.car.structs import car, car_custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.acspilot.selfdrive.selfdrived.events import EventsAC
from openpilot.acspilot.selfdrive.selfdrived.helpers import combine_events, gap_button_personality_delta, override_by_stock_acc_only
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.state import StateMachine

State = log.SelfdriveState.OpenpilotState
EventName = log.OnroadEvent.EventName
EventNameAC = custom.OnroadEventAC.EventName
ButtonEventAC = car_custom.CarStateAC.ButtonEvent
ButtonTypeAC = ButtonEventAC.Type


class ActiveTypes(set):
  # stands in for Events, which answers contains() from its list of events
  contains = set.__contains__


class TestOverrideByStockAccOnly(OpenpilotTestCase):
  # ACSPilot: selfdriveStateAC.overrideByStockAccOnly drives whether the HUD grays out while overriding.
  # It must be True only when openpilot is in the overriding state AND neither an openpilot lateral nor
  # longitudinal override is active (i.e. the stock ACC alone is in control of longitudinal).
  def test_false_when_not_overriding(self):
    for state in State.schema.enumerants.values():
      if state == State.overriding:
        continue
      # even with no override events, a non-overriding state is never "stock-acc-only"
      assert override_by_stock_acc_only(state, ActiveTypes()) is False

  def test_true_when_overriding_without_op_override(self):
    assert override_by_stock_acc_only(State.overriding, ActiveTypes()) is True

  def test_false_when_lateral_override_active(self):
    assert override_by_stock_acc_only(State.overriding, ActiveTypes({ET.OVERRIDE_LATERAL})) is False

  def test_false_when_longitudinal_override_active(self):
    assert override_by_stock_acc_only(State.overriding, ActiveTypes({ET.OVERRIDE_LONGITUDINAL})) is False

  def test_false_when_both_overrides_active(self):
    assert override_by_stock_acc_only(State.overriding, ActiveTypes({ET.OVERRIDE_LATERAL, ET.OVERRIDE_LONGITUDINAL})) is False

  def test_unrelated_events_do_not_matter(self):
    # an unrelated active event type while overriding still counts as stock-acc-only
    assert override_by_stock_acc_only(State.overriding, ActiveTypes({ET.WARNING})) is True


class TestEventsACStateMachine(OpenpilotTestCase):
  # ACSPilot events live in their own list but drive the main state machine together with upstream's.
  def setup_method(self):
    self.events, self.events_ac = Events(), EventsAC()
    self.combined = combine_events(self.events, self.events_ac)
    self.state_machine = StateMachine()

  def test_stock_acc_override_is_longitudinal_override(self):
    self.state_machine.state = State.enabled
    self.events_ac.add(EventNameAC.stockAccOverride)
    assert self.state_machine.update(self.combined) == (True, True)
    assert self.state_machine.state == State.overriding
    assert override_by_stock_acc_only(self.state_machine.state, self.events)

    self.events.add(EventName.gasPressedOverride)
    self.state_machine.update(self.combined)
    assert self.state_machine.state == State.overriding
    assert not override_by_stock_acc_only(self.state_machine.state, self.events)

    self.events.clear()
    self.events_ac.clear()
    self.state_machine.update(self.combined)
    assert self.state_machine.state == State.enabled

  def test_engage_while_stock_acc_overrides(self):
    self.events.add(EventName.buttonEnable)
    self.events_ac.add(EventNameAC.stockAccOverride)
    self.state_machine.update(self.combined)
    assert self.state_machine.state == State.overriding

  def test_acc_faulted_temporary(self):
    self.state_machine.state = State.enabled
    self.events_ac.add(EventNameAC.accFaultedTemporary)
    self.state_machine.update(self.combined)
    assert self.state_machine.state == State.softDisabling

    self.state_machine.state = State.disabled
    self.events.add(EventName.buttonEnable)
    self.state_machine.update(self.combined)
    assert self.state_machine.state == State.disabled
    assert ET.NO_ENTRY in self.state_machine.current_alert_types

  def test_all_events_create_alerts_and_msgs(self):
    for name in EventNameAC.schema.enumerants.values():
      self.events_ac.add(name)
    alerts = self.events_ac.create_alerts([ET.WARNING, ET.OVERRIDE_LONGITUDINAL, ET.SOFT_DISABLE, ET.NO_ENTRY], [None, None, None, True, 300, 0])
    assert len(alerts) == 4
    msg = custom.OnroadEventsAC.new_message(events=self.events_ac.to_msg())
    by_name = {str(e.name): e for e in msg.events}
    assert by_name["stockAccOverride"].overrideLongitudinal
    assert by_name["steerSaturating"].warning
    assert by_name["accFaultedTemporary"].softDisable and by_name["accFaultedTemporary"].noEntry


class TestGapButtons(OpenpilotTestCase):
  @staticmethod
  def _cs_ac(*events):
    return car_custom.CarStateAC.new_message(buttonEvents=[ButtonEventAC.new_message(type=t, pressed=p) for t, p in events])

  def test_steps_on_release_only(self):
    assert gap_button_personality_delta(None) == 0
    assert gap_button_personality_delta(self._cs_ac()) == 0
    for button, delta in ((ButtonTypeAC.gapAdjustCruiseUp, -1), (ButtonTypeAC.gapAdjustCruiseDown, 1)):
      assert gap_button_personality_delta(self._cs_ac((button, True))) == 0
      assert gap_button_personality_delta(self._cs_ac((button, False))) == delta


class TestSelfdriveDWithCarStateAC(OpenpilotTestCase):
  # drives the real SelfdriveD event/state update with constructed car states
  def setup_method(self):
    CP = car.CarParams.new_message(brand="volkswagen", carFingerprint="SEAT_ATECA_MK1", openpilotLongitudinalControl=True, steerLimitTimer=0.4)
    self.CP_AC = car_custom.CarParamsAC.new_message(resumeButtonSetsDefaultVCruise=True)
    self.sd = SelfdriveD(CP=CP.as_reader(), CP_SP=custom.CarParamsSP.new_message().as_reader(), CP_AC=self.CP_AC)
    self.sd.initialized = True

  def _update(self, CS_AC=None, **cs):
    CS = car.CarState.new_message(canValid=True, vEgo=20., cruiseState={"available": True, "enabled": True}, **cs)
    self.sd.update_events(CS, CS_AC if CS_AC is not None else car_custom.CarStateAC.new_message())

  def test_stock_acc_override_and_fault_events(self):
    self._update(car_custom.CarStateAC.new_message(stockAccOverride=True))
    assert self.sd.events_ac.names == [EventNameAC.stockAccOverride]
    assert not self.sd.events.contains(ET.OVERRIDE_LONGITUDINAL)
    self._update(car_custom.CarStateAC.new_message(accFaultedTemporary=True))
    assert self.sd.events_ac.names == [EventNameAC.accFaultedTemporary]
    self._update()
    assert self.sd.events_ac.names == []

  def test_gap_buttons_change_personality(self):
    self.sd.personality = log.LongitudinalPersonality.standard
    for button, expected in ((ButtonTypeAC.gapAdjustCruiseUp, log.LongitudinalPersonality.aggressive),
                             (ButtonTypeAC.gapAdjustCruiseDown, log.LongitudinalPersonality.standard),
                             (ButtonTypeAC.gapAdjustCruiseDown, log.LongitudinalPersonality.relaxed)):
      self._update(car_custom.CarStateAC.new_message(buttonEvents=[ButtonEventAC.new_message(type=button, pressed=False)]))
      assert self.sd.personality == expected
      assert self.sd.events.has(EventName.personalityChanged)

  def test_plain_gap_button_keeps_upstream_behavior(self):
    self.sd.personality = log.LongitudinalPersonality.standard
    self._update(buttonEvents=[car.CarState.ButtonEvent(type="gapAdjustCruise", pressed=False)])
    assert self.sd.personality == log.LongitudinalPersonality.aggressive

  def test_resume_blocked_gate(self):
    resume = {"vCruise": 255., "buttonEvents": [car.CarState.ButtonEvent(type="accelCruise", pressed=False)]}
    self._update(**resume)
    assert not self.sd.events.has(EventName.resumeBlocked)
    self.CP_AC.resumeButtonSetsDefaultVCruise = False
    self._update(**resume)
    assert self.sd.events.has(EventName.resumeBlocked)
