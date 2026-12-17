from typing import cast

from openpilot.cereal import log
from opendbc.car.structs import car_custom
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, EventsBase

State = log.SelfdriveState.OpenpilotState
ButtonTypeAC = car_custom.CarStateAC.ButtonEvent.Type


class CombinedEvents:
  """Presents several event lists as one to the state machine, which only asks for the active event types."""

  def __init__(self, *events: EventsBase):
    self.events = events

  def contains(self, event_type: str) -> bool:
    return any(events.contains(event_type) for events in self.events)


def combine_events(*events: EventsBase) -> Events:
  # typed as Events so that upstream's StateMachine can stay unmodified
  return cast(Events, CombinedEvents(*events))


def override_by_stock_acc_only(state, events) -> bool:
  # The car is overriding by stock ACC only (longitudinal) when openpilot is in the overriding state but neither
  # a lateral nor a longitudinal openpilot override event is active. Used so the HUD does not grey out the display
  # while the stock ACC keeps controlling longitudinal.
  return state == State.overriding and not events.contains(ET.OVERRIDE_LATERAL) and not events.contains(ET.OVERRIDE_LONGITUDINAL)


def gap_button_personality_delta(CS_AC) -> int:
  """Personality step requested by the separate gap up/down buttons, on release. Up shortens the gap."""
  if CS_AC is None:
    return 0
  released = {be.type.raw for be in CS_AC.buttonEvents if not be.pressed}
  if ButtonTypeAC.gapAdjustCruiseUp in released:
    return -1
  if ButtonTypeAC.gapAdjustCruiseDown in released:
    return 1
  return 0
