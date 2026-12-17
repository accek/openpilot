from openpilot.cereal import log, custom
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import soft_disable_alert
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EventsBase, Priority, ET, Alert, NoEntryAlert, AlertCallbackType


AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = log.SelfdriveState.AudibleAlert
EventNameAC = custom.OnroadEventAC.EventName


# get event name from enum
EVENT_NAME_AC = {v: k for k, v in EventNameAC.schema.enumerants.items()}


class EventsAC(EventsBase):
  def __init__(self):
    super().__init__()
    self.event_counters = dict.fromkeys(EVENTS_AC.keys(), 0)

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return EVENTS_AC

  def get_event_name(self, event: int):
    return EVENT_NAME_AC[event]

  def get_event_msg_type(self):
    return custom.OnroadEventAC


EVENTS_AC: dict[int, dict[str, Alert | AlertCallbackType]] = {
  # ACSPilot

  EventNameAC.steerSaturating: {
    ET.WARNING: Alert(
      "Monitor Steering",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.none, 2.),
  },

  EventNameAC.stockAccOverride: {
    ET.OVERRIDE_LONGITUDINAL: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventNameAC.accFaultedTemporary: {
    ET.SOFT_DISABLE: soft_disable_alert("Cruise Fault"),
    ET.NO_ENTRY: NoEntryAlert("Cruise Fault"),
  },
}
