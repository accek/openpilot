import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car, car_custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET


class ControlsAC:
  """ACSPilot part of controlsd: carControlAC (stock-ACC override, lead and driver monitoring feed), controlsStateAC."""

  def __init__(self, CP: car.CarParams, params: Params):
    self.CP = CP
    self.sm_services_ac = ['onroadEventsAC', 'driverAssistanceAC']
    self.pm_services_ac = ['carControlAC', 'controlsStateAC']

    # above this set/ego speed the car may hand longitudinal back to stock ACC
    speed_factor = CV.KPH_TO_MS if params.get_bool("IsMetric") else CV.MPH_TO_MS
    self.stock_acc_override_speed = float(params.get("StockAccOverrideSpeed") or 0.0) * speed_factor
    if self.stock_acc_override_speed == 0.0:
      self.stock_acc_override_speed = float("inf")

  @staticmethod
  def override_longitudinal_ac(sm: messaging.SubMaster) -> bool:
    return any(e.overrideLongitudinal for e in sm['onroadEventsAC'].events)

  @staticmethod
  def update_lane_visibility(sm: messaging.SubMaster, hud_control) -> None:
    # model-reported lane visibility for the HUD (keeps upstream's True until driverAssistanceAC is valid)
    if sm.valid['driverAssistanceAC']:
      hud_control.leftLaneVisible = sm['driverAssistanceAC'].leftLaneVisible
      hud_control.rightLaneVisible = sm['driverAssistanceAC'].rightLaneVisible

  def state_control_ac(self, sm: messaging.SubMaster, enabled: bool) -> car_custom.CarControlAC:
    CS = sm['carState']
    CC_AC = car_custom.CarControlAC.new_message()

    # arm/activate stock-ACC override above the configured speed
    if self.CP.openpilotLongitudinalControl:
      # stock_acc_override_speed is in m/s; vCruiseCluster is km/h, vEgoCluster is m/s. Normalize to m/s.
      override_speed = CS.vCruiseCluster * CV.KPH_TO_MS if CS.vCruiseCluster != V_CRUISE_UNSET else CS.vEgoCluster
      CC_AC.stockAccOverrideArmed = override_speed >= self.stock_acc_override_speed
      CC_AC.stockAccOverrideActive = CC_AC.stockAccOverrideArmed and enabled

    # feed lead distance/accel and driver-monitoring state to the car (e.g. VW stock HUD/ACC)
    if sm.valid['radarState']:
      lead_one, lead_two = sm['radarState'].leadOne, sm['radarState'].leadTwo
      lead = None
      if lead_one.present and (not lead_two.present or lead_one.dRel < lead_two.dRel):
        lead = lead_one
      elif lead_two.present:
        lead = lead_two
      if lead is not None:
        CC_AC.hudControl.leadDistance = lead.dRel
        CC_AC.hudControl.leadAccel = lead.aLeadK

    # leave the stock inactivity detection alone whenever our own monitoring cannot vouch for the driver
    vision = sm['driverMonitoringState'].visionPolicyState
    CC_AC.stockDriverMonitoring = not sm.valid['driverMonitoringState'] or vision.isDistracted or not vision.faceDetected

    return CC_AC

  def run_ac(self, sm: messaging.SubMaster, pm: messaging.PubMaster, enabled: bool, saturating: bool) -> None:
    can_valid = sm['carState'].canValid

    cc_ac_send = messaging.new_message('carControlAC')
    cc_ac_send.valid = can_valid
    cc_ac_send.carControlAC = self.state_control_ac(sm, enabled)
    pm.send('carControlAC', cc_ac_send)

    cs_ac_send = messaging.new_message('controlsStateAC')
    cs_ac_send.valid = can_valid
    cs_ac_send.controlsStateAC.lateralControlState.saturating = saturating
    pm.send('controlsStateAC', cs_ac_send)
