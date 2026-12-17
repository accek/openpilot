from types import SimpleNamespace

from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.ui_state import MADSState, OpenpilotState, UIStateSP


class TestStockAccOverrideStatus(OpenpilotTestCase):
  # ACSPilot: stock ACC taking over longitudinal must not turn the border grey; a driver override still does
  def _status(self, stock_acc_only: bool) -> str:
    ss = log.SelfdriveState.new_message(enabled=True, state=OpenpilotState.overriding)
    ss_sp = custom.SelfdriveStateSP.new_message(mads={"available": True, "enabled": True, "state": MADSState.enabled})
    ss_ac = custom.SelfdriveStateAC.new_message(overrideByStockAccOnly=stock_acc_only)
    return UIStateSP.update_status(ss, ss_sp, [SimpleNamespace(overrideLongitudinal=True)], ss_ac)

  def test_driver_override_is_grey(self):
    assert self._status(stock_acc_only=False) == "override"

  def test_stock_acc_override_is_engaged(self):
    assert self._status(stock_acc_only=True) == "engaged"
