"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system.params_migration import TORQUE_CONTROL_TUNE_MIGRATION_VERSION, _migrate_model_bundle_slots, \
  _migrate_torque_control_tune, run_migration


class TestModelBundleSlotMigration(OpenpilotTestCase):
  """Pre-split, a chestnut user's big-model selection lived in the single ActiveBundle.
  The migration seeds both slots; per-source validation later drops whichever does not
  match its own manifest."""

  def test_seeds_chestnut_slot_from_active_bundle(self):
    params = Params()
    bundle = {"ref": "big", "minimumSelectorVersion": 18}
    params.put("ModelManager_ActiveBundle", bundle, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == bundle
    assert params.get("ModelManager_ActiveBundle") == bundle

  def test_noop_when_chestnut_slot_already_set(self):
    params = Params()
    params.put("ModelManager_ActiveBundle", {"ref": "small"}, block=True)
    params.put("ModelManager_ActiveBundleChestnut", {"ref": "big"}, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == {"ref": "big"}

  def test_noop_when_no_selection(self):
    params = Params()
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") is None


class TestTorqueControlTuneMigration(OpenpilotTestCase):
  def test_clears_seeded_v0(self):
    params = Params()
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") is None
    assert params.get("TorqueControlTuneMigrated") == TORQUE_CONTROL_TUNE_MIGRATION_VERSION

  def test_keeps_v0_with_enforce_torque(self):
    params = Params()
    params.put_bool("EnforceTorqueControl", True, block=True)
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 0.0
    assert params.get("TorqueControlTuneMigrated") == TORQUE_CONTROL_TUNE_MIGRATION_VERSION

  def test_keeps_v1(self):
    params = Params()
    params.put("TorqueControlTune", 1.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 1.0

  def test_v0_chosen_after_migration_stays(self):
    params = Params()
    _migrate_torque_control_tune(params)
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 0.0


class TestOnroadBrightnessValidation(OpenpilotTestCase):
  # ACSPilot: out-of-range OnroadScreenOffBrightness (e.g. 50 from older presets) is reset to Auto.
  @parameterized.expand([(50, 0), (23, 0), (-1, 0), (0, 0), (1, 1), (2, 2), (22, 22)])
  def test_reset_out_of_range(self, value, expected):
    params = Params()
    params.put("OnroadScreenOffBrightnessMigrated", "1.0", block=True)
    params.put("OnroadScreenOffTimerMigrated", "1.0", block=True)
    params.put("OnroadScreenOffBrightness", value, block=True)
    run_migration(params)
    assert params.get("OnroadScreenOffBrightness") == expected


class TestPreferTorqueTuneMigration(OpenpilotTestCase):
  # ACSPilot: PreferTorqueTune was replaced by EnforceTorqueControl
  def test_enables_enforce_torque_and_keeps_v0(self):
    # 0.0 was seeded on every device and is the controller the fork ran, so it must survive the upstream cleanup
    params = Params()
    params.put_bool("PreferTorqueTune", True, block=True)
    params.put("TorqueControlTune", 0.0, block=True)
    run_migration(params)
    assert params.get_bool("EnforceTorqueControl")
    assert params.get("PreferTorqueTune") is None
    assert params.get("TorqueControlTune") == 0.0

  def test_runs_once(self):
    params = Params()
    params.put_bool("PreferTorqueTune", True, block=True)
    run_migration(params)
    params.put_bool("EnforceTorqueControl", False, block=True)
    run_migration(params)
    assert not params.get_bool("EnforceTorqueControl")

  def test_disabled_or_unset_is_noop(self):
    params = Params()
    run_migration(params)
    assert params.get("EnforceTorqueControl") is None
    params.put_bool("PreferTorqueTune", False, block=True)
    run_migration(params)
    assert params.get("EnforceTorqueControl") is None

  def test_not_enforced_with_nnlc(self):
    # both together make sunnypilot turn both off
    params = Params()
    params.put_bool("PreferTorqueTune", True, block=True)
    params.put_bool("NeuralNetworkLateralControl", True, block=True)
    run_migration(params)
    assert params.get("EnforceTorqueControl") is None
    assert params.get_bool("NeuralNetworkLateralControl")
    assert params.get("PreferTorqueTune") is None
