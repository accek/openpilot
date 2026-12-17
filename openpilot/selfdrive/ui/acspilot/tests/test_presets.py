from types import SimpleNamespace
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.acspilot.home import HomeLayoutAC
from openpilot.selfdrive.ui.acspilot.presets import apply_preset, PRESETS
from openpilot.selfdrive.ui.layouts.home import HomeLayoutState


class TestApplyPreset(OpenpilotTestCase):
  # ACSPilot: each operating-mode preset writes a fixed group of params (bool via put_bool, int via put)
  # and marks PresetSelected so the boot-time picker (RequirePresetAtBoot) is satisfied.
  def test_each_preset_writes_its_param_group_and_marks_selected(self):
    params = Params()
    for _label, preset in PRESETS:
      params.put_bool("PresetSelected", False, block=True)
      apply_preset(params, preset)
      assert params.get_bool("PresetSelected") is True
      for key, value in preset.items():
        assert params.get(key) == value

  def test_presets_are_distinct_and_nonempty(self):
    labels = [label for label, _ in PRESETS]
    assert len(labels) == len(set(labels))
    assert all(len(preset) > 0 for _, preset in PRESETS)

  def test_selecting_one_preset_overwrites_a_previous_one(self):
    params = Params()
    apply_preset(params, PRESETS[0][1])
    apply_preset(params, PRESETS[-1][1])
    for key, value in PRESETS[-1][1].items():
      assert params.get(key) == value

  def test_presets_leave_onroad_brightness_alone(self):
    # OnroadScreenOffBrightness is the user's Display setting (0-22); presets must not overwrite it
    # (the old fork wrote 50, which drives the backlight out of range and freezes it).
    assert all("OnroadScreenOffBrightness" not in preset for _, preset in PRESETS)


class TestPresetPickerState(OpenpilotTestCase):
  # The home screen forces the picker while RequirePresetAtBoot is on and nothing is selected
  def _refreshed_state(self, require: bool, selected: bool, current: HomeLayoutState, update: bool = False) -> HomeLayoutState:
    params = Params()
    params.put_bool("RequirePresetAtBoot", require, block=True)
    params.put_bool("PresetSelected", selected, block=True)
    with mock.patch.object(HomeLayoutAC, "__init__", lambda self: None):
      home = HomeLayoutAC()
    home.params = params
    home.current_state = current
    home._layout_widgets = {}
    home._prev_update_available = home._prev_alerts_present = False
    vars(home).update(update_alert=SimpleNamespace(refresh=lambda: update), offroad_alert=SimpleNamespace(refresh=lambda: 0))
    home._refresh()
    return home.current_state

  def test_picker_forced_until_selected(self):
    assert self._refreshed_state(True, False, HomeLayoutState.HOME) == HomeLayoutState.PRESETS
    assert self._refreshed_state(True, False, HomeLayoutState.HOME, update=True) == HomeLayoutState.PRESETS
    assert self._refreshed_state(True, True, HomeLayoutState.PRESETS) == HomeLayoutState.HOME

  def test_picker_not_shown_when_not_required(self):
    assert self._refreshed_state(False, False, HomeLayoutState.HOME) == HomeLayoutState.HOME
    assert self._refreshed_state(False, False, HomeLayoutState.PRESETS) == HomeLayoutState.HOME
