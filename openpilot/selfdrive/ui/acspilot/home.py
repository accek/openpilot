"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.acspilot.presets import PresetsWidget
from openpilot.selfdrive.ui.layouts.home import HomeLayoutState, SPACING
from openpilot.selfdrive.ui.sunnypilot.layouts.home import HomeLayoutSP
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.button import Button, ButtonStyle

PRESET_BUTTON_HEIGHT = 125


class HomeLayoutAC(HomeLayoutSP):
  """ACSPilot: operating-mode presets on the home screen."""

  def __init__(self):
    super().__init__()
    self._require_preset = self.params.get_bool("RequirePresetAtBoot")
    self._presets_widget = PresetsWidget(on_selected=lambda: self._set_state(HomeLayoutState.HOME))
    self._change_preset_button = Button(lambda: tr("Change Preset"), click_callback=self._change_preset, button_style=ButtonStyle.NORMAL)

  def _change_preset(self):
    self.params.put_bool("PresetSelected", False, block=True)
    self._set_state(HomeLayoutState.PRESETS)

  def _render(self, rect: rl.Rectangle):
    # Only draw the picker if this frame started with it, so one tap can't hit "Change Preset" and a preset under it
    picking = self.current_state == HomeLayoutState.PRESETS
    super()._render(rect)
    if picking and self.current_state == HomeLayoutState.PRESETS:
      self._presets_widget.render(self.content_rect)

  def _render_right_column(self):
    if not self._require_preset:
      super()._render_right_column()
      return

    # Reserve space for the "Change Preset" button when presets are required at boot
    col = self.right_column_rect
    setup_height = col.height - PRESET_BUTTON_HEIGHT - SPACING
    self._setup_widget.render(rl.Rectangle(col.x, col.y, col.width, setup_height))
    self._change_preset_button.render(rl.Rectangle(col.x, col.y + setup_height + SPACING, col.width, PRESET_BUTTON_HEIGHT))

  def _refresh(self):
    super()._refresh()
    self._require_preset = self.params.get_bool("RequirePresetAtBoot")

    # Force the preset picker until an operating mode is chosen
    if self._require_preset and not self.params.get_bool("PresetSelected"):
      self._set_state(HomeLayoutState.PRESETS)
    elif self.current_state == HomeLayoutState.PRESETS:
      self._set_state(HomeLayoutState.HOME)
