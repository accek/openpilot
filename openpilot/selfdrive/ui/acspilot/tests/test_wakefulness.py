from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui import ui_state as ui_state_mod
from openpilot.selfdrive.ui.sunnypilot.ui_state import DeviceSP
from openpilot.selfdrive.ui.ui_state import Device, ui_state
from openpilot.common.hardware import HARDWARE
from openpilot.system.ui.lib.application import gui_app


# ACSPilot: ignition alone no longer keeps the screen awake, so the device times out while the preset picker
# waits at boot. These tests pin the wake/sleep decisions of Device._update_wakefulness around that.
class TestWakefulness(OpenpilotTestCase):
  def _isolate(self, monkeypatch):
    monkeypatch.setattr(ui_state_mod, "PC", False)
    monkeypatch.setattr(HARDWARE, "set_display_power", lambda on: None)
    monkeypatch.setattr(gui_app, "set_should_render", lambda on: None)
    monkeypatch.setattr(type(gui_app), "mouse_events", property(lambda self: []))
    monkeypatch.setattr(gui_app, "sunnypilot_ui", lambda: False)
    monkeypatch.setattr(ui_state, "screensaver_enabled", False)
    monkeypatch.setattr(ui_state, "ignition", False)
    monkeypatch.setattr(ui_state, "started", False)
    ui_state.boot_offroad_mode = 0  # only set once update_params ran

  def _device(self, ignition: bool) -> Device:
    device = Device()
    device._ignition = ignition
    device._reset_interactive_timeout()
    return device

  @staticmethod
  def _expire(device: Device):
    device._interaction_time = 0.0

  def test_onroad_never_times_out(self, monkeypatch):
    self._isolate(monkeypatch)
    ui_state.ignition = ui_state.started = True
    device = self._device(ignition=True)
    self._expire(device)
    device._update_wakefulness()
    assert device.awake

  def test_ignition_on_without_preset_times_out(self, monkeypatch):
    self._isolate(monkeypatch)
    ui_state.ignition, ui_state.started = True, False
    device = self._device(ignition=True)
    device._update_wakefulness()
    assert device.awake
    self._expire(device)
    device._update_wakefulness()
    assert not device.awake

  def test_ignition_on_wakes_a_timed_out_screen(self, monkeypatch):
    # device went to sleep offroad; the car is then started: the preset picker must be visible
    self._isolate(monkeypatch)
    ui_state.ignition, ui_state.started = False, False
    device = self._device(ignition=False)
    self._expire(device)
    device._update_wakefulness()
    assert not device.awake
    ui_state.ignition = True
    device._update_wakefulness()
    assert device.awake

  def test_ignition_off_wakes_screen(self, monkeypatch):
    self._isolate(monkeypatch)
    ui_state.ignition, ui_state.started = True, False
    device = self._device(ignition=True)
    self._expire(device)
    device._update_wakefulness()
    assert not device.awake
    ui_state.ignition = False
    device._update_wakefulness()
    assert device.awake


class TestOffroadWakeMode(OpenpilotTestCase):
  # "Offroad" wake mode flips Offroad Mode on when the device sleeps parked, not when the screen merely
  # times out with the ignition on while no preset is picked (the car would then stay offroad after picking one)
  def _puts(self, monkeypatch, on: bool, ignition: bool) -> list:
    monkeypatch.setattr(gui_app, "get_active_widget", lambda: None)
    puts: list = []
    state = SimpleNamespace(boot_offroad_mode=1, ignition=ignition, screensaver_enabled=False, screensaver=object(),
                            params=SimpleNamespace(put_bool=lambda key, value: puts.append((key, value))))
    DeviceSP()._set_awake(on, state)
    return puts

  def test_sleep_with_ignition_off_sets_offroad_mode(self, monkeypatch):
    assert self._puts(monkeypatch, on=False, ignition=False) == [("OffroadMode", True)]

  def test_sleep_with_ignition_on_keeps_offroad_mode(self, monkeypatch):
    assert self._puts(monkeypatch, on=False, ignition=True) == []

  def test_wake_never_sets_offroad_mode(self, monkeypatch):
    assert self._puts(monkeypatch, on=True, ignition=False) == []
