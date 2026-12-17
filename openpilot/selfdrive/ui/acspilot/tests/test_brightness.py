from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui import ui_state as ui_state_mod
from openpilot.selfdrive.ui.acspilot.brightness import CAR_BRIGHTNESS_MIN, screen_brightness_to_light_sensor
from openpilot.selfdrive.ui.ui_state import Device, ui_state
from openpilot.system.ui.lib.application import gui_app

AlertSize = log.SelfdriveState.AlertSize


class TestScreenBrightnessToLightSensor(OpenpilotTestCase):
  # ACSPilot: the car-reported (0..1) screen brightness maps linearly onto the 0..100 light-sensor scale,
  # clamped at full brightness for values >= 1.0.
  @parameterized.expand([
    (0.0, 0.0),
    (0.25, 25.0),
    (0.5, 50.0),
    (1.0, 100.0),
    (1.5, 100.0),
    (10.0, 100.0),
  ])
  def test_mapping(self, screen_brightness, expected):
    assert screen_brightness_to_light_sensor(screen_brightness) == expected


class TestCarBrightness(OpenpilotTestCase):
  # ACSPilot: with the car's dimmer as the source, the backlight follows the CIE curve scaled to 6%-100%
  # (as in the old fork), not the stock [30, 100] stretch that keeps the screen bright at night.
  def _backlight(self, monkeypatch, light_sensor: float, from_car: bool = True, alert=AlertSize.none, setting: int = 0) -> int:
    monkeypatch.setattr(gui_app, "sunnypilot_ui", lambda: True)
    monkeypatch.setattr(ui_state_mod, "BRIGHTNESS_MIN", ui_state_mod.BACKLIGHT_MIN)  # tizi
    monkeypatch.setattr(ui_state, "started", True)
    monkeypatch.setattr(ui_state, "light_sensor", light_sensor)
    monkeypatch.setattr(ui_state, "light_sensor_from_car", from_car)
    monkeypatch.setattr(ui_state, "onroad_brightness", setting)
    monkeypatch.setattr(ui_state, "onroad_brightness_timer", 0)
    monkeypatch.setattr(ui_state, "sm", {"selfdriveState": log.SelfdriveState.new_message(alertSize=alert)})
    device = Device()
    monkeypatch.setattr(device, "_brightness_filter", SimpleNamespace(update=lambda x: x))
    device._update_brightness()
    return device._last_brightness

  def test_mapping(self, monkeypatch, subtests):
    for light_sensor, expected in [(0.0, CAR_BRIGHTNESS_MIN), (10.0, CAR_BRIGHTNESS_MIN), (30.0, 6), (50.0, 18), (75.0, 48), (100.0, 100)]:
      with subtests.test(light_sensor=light_sensor):
        assert self._backlight(monkeypatch, light_sensor) == expected

  def test_monotonic_and_bounded(self, monkeypatch):
    values = [self._backlight(monkeypatch, x) for x in range(101)]
    assert values == sorted(values)
    assert min(values) == CAR_BRIGHTNESS_MIN
    assert max(values) == 100

  def test_camera_source_keeps_stock_floor(self, monkeypatch):
    assert self._backlight(monkeypatch, 0.0, from_car=False) == ui_state_mod.BACKLIGHT_MIN

  def test_alert_does_not_jump_to_stock_floor(self, monkeypatch):
    # the dimmer level is the auto level, so an alert at night must not flash the screen up to 30%
    assert self._backlight(monkeypatch, 30.0, alert=AlertSize.small) == 6
    assert self._backlight(monkeypatch, 0.0, from_car=False, alert=AlertSize.small) == ui_state_mod.BACKLIGHT_MIN

  def test_alert_shows_with_screen_off_setting(self, monkeypatch):
    assert self._backlight(monkeypatch, 50.0, setting=2) == 0
    assert self._backlight(monkeypatch, 50.0, setting=2, alert=AlertSize.small) == 18
