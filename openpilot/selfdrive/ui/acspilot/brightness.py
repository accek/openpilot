"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# Lowest backlight (%) when the brightness follows the car's dimmer
CAR_BRIGHTNESS_MIN = 6.0


def screen_brightness_to_light_sensor(screen_brightness: float) -> float:
  # Map a car-reported, normalized (0..1) screen-brightness setting onto the 0..100 light-sensor
  # scale the UI uses for auto-brightness. Values above 1.0 are clamped (full brightness).
  return 100.0 * min(1.0, screen_brightness)


def lightness_to_brightness(lightness: float) -> float:
  # The car's dimmer already reflects the driver's preference, so scale the CIE lightness (0..1) to 6%-100% instead
  # of stretching onto [min_onroad_brightness, 100] (which keeps the screen at >= 30% at night).
  return min(max(100.0 * lightness, CAR_BRIGHTNESS_MIN), 100.0)
