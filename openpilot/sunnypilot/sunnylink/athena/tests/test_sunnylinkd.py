"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.common.test import OpenpilotTestCase


class TestSunnylinkdMethods(OpenpilotTestCase):
  def setup_method(self):
    self.saved_params = []

    self.original_save = sunnylinkd.save_param_from_base64_encoded_string

    def mock_save_param(key, value, compression=False):
      self.saved_params.append((key, value, compression))

    sunnylinkd.save_param_from_base64_encoded_string = mock_save_param  # ty: ignore[invalid-assignment]

  def teardown_method(self):
    sunnylinkd.save_param_from_base64_encoded_string = self.original_save  # ty: ignore[invalid-assignment]

  def test_saveParams_blocked(self):
    blocked_params = {
      "GithubUsername": "attacker",
      "GithubSshKeys": "ssh-rsa attacker_key",
    }

    sunnylinkd.saveParams(blocked_params)

    assert len(self.saved_params) == 0

  def test_saveParams_allowed(self):
    allowed_params = {
      "SpeedLimitOffset": "5",
      "MyCustomParam": "123"
    }

    sunnylinkd.saveParams(allowed_params)

    # verify content
    assert len(self.saved_params) == 2
    keys_saved = [p[0] for p in self.saved_params]
    assert "SpeedLimitOffset" in keys_saved
    assert "MyCustomParam" in keys_saved

  def test_saveParams_mixed(self):
    mixed_params = {
      "GithubUsername": "attacker",
      "SpeedLimitOffset": "10"
    }

    sunnylinkd.saveParams(mixed_params)

    # should save allowed one
    assert len(self.saved_params) == 1
    assert self.saved_params[0][0] == "SpeedLimitOffset"
    assert self.saved_params[0][1] == "10"

  def test_toggleLogUpload_survives_session_process(self):
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
    session = sunnylinkd.fork(sunnylinkd.toggleLogUpload, False)
    session.join()
    assert sunnylinkd.DISALLOW_LOG_UPLOAD.is_set()
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()


class FakeEvent:
  """threading.Event whose wait() records the timeout instead of sleeping"""

  def __init__(self, on_wait):
    self.waits: list[float] = []
    self._on_wait = on_wait
    self._set = False

  def set(self):
    self._set = True

  def is_set(self):
    return self._set

  def wait(self, timeout):
    self.waits.append(timeout)
    self._on_wait(len(self.waits))
    return self._set


class TestSunnylinkdMainIdle(OpenpilotTestCase):
  """main() must stay resident while sunnylink is disabled/unregistered instead of returning
  (manage_sunnylinkd would respawn a fresh interpreter every minute otherwise)."""

  def setup_method(self):
    self.ready = False
    self.need_register = False
    self.sessions = 0
    self.initialized = 0

    def fake_supervise_sessions(exit_event):
      self.sessions += 1
      if self.sessions == 2:
        exit_event.set()

    def fake_update_car_list_param():
      self.initialized += 1

    monkeypatch = self._fixture("monkeypatch")
    monkeypatch.setattr(sunnylinkd, "sunnylink_ready", lambda params: self.ready)
    monkeypatch.setattr(sunnylinkd, "sunnylink_need_register", lambda params: self.need_register)
    monkeypatch.setattr(sunnylinkd, "supervise_sessions", fake_supervise_sessions)
    monkeypatch.setattr(sunnylinkd, "set_core_affinity", lambda cores: None)
    monkeypatch.setattr(sunnylinkd, "update_car_list_param", fake_update_car_list_param)

  def _run(self, on_wait) -> list[float]:
    exit_event = FakeEvent(lambda n: on_wait(exit_event, n))
    sunnylinkd.main(exit_event)  # ty: ignore[invalid-argument-type]
    return exit_event.waits

  def test_disabled_sunnylink_idles_in_process(self):
    waits = self._run(lambda event, n: event.set() if n == 3 else None)
    assert waits == [sunnylinkd.SUNNYLINK_NOT_READY_POLL_S] * 3
    assert self.sessions == 0
    assert self.initialized == 0

  def test_unregistered_sunnylink_polls_registration(self):
    self.need_register = True
    waits = self._run(lambda event, n: event.set() if n == 2 else None)
    assert waits == [sunnylinkd.SUNNYLINK_REGISTRATION_POLL_S] * 2
    assert self.sessions == 0

  def test_connects_once_ready(self):
    def on_wait(event, n):
      if n == 2:
        self.ready = True

    waits = self._run(on_wait)
    assert waits == [sunnylinkd.SUNNYLINK_NOT_READY_POLL_S] * 2
    assert self.sessions == 2  # supervised again after a session loop ends while still ready
    assert self.initialized == 1  # but initialized once per process
