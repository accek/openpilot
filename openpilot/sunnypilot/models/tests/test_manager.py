"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.models import manager
from openpilot.sunnypilot.models.manager import ModelManagerSP


class StopLoop(BaseException):
  """Not an Exception subclass so main_thread's catch-all doesn't swallow it"""


class FakeParams:
  def __init__(self):
    self.store: dict = {}

  def get(self, key):
    return self.store.get(key)

  def put(self, key, value, block=False):
    self.store[key] = value

  def remove(self, key):
    self.store.pop(key, None)


class FakeRatekeeper:
  def __init__(self, rate, print_delay_threshold=None):
    self.frame = 0
    self.max_frames = 0

  def keep_time(self):
    self.frame += 1
    if self.frame >= self.max_frames:
      raise StopLoop


class FakePubMaster:
  def __init__(self, services):
    self.sent = 0

  def send(self, service, msg):
    self.sent += 1


class FakeSubMaster:
  def __init__(self, services):
    pass

  def update(self, timeout):
    pass

  def __getitem__(self, service):
    return SimpleNamespace(chestnutPresent=False)


class TestModelManagerLoop(OpenpilotTestCase):
  def setup_method(self):
    monkeypatch = self._fixture("monkeypatch")
    self.params = FakeParams()
    self.rk = FakeRatekeeper(1)
    monkeypatch.setattr(manager, "Params", lambda: self.params)
    monkeypatch.setattr(manager, "Ratekeeper", lambda rate, print_delay_threshold=None: self.rk)
    monkeypatch.setattr(manager.messaging, "PubMaster", FakePubMaster)
    monkeypatch.setattr(manager.messaging, "SubMaster", FakeSubMaster)
    monkeypatch.setattr(manager, "get_active_bundle", lambda params, chestnut=None: None)
    monkeypatch.setattr(manager, "validate_active_bundles", lambda params, source_bundles: None)
    self.mm = ModelManagerSP()
    self.fetch_calls = 0

    def fake_get_bundles_for_source(source):
      if source == "qcom":
        self.fetch_calls += 1
      return []

    monkeypatch.setattr(self.mm.model_fetcher, "get_bundles_for_source", fake_get_bundles_for_source)

  def _run(self, ticks: int):
    self.rk.max_frames = ticks
    with self.assertRaises(StopLoop):
      self.mm.main_thread()

  def test_bundle_cache_consulted_every_n_ticks(self):
    self._run(25)
    assert self.fetch_calls == 3  # frames 0, 10, 20
    assert self.mm.pm.sent == 25  # ty: ignore[missing-attribute]  # status still published every tick

  def test_unresolved_download_ref_consults_cache_every_tick(self):
    self.params.put("ModelManager_DownloadRef", "nope")  # no such bundle in the (empty) lists: nothing to download
    self._run(5)
    assert self.fetch_calls == 5

  def test_download_resets_bundle_state(self):
    def finish_download():
      self.params.remove("ModelManager_DownloadRef")

    invalidated = []
    monkeypatch = self._fixture("monkeypatch")
    monkeypatch.setattr(self.mm, "_process_download_requests", finish_download)
    monkeypatch.setattr(self.mm.model_fetcher, "invalidate", lambda: invalidated.append(True))
    self.params.put("ModelManager_DownloadRef", "ref")
    self._run(5)
    assert len(invalidated) == 1
    assert self.fetch_calls == 2  # frame 0, then re-read right after the download
