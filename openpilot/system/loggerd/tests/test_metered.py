import unittest

from openpilot.common.utils import is_metered


class TestIsMetered(unittest.TestCase):
  # ACSPilot: is_metered() backs both the loggerd upload gate (UploadOnMetered) and the updated.py fetch
  # gate (UpdateOnMetered). A connection is only treated as metered when the network reports metered AND
  # the user has NOT opted in to force-allow transfers on metered connections.
  def test_truth_table(self):
    for network_metered, allow_override, expected in (
      (True, False, True),    # metered network, no override -> throttle/skip
      (True, True, False),    # metered network, user force-allows -> not metered
      (False, False, False),  # unmetered network -> never metered
      (False, True, False),   # unmetered network, override irrelevant
    ):
      with self.subTest(network_metered=network_metered, allow_override=allow_override):
        assert is_metered(network_metered, allow_override) is expected


if __name__ == "__main__":
  unittest.main()
