import unittest

from openpilot.common.version import OpenpilotMetadata


def metadata(origin: str) -> OpenpilotMetadata:
  return OpenpilotMetadata(version="1", release_notes="", git_commit="", git_origin=origin, git_commit_date="", build_style="", is_dirty=False)


class TestNormalizedOrigin(unittest.TestCase):
  def test_all_url_forms_normalize_the_same(self):
    for origin in ("https://github.com/sunnypilot/sunnypilot.git",
                   "git@github.com:sunnypilot/sunnypilot.git",
                   "ssh://git@github.com/sunnypilot/sunnypilot.git"):
      with self.subTest(origin=origin):
        assert metadata(origin).git_normalized_origin == "github.com/sunnypilot/sunnypilot"
        assert metadata(origin).sunnypilot_remote


if __name__ == "__main__":
  unittest.main()
