#!/usr/bin/env python3
import os
import unittest

from opendbc.safety.tests.libsafety.libsafety_py import _build_libsafety


@unittest.skipIf(os.environ.get("SAFETY_COVERAGE") == "1",
                 "rebuilding libsafety would invalidate gcov note/data stamps")
class TestBuild(unittest.TestCase):
  def test_development_build(self):
    _build_libsafety(release=False)

  def test_release_build(self):
    _build_libsafety(release=True)


if __name__ == "__main__":
  unittest.main()
