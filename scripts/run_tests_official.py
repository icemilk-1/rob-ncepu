#!/usr/bin/env python3
"""Official-only regression runner for lite2_sim.

Reuses the sandbox-safe temporary-directory logic of tools/run_tests.py and
skips tests whose ground-truth geometry depends on custom scenes that were not
migrated (official-only workspace). Exclusions are listed transparently in
tests/official_exclusions.json; the original tools/run_tests.py is unchanged.
"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "lite2_sim"
EXCL = ROOT / "tests" / "official_exclusions.json"


def _mkdtemp(suffix=None, prefix=None, dir=None):
    prefix = "tmp" if prefix is None else prefix
    suffix = "" if suffix is None else suffix
    base = tempfile.gettempdir() if dir is None else dir
    for _ in range(10000):
        name = prefix + next(tempfile._get_candidate_names()) + suffix
        path = os.path.join(base, name)
        try:
            os.makedirs(path)
        except FileExistsError:
            continue
        return path
    raise FileExistsError("No usable temporary directory name found")


class _Skipped(unittest.TestCase):
    def __init__(self, tid, reason):
        super().__init__("runTest")
        self._tid = tid
        self._reason = reason

    def runTest(self):
        self.skipTest(self._reason)

    def id(self):
        return self._tid

    def shortDescription(self):
        return self._tid


def _filter(suite, excluded, reason, excluded_modules=()):
    out = unittest.TestSuite()
    for test in suite:
        if isinstance(test, unittest.TestSuite):
            out.addTest(_filter(test, excluded, reason, excluded_modules))
        elif test.id() in excluded or test.id().startswith(excluded_modules) or test.id().replace('unittest.loader._FailedTest.', '') in excluded_modules:
            out.addTest(_Skipped(test.id(), reason))
        else:
            out.addTest(test)
    return out


def main(argv):
    if os.environ.get("LITE2_TEST_TMPDIR"):
        os.makedirs(os.environ["LITE2_TEST_TMPDIR"], exist_ok=True)
        tempfile.tempdir = os.environ["LITE2_TEST_TMPDIR"]
    tempfile.mkdtemp = _mkdtemp
    for path in (str(ROOT), str(PKG)):
        if path not in sys.path:
            sys.path.insert(0, path)
    excluded = set()
    reason = "custom scene not migrated (official-only workspace)"
    if EXCL.exists():
        data = json.loads(EXCL.read_text(encoding="utf-8"))
        excluded = set(data.get("excluded", []))
        excluded_modules = tuple(data.get("excluded_modules", []))
        reason = data.get("reason", reason)
    loader = unittest.defaultTestLoader
    if argv and not argv[0].startswith("-"):
        suite = loader.loadTestsFromNames(argv)
    else:
        suite = loader.discover(str(PKG / "tests"), pattern="test_*.py")
    suite = _filter(suite, excluded, reason, excluded_modules)
    result = unittest.TextTestRunner(verbosity=2 if "-v" in argv else 1).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))