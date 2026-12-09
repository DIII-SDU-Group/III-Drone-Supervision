"""The workspace logging lint over this package (docs/logging-conventions.md).

``scripts/lint/check_logging.py`` of the III workspace: unthrottled logs in
timer, subscription and service callbacks, swallowed exceptions, ``print`` in
daemon and Runtime modules, and bare "failed." messages. Outside the
workspace (the repository on its own) the lint is not there and the test is
skipped.
"""

from pathlib import Path
import subprocess
import sys

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
SOURCES = ("iii_drone_supervision",)


def _lint() -> Path | None:
    for parent in PACKAGE.parents:
        candidate = parent / "scripts" / "lint" / "check_logging.py"
        if candidate.is_file():
            return candidate
    return None


def test_the_package_follows_the_logging_conventions():
    lint = _lint()
    if lint is None:
        pytest.skip("not inside the III workspace: scripts/lint/check_logging.py is absent")
    paths = [str(PACKAGE / source) for source in SOURCES if (PACKAGE / source).exists()]
    result = subprocess.run([sys.executable, str(lint), *paths], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stdout + result.stderr
