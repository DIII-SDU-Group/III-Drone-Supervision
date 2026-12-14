"""The conftest's live-configuration-root guard: private roots, and a write into a live one is caught."""

import os
from pathlib import Path

import conftest


def test_each_test_runs_with_private_configuration_roots(_private_configuration_roots):
    for name in ("CONFIG_BASE_DIR", "III_OPERATIONS_ROOT", "III_TUNING_STATE_ROOT"):
        assert Path(os.environ[name]).is_relative_to(_private_configuration_roots)
        assert conftest._live_write_into(os.environ[name]) is None
    assert "III_SYSTEM_PARAMETER_FILE" not in os.environ


def test_the_live_roots_cover_the_workspace_configuration():
    roots = conftest._LIVE_ROOTS
    assert any(root.endswith(os.sep + ".iii") for root in roots)
    assert any(root.endswith(os.sep + ".config") for root in roots)


def test_a_write_into_a_live_root_is_caught(tmp_path, monkeypatch):
    live = Path(os.path.realpath(tmp_path)) / "live"
    live.mkdir()
    monkeypatch.setattr(conftest, "_LIVE_ROOTS", [str(live)])
    (live / "operations").mkdir()
    (live / "living.yaml").write_text("x: 1\n")
    os.rename(live / "living.yaml", live / "renamed.yaml")
    (tmp_path / "elsewhere.yaml").write_text("x: 1\n")
    caught = list(conftest._LIVE_WRITES)
    conftest._LIVE_WRITES.clear()  # caught on purpose: this test must not fail for it
    assert any(entry.startswith("os.mkdir") and entry.endswith("operations") for entry in caught)
    assert any(entry.startswith("open") and entry.endswith("living.yaml") for entry in caught)
    assert any(entry.startswith("os.rename") for entry in caught)
    assert not any("elsewhere" in entry for entry in caught)
