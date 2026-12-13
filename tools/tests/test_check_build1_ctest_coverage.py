# SPDX-License-Identifier: MIT
"""Exercise the coverage gate against the workflow selectors and a CTest inventory."""
import json
from pathlib import Path
import shutil
import sys

import pytest

import check_build1_ctest_coverage as coverage


@pytest.fixture
def check_inventory(tmp_path, monkeypatch, capsys):
    source = Path(__file__).resolve().parents[2] / ".github" / "workflows"
    workflows = tmp_path / "workflows"
    shutil.copytree(source, workflows)
    names = (
        "test_clock_gate",
        "test_software_stop",
        "test_scn01_drive",
        "test_diag_grasp",
        "test_baseline1_mission",
    )

    def show_tests(command, *, text):
        assert command == ["ctest", "--test-dir", str(tmp_path), "--show-only=json-v1"]
        assert text is True
        return json.dumps({"tests": [{"name": name} for name in names]})

    monkeypatch.setattr(coverage.subprocess, "check_output", show_tests)
    monkeypatch.setattr(sys, "argv", ["check_build1_ctest_coverage.py", str(workflows), str(tmp_path)])
    return workflows, capsys


def test_accepts_tests_selected_across_the_build1_workflows(check_inventory):
    _, capsys = check_inventory
    coverage.main()
    assert "CI selectors cover all 5 registered Build 1 CTests" in capsys.readouterr().out


def test_names_a_registered_test_without_a_selector(check_inventory):
    workflows, _ = check_inventory
    workflow = workflows / "build1-scene-tests.yml"
    original = workflow.read_text(encoding="utf-8")
    assert "|clock_gate|" in original
    workflow.write_text(original.replace("|clock_gate|", "|"), encoding="utf-8")

    with pytest.raises(SystemExit, match=r"^Build 1 CTests missing a CI selector: test_clock_gate$"):
        coverage.main()
