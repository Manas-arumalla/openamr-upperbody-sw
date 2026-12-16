# SPDX-License-Identifier: MIT
import json
import xml.etree.ElementTree as ET

import pytest

from r1_scene_retry import eligible_failure, verify_pins


@pytest.fixture
def evidence(tmp_path):
    results = tmp_path / "results"
    logs = tmp_path / "logs"
    results.mkdir()
    logs.mkdir()

    def setup(scenario="scn07_cancel_resume", extra="", **approach):
        names = ("scn01_drive", "scn02_lift_permit", "scn07_cancel_resume")
        rows = [f'<testcase name="test_{name}">{"<failure/>" if name == scenario else ""}</testcase>'
                for name in names]
        (results / "results.xml").write_text("<testsuite>" + "".join(rows) + extra + "</testsuite>")
        message = {"scn01_drive": "navigate_to_pose 2 m ahead ended with status 6",
                   "scn07_cancel_resume": "the resumed drive ended with status 6"}[scenario]
        report = {"scenario": scenario, "result": "FAIL", "reason": message, "failures": [message],
                  "station_approach": {"status": 6, "tree": "navigate_to_station.xml", "final_map_error_m": 0.06,
                                       "error_message": "Failed to make progress", **approach}}
        (logs / f"{scenario}.json").write_text(json.dumps(report))
        return results, logs

    return setup


@pytest.mark.parametrize(("scenario", "issue"), [("scn01_drive", "201"), ("scn07_cancel_resume", "207")])
def test_attribution_requires_the_station_signature(evidence, scenario, issue):
    assert eligible_failure(*evidence(scenario))["issue"] == issue


@pytest.mark.parametrize("kwargs", [
    {"error_message": "different failure"}, {"final_map_error_m": None}, {"final_map_error_m": 0.08}, {"status": 5}, {"tree": "other.xml"},
    {"extra": '<testcase name="other"><failure/></testcase>'},
    {"extra": '<testcase name="other"><skipped message="BLOCKED"/></testcase>'},
    {"extra": '<testcase name="other"><error/></testcase>'},
])
def test_unrelated_or_unproven_failures_do_not_retry(evidence, kwargs):
    assert eligible_failure(*evidence(**kwargs)) is None


@pytest.mark.parametrize(("nav_events", "case", "action_error", "expected"), [
    (("start", "progress"), "scn07_cancel_resume", "", True),
    (("start", "progress", "start"), "scn07_cancel_resume", "", False),
    (("start", "progress"), "scn01_drive", "", False),
    (("start", "progress"), "scn07_cancel_resume", "unrelated action error", False),
])
def test_ctest_fallback_uses_only_the_failed_station_goal(evidence, tmp_path, nav_events, case, action_error, expected):
    results, logs = evidence(error_message=action_error)
    testing = tmp_path / "Testing"
    tag = "20261212-1635"
    (testing / tag).mkdir(parents=True)
    (testing / "TAG").write_text(f"{tag}\nExperimental\n", encoding="utf-8")
    report = ET.Element("Site")
    test = ET.SubElement(ET.SubElement(report, "Testing"), "Test", Status="failed")
    ET.SubElement(test, "Name").text = f"test_{case}"
    messages = {
        "start": "[bt_navigator]: Begin navigating from current location (0.0, 0.0) to (2.0, 0.0)",
        "progress": "[controller_server]: Failed to make progress",
    }
    output = [messages[event] for event in nav_events]
    output.append("BUILD1 scn07_cancel_resume FAILED CHECK: the resumed drive ended with status 6")
    ET.SubElement(ET.SubElement(ET.SubElement(test, "Results"), "Measurement"), "Value").text = "\n".join(output)
    ET.ElementTree(report).write(testing / tag / "Test.xml", encoding="utf-8")
    match = eligible_failure(results, logs, testing)
    if expected:
        assert match["progress_source"] == "ctest_launch_log"
    else:
        assert match is None


def test_a_second_check_failure_in_the_scenario_disqualifies_it(evidence):
    results, logs = evidence()
    path = logs / "scn07_cancel_resume.json"
    report = json.loads(path.read_text())
    report["failures"].append("another check failed")
    path.write_text(json.dumps(report))
    assert eligible_failure(results, logs) is None


def test_a_missing_mandatory_case_disqualifies_the_retry(evidence):
    results, logs = evidence()
    path = results / "results.xml"
    path.write_text(path.read_text().replace('<testcase name="test_scn01_drive"></testcase>', ""))
    assert eligible_failure(results, logs) is None


def test_pin_check_rejects_mismatched_runtime_inputs(tmp_path):
    manifest = tmp_path / "candidate.repos"
    pins = tmp_path / "pins.yaml"
    manifest.write_text(json.dumps({"repositories": {
        "src/openamr-upperbody-sw": {"version": "upperbody"},
        "src/openamr-platform-sw": {"version": "platform"},
        "src/openamrobot-interfaces": {"version": "interfaces"},
    }}))
    scene = {"pins": {"platform_sw_main": {"sha": "platform"}, "platform_sw_sil": {"sha": "platform"},
                      "openamrobot_interfaces": {"sha": "interfaces"}}}
    pins.write_text(json.dumps(scene))
    verify_pins(manifest, pins, "upperbody")
    scene["pins"]["platform_sw_sil"]["sha"] = "different"
    pins.write_text(json.dumps(scene))
    with pytest.raises(SystemExit, match="openamr-platform-sw"):
        verify_pins(manifest, pins, "upperbody")
