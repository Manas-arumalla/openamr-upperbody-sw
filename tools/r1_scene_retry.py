# SPDX-License-Identifier: MIT
"""Validate the input and classify the original drive lane for the R1 Option 1 gate."""
import argparse
import json
import math
import os
import re
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


DRIVE_CASES = {"test_scn01_drive", "test_scn02_lift_permit", "test_scn07_cancel_resume"}
RETRY_MESSAGES = {
    "scn01_drive": ("201", "navigate_to_pose 2 m ahead ended with status 6"),
    "scn07_cancel_resume": ("207", "the resumed drive ended with status 6"),
}
# The recorded #201/#207 signature bounds final position error at 7 cm.
# This is a retry classifier, not a change to the goal tolerance.
MAX_STATION_ERROR_M = 0.07


def verify_pins(manifest, pins, upperbody_sha):
    release = yaml.safe_load(manifest.read_text(encoding="utf-8"))["repositories"]
    scene = yaml.safe_load(pins.read_text(encoding="utf-8"))["pins"]
    expected = {
        "openamr-upperbody-sw": (upperbody_sha,),
        "openamr-platform-sw": (scene["platform_sw_main"]["sha"], scene["platform_sw_sil"]["sha"]),
        "openamrobot-interfaces": (scene["openamrobot_interfaces"]["sha"],),
    }
    for repo, actual in expected.items():
        locked = release[f"src/{repo}"]["version"]
        if any(sha != locked for sha in actual):
            raise SystemExit(f"{repo}: frozen manifest {locked}, scene uses {', '.join(actual)}")


def ctest_progress_failure(testing_dir, scenario, message):
    """Use only the failing scenario's final navigation goal in the active CTest report."""
    if testing_dir is None:
        return False
    try:
        tag = re.match(r"^\d{8}-\d{4}(?=\n|$)", (testing_dir / "TAG").read_text(encoding="utf-8"))
        if tag is None:
            return False
        report = ET.parse(testing_dir / tag.group(0) / "Test.xml")
    except (OSError, ET.ParseError):
        return False
    for test in report.findall("./Testing/Test"):
        if test.get("Status") != "failed" or test.findtext("Name") != f"test_{scenario}":
            continue
        output = test.findtext("./Results/Measurement/Value", "")
        before_failure, check, _ = output.rpartition(f"BUILD1 {scenario} FAILED CHECK: {message}")
        _, nav_start, station_output = before_failure.rpartition("[bt_navigator]: Begin navigating from current location")
        return bool(check and nav_start and "[controller_server]: Failed to make progress" in station_output)
    return False


def eligible_failure(results, logs, ctest_testing_dir=None):
    cases = []
    for path in results.rglob("*.xml"):
        cases.extend(ET.parse(path).getroot().iter("testcase"))
    if not DRIVE_CASES <= {case.get("name") for case in cases}:
        return None
    if any(case.find("skipped") is not None or case.find("error") is not None for case in cases):
        return None
    failed = [case for case in cases if case.find("failure") is not None]
    if len(failed) != 1 or failed[0].get("name") not in {"test_" + name for name in RETRY_MESSAGES}:
        return None
    scenario = failed[0].get("name").removeprefix("test_")
    issue, message = RETRY_MESSAGES[scenario]
    path = logs / f"{scenario}.json"
    if not path.is_file():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    if (data.get("scenario") != scenario or data.get("result") != "FAIL"
            or data.get("failures") != [message] or data.get("reason") != message
            or data.get("expected_failures")):
        return None
    approach = data.get("station_approach") or {}
    error = approach.get("final_map_error_m")
    if (approach.get("status") != 6 or approach.get("tree") != "navigate_to_station.xml"
            or type(error) not in (int, float) or not math.isfinite(error)
            or not 0 <= error <= MAX_STATION_ERROR_M):
        return None
    progress = "failed to make progress"
    action_error = approach.get("error_message") or ""
    if progress in action_error.lower():
        source = "station_approach.error_message"
    elif progress in " ".join(failed[0].itertext()).lower():
        source = "junit_failure"
    elif not action_error.strip() and ctest_progress_failure(ctest_testing_dir, scenario, message):
        source = "ctest_launch_log"
    else:
        return None
    return {"scenario": scenario, "issue": issue, "status": 6, "final_map_error_m": error, "progress_source": source}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    verify = sub.add_parser("verify-pins")
    verify.add_argument("manifest", type=Path)
    verify.add_argument("pins", type=Path)
    verify.add_argument("upperbody_sha")
    classify = sub.add_parser("classify")
    classify.add_argument("results", type=Path)
    classify.add_argument("logs", type=Path)
    classify.add_argument("receipt", type=Path)
    classify.add_argument("--ctest-testing-dir", type=Path)
    args = parser.parse_args()
    if args.command == "verify-pins":
        verify_pins(args.manifest, args.pins, args.upperbody_sha)
        return
    match = None
    if os.environ.get("TEST_RC") == "1" and os.environ.get("COUNT_RC") == "1":
        match = eligible_failure(args.results, args.logs, args.ctest_testing_dir)
    receipt = {
        "retry": match is not None,
        "failure": match,
        "sha": os.environ["GITHUB_SHA"],
        "manifest": os.environ["MANIFEST_SHA"],
        "run_id": os.environ["GITHUB_RUN_ID"],
        "attempt": os.environ["GITHUB_RUN_ATTEMPT"],
    }
    args.receipt.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
