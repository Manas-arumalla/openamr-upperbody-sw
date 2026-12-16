# SPDX-License-Identifier: MIT
"""Fail when a registered Build 1 CTest has no selector in the CI workflows."""
import json
from pathlib import Path
import re
import subprocess
import sys

import yaml


def main():
    workflows, build_dir = map(Path, sys.argv[1:])
    scene = yaml.safe_load((workflows / "build1-scene-tests.yml").read_text(encoding="utf-8"))
    patterns = [job["tests"] for job in scene["jobs"]["scene"]["strategy"]["matrix"]["include"]]
    for name in ("build1-arm-diagnostics.yml", "baseline1-acceptance.yml"):
        workflow = yaml.safe_load((workflows / name).read_text(encoding="utf-8"))
        selectors = [
            pattern
            for job in workflow["jobs"].values()
            for step in job.get("steps", [])
            for pattern in re.findall(r"""--ctest-args\s+-R\s+["'](\^test_[^"']+\$)["']""", step.get("run", ""))
        ]
        if not selectors:
            sys.exit(f"No literal CTest selector found in {name}")
        patterns.extend(selectors)

    inventory = subprocess.check_output(
        ["ctest", "--test-dir", str(build_dir), "--show-only=json-v1"], text=True
    )
    names = {test["name"] for test in json.loads(inventory)["tests"]}
    if not names:
        sys.exit("No Build 1 CTests registered")
    missing = sorted(name for name in names if not any(re.search(pattern, name) for pattern in patterns))
    if missing:
        sys.exit("Build 1 CTests missing a CI selector: " + ", ".join(missing))
    print(f"CI selectors cover all {len(names)} registered Build 1 CTests")


if __name__ == "__main__":
    main()
