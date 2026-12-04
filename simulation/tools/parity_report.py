#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""One parity table for Gazebo, MuJoCo and Isaac Sim from the evidence the tests write.

  SIM_EVIDENCE_DIR=evidence python3 -m pytest simulation/tests/test_gazebo_parity.py simulation/tests/test_mujoco_parity.py \
      simulation/tests/test_gripper_convention.py
  python3 simulation/tools/parity_report.py --evidence evidence [--usd-report bp000=usd_bp000.json] [--out parity.md]

Reads parity_gazebo_<config>.json and parity_mujoco_<config>.json (written by the parity tests), adds the gripper convention checks of
gripper_convention_<config>.json (test_gripper_convention.py) to those two backends, and, per configuration, the --json output of
check_usd.py. A backend without evidence is BLOCKED, never a pass: Isaac is BLOCKED until a GPU machine has written the USD.
Rows group parameters by their first name part (topology, limits, dynamics, mimic, inertial, frames, geometry, surface, plugin,
actuators, gripper). Each cell: checks, failures, largest error. A parameter class a backend does not have is "n/a".
"""
import argparse
import json
import pathlib
import sys

BACKENDS = ("gazebo", "mujoco", "isaac")


def load(evidence, usd_reports):
    data = {}
    for f in sorted(pathlib.Path(evidence).glob("parity_*_*.json")):
        _, backend, config = f.stem.split("_", 2)
        data.setdefault(config, {})[backend] = json.loads(f.read_text())["summary"]
    for f in sorted(pathlib.Path(evidence).glob("gripper_convention_*.json")):
        config = f.stem.split("_", 2)[2]
        for backend, result in json.loads(f.read_text()).items():
            summary = data.get(config, {}).get(backend)
            if summary is None or "summary" not in result:  # no parity evidence for this backend: it stays BLOCKED
                continue
            summary["checks"] += result["summary"]["checks"]
            summary["failures"] += result["summary"]["failures"]
            summary["by_parameter"].update(result["summary"]["by_parameter"])
    for item in usd_reports:
        config, path = item.split("=", 1)
        data.setdefault(config, {})["isaac"] = json.loads(pathlib.Path(path).read_text())["summary"]
    return data


def classes(summary):
    out = {}
    for name, v in summary["by_parameter"].items():
        c = out.setdefault(name.split(".", 1)[0], {"checks": 0, "failures": 0, "max_error": 0.0})
        c["checks"] += v["checks"]
        c["failures"] += v["failures"]
        c["max_error"] = max(c["max_error"], v.get("max_error") or 0.0)
    return out


def cell(c):
    if c is None:
        return "n/a"
    state = "pass" if not c["failures"] else f"**{c['failures']} fail**"
    return f"{c['checks']} checks, {state}, max {c['max_error']:.2g}"


def render(data):
    lines = ["# Simulator parity against the pinned expansion", ""]
    for config, per in sorted(data.items()):
        lines += [f"## {config}", "", "| Parameters | " + " | ".join(b.capitalize() for b in BACKENDS) + " |",
                  "|---|" + "---|" * len(BACKENDS)]
        cls = {b: classes(per[b]) for b in BACKENDS if b in per}
        rows = sorted({k for c in cls.values() for k in c})
        for row in rows:
            cells = []
            for b in BACKENDS:
                cells.append("BLOCKED (no evidence)" if b not in per else cell(cls[b].get(row)))
            lines.append(f"| {row} | " + " | ".join(cells) + " |")
        total = []
        for b in BACKENDS:
            total.append("BLOCKED" if b not in per else f"{per[b]['checks']} checks, {per[b]['failures']} failures")
        lines += ["| **total** | " + " | ".join(total) + " |", ""]
    lines += ["BLOCKED is not a pass. A pass says the backend was given the numbers the expansion states, not how its physics uses them.",
              "max is the largest error of the class in the units of each parameter (m, rad, kg, relative inertia); tolerances are in",
              "simulation/parity_tolerances.yaml.", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--usd-report", action="append", default=[], help="config=path of check_usd.py --json output")
    parser.add_argument("--out")
    opts = parser.parse_args()
    data = load(opts.evidence, opts.usd_report)
    if not data:
        print(f"BLOCKED: no parity evidence in {opts.evidence}", file=sys.stderr)
        return 3
    text = render(data)
    if opts.out:
        pathlib.Path(opts.out).write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
