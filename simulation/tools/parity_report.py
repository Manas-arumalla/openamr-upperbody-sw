#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""One parity table for Gazebo, MuJoCo and Isaac Sim from the evidence the tests write.

  SIM_EVIDENCE_DIR=evidence python3 -m pytest simulation/tests/test_gazebo_parity.py simulation/tests/test_mujoco_parity.py \
      simulation/tests/test_gripper_convention.py simulation/tests/test_collision_policy.py \
      simulation/tests/test_camera_fov.py
  python3 simulation/tools/parity_report.py --evidence evidence [--usd-report bp000=usd_bp000.json] [--out parity.md]

Reads parity_gazebo_<config>.json and parity_mujoco_<config>.json (written by the parity tests), adds the gripper convention checks of
gripper_convention_<config>.json (test_gripper_convention.py) to those two backends, the collision policy of each backend from
collision_policy_<config>.json (test_collision_policy.py; a difference is printed as a declared difference), the camera fields of
view from camera_fov_<config>.json (test_camera_fov.py, same rule), and, per configuration,
the --json output of check_usd.py. A backend without evidence is BLOCKED, never a pass: Isaac is BLOCKED until a GPU machine has
written the USD.
Rows group parameters by their first name part (topology, limits, dynamics, mimic, inertial, frames, geometry, surface, plugin,
actuators, gripper). Each cell: checks, failures, largest error. A parameter class a backend does not have is "n/a".
"""
import argparse
import json
import math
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


def policy_cell(p):
    if p is None:
        return "BLOCKED (no evidence)"
    if not p["self_collision"]:
        return "off"
    if "excluded_pairs" in p:
        return f"on: {p['body_pairs_through_filter']} robot body pairs, {p['excluded_pairs']} excluded (SRDF)"
    return "on"


def render_policies(policies):
    """Self collision per backend: a declared difference when the backends do not agree."""
    lines = []
    for config, per in sorted(policies.items()):
        cells = [policy_cell(per.get(b)) for b in BACKENDS]
        states = {per[b]["self_collision"] for b in BACKENDS if b in per}
        note = "declared difference" if len(states) > 1 else "same"
        lines.append(f"| {config} | " + " | ".join(cells) + f" | {note} |")
    if not lines:
        return []
    return (["## Collision policy (robot links against each other)", "",
             "| Configuration | " + " | ".join(b.capitalize() for b in BACKENDS) + " | |", "|---|" + "---|" * (len(BACKENDS) + 1)]
            + lines + ["", "Source of the policy: the SRDF's allowed collision matrix. Isaac: the import job's importer setting.", ""])


def _deg(rad):
    return "?" if rad is None else f"{math.degrees(rad):.2f}"


def render_cameras(cameras):
    """Camera fields of view: Gazebo sensor against MuJoCo camera; a disagreement is a declared difference."""
    lines = []
    for config, rows in sorted(cameras.items()):
        for cam, r in sorted(rows.items()):
            m = r["mujoco"]
            mj = f"{_deg(m['vertical_rad'])} deg vertical" + (f", {_deg(m['horizontal_rad'])} horizontal at {m['width']} x {m['height']}"
                                                            if m["width"] else ", no image size")
            g = r["gazebo"]
            gz = "no camera sensor" if g is None else (f"{g['sensor']}: {_deg(g['vertical_rad'])} deg vertical, "
                                                       f"{_deg(g['horizontal_rad'])} horizontal at {g['width']} x {g['height']}")
            note = "n/a" if r["same"] is None else ("same" if r["same"] else "declared difference")
            lines.append(f"| {config} | {cam} | {gz} | {mj} | not imported | {note} |")
    if not lines:
        return []
    return (["## Cameras (field of view)", "", "| Configuration | Camera | Gazebo | MuJoCo | Isaac | |", "|---|---|---|---|---|---|"]
            + lines + ["", "Vertical angles are compared. Gazebo states the horizontal angle and the image size; MuJoCo the "
                       "vertical angle.", ""])


def render(data, policies=None, cameras=None):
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
        declared = [(b, d) for b in BACKENDS if b in per for d in per[b].get("declared", [])]
        if declared:
            lines += ["Declared differences (passed by a stated rule, not hidden):", ""]
            lines += [f"- {b.capitalize()}, {d['parameter']} {d['where']}: reference {d['reference']}, backend {d['backend']}, "
                      f"difference {d['error']:.4g}; {d['note']}" for b, d in declared]
            lines += [""]
    lines += render_policies(policies or {})
    lines += render_cameras(cameras or {})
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
    policies = {f.stem.split("_", 2)[2]: json.loads(f.read_text())
                for f in sorted(pathlib.Path(opts.evidence).glob("collision_policy_*.json"))}
    cameras = {f.stem.split("_", 2)[2]: json.loads(f.read_text()) for f in sorted(pathlib.Path(opts.evidence).glob("camera_fov_*.json"))}
    if not data:
        print(f"BLOCKED: no parity evidence in {opts.evidence}", file=sys.stderr)
        return 3
    text = render(data, policies, cameras)
    if opts.out:
        pathlib.Path(opts.out).write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
