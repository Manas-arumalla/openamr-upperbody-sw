#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Steps per second of the MuJoCo model with and without self collision, on this machine (review of #111).

  source /opt/ros/jazzy/setup.bash
  OMP_NUM_THREADS=1 python3 simulation/tools/self_collision_speed.py --platform-sw <checkout at the pin> \
      --openarm-description <checkout at the pin> --openarm-mujoco <checkout at the pin> [--config bp000] [--runs 7] [--steps 3000]

Generates the configuration twice from the same locked expansion into a temporary directory: once with engine_overrides.yaml as
reviewed, once with only contact.mujoco_self_collision set to false. Then it times mj_step from the L1175_home keyframe in two
scenarios: holding (controls of the keyframe) and both arms commanded to the L1175_hands_up keyframe's controls. The two models run
interleaved, so CPU frequency drift hits both alike. Prints JSON: median, min and max steps per second, and mean contacts per step.
Equal contacts mean the difference is the cost of filtering the extra pairs, not of resolving contacts. A machine fact, not a gate.
"""
import argparse
import json
import pathlib
import statistics
import sys
import tempfile
import time

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from openamr_sim import expand as ex  # noqa: E402
from openamr_sim import mjcf  # noqa: E402

SCENARIOS = {"hold": "L1175_home", "arms_move": "L1175_hands_up"}


def models(expansion, out, openarm_mujoco=None):
    import mujoco
    ov = yaml.safe_load(pathlib.Path(mjcf.OVERRIDES).read_text())
    ov["contact"]["mujoco_self_collision"]["value"] = False
    off = out / "engine_overrides_self_collision_off.yaml"
    off.write_text(yaml.safe_dump(ov, sort_keys=False))
    result = {}
    for label, overrides in (("with", mjcf.OVERRIDES), ("without", off)):
        report = mjcf.generate(expansion, out / label, overrides=overrides, openarm_mujoco=openarm_mujoco)
        result[label] = mujoco.MjModel.from_xml_path(str(out / label / report["mjcf"]))
    return result


def run(m, target_key, steps):
    import mujoco
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("L1175_home").id)
    d.ctrl[:] = m.key(target_key).ctrl
    contacts = 0
    start = time.perf_counter()
    for _ in range(steps):
        mujoco.mj_step(m, d)
        contacts += d.ncon
    return steps / (time.perf_counter() - start), contacts / steps


def main():
    import mujoco
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default="bp000", choices=sorted(ex.CONFIGURATIONS))
    parser.add_argument("--platform-sw", required=True)
    parser.add_argument("--openarm-description", required=True)
    parser.add_argument("--openarm-mujoco", help="openarm_mujoco at its pin (the finger collision pieces)")
    parser.add_argument("--runs", type=int, default=7)
    parser.add_argument("--steps", type=int, default=3000)
    opts = parser.parse_args()
    try:
        expansion = ex.expand(opts.config, opts.platform_sw, opts.openarm_description)
    except ex.LockMismatch as err:
        print(f"FAIL: {err}", file=sys.stderr)
        return 2
    except ex.NotLocked as err:
        print(f"BLOCKED: {err}", file=sys.stderr)
        return 3
    with tempfile.TemporaryDirectory() as tmp:
        m = models(expansion, pathlib.Path(tmp), opts.openarm_mujoco)
    out = {"configuration": opts.config, "mujoco": mujoco.__version__, "steps": opts.steps, "runs": opts.runs,
           "timestep_s": m["with"].opt.timestep, "excludes": {k: int(v.nexclude) for k, v in m.items()}}
    for scenario, key in SCENARIOS.items():
        times = {"without": [], "with": []}
        contacts = {}
        for _ in range(opts.runs):
            for label in ("without", "with"):
                sps, c = run(m[label], key, opts.steps)
                times[label].append(sps)
                contacts[label] = c
        out[scenario] = {label: {"median_steps_per_s": round(statistics.median(v)), "min": round(min(v)), "max": round(max(v)),
                                 "mean_contacts": round(contacts[label], 2)} for label, v in times.items()}
        out[scenario]["ratio_with_over_without"] = round(statistics.median(times["with"]) / statistics.median(times["without"]), 3)
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
