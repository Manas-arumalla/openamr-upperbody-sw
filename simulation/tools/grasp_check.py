#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Seeded top-down pick-and-place check on a generated MuJoCo model (openamr_sim/grasp.py): the evidence for the finger collision
of option A (#111), repeatable by anyone with the generated model.

  python3 simulation/tools/grasp_check.py --mjcf build/sim/bp000/openamrobot_bp000.xml [--fingers pieces|hull] [--mu 0.3]
      [--draws 10] [--seed 2026] [--json out.json]

Per arm, `--draws` pick and place pairs from a seeded stream (the same pairs for every object and finger variant), four objects
(step 5's: ordinary, low_friction, heavy, narrow), lift stop L1175. --fingers hull switches the pieces off and the finger's URDF
mesh on (the model before option A), as a control. --mu sets every block's sliding friction at priority 1, so it governs the
contact. Prints the summary as JSON: successes per object and the placement error (median, p90) of the successful episodes.
"""
import argparse
import json
import pathlib
import sys

import mujoco

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from openamr_sim import grasp  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mjcf", required=True)
    parser.add_argument("--fingers", choices=["pieces", "hull"], default="pieces")
    parser.add_argument("--mu", type=float)
    parser.add_argument("--draws", type=int, default=10)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--json")
    opts = parser.parse_args()
    rows, summary = grasp.suite(mujoco, opts.mjcf, opts.fingers, n=opts.draws, seed=opts.seed, mu=opts.mu)
    summary.update({"mjcf": opts.mjcf, "seed": opts.seed, "draws_per_arm": opts.draws, "mujoco": mujoco.__version__})
    if opts.json:
        pathlib.Path(opts.json).write_text(json.dumps({"summary": summary, "rows": rows}, indent=1, default=float) + "\n")
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
