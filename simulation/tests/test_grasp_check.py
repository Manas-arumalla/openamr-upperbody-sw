# SPDX-License-Identifier: MIT
"""The finger collision evidence of option A (#111), short enough for CI (openamr_sim/grasp.py; the full suite is
tools/grasp_check.py).

Full suite measured 8 Dec 2026 (bp000, L1175, 10 seeded draws per arm, 4 objects, seed 2026, MuJoCo 4.0.1):
  pieces, default friction 80/80, placement 7.4 / 9.4 mm (median / p90); pieces, every block mu 0.3: 79/80, heavy 20/20
  hull (the model before option A), default 80/80, 20.0 / 32.2 mm; hull, mu 0.3: 60/80, heavy 0/20 (as step 5's study).
Here: the heavy block at mu 0.3, two draws per arm. The pieces must hold all of them, and the hull, as the control, must drop
all of them; the same draws for both.
"""
import mujoco

from openamr_sim import grasp


def test_pieces_hold_the_heavy_block_the_hull_drops(generated, evidence):
    xml = generated["bp000"]["xml"]
    out = {}
    for fingers in ("pieces", "hull"):
        rows, summary = grasp.suite(mujoco, xml, fingers, n=2, mu=0.3, objects=("heavy",))
        out[fingers] = {"summary": summary, "rows": rows}
    evidence("grasp_check_heavy_mu03", out)
    assert out["pieces"]["summary"]["episodes"] == 4
    assert out["pieces"]["summary"]["success"] == 4, out["pieces"]["rows"]
    assert out["hull"]["summary"]["success"] == 0, out["hull"]["rows"]


def test_placement_is_tighter_with_the_pieces(generated):
    xml = generated["bp000"]["xml"]
    med = {f: grasp.suite(mujoco, xml, f, n=2, objects=("ordinary",))[1]["place_error_median_mm"] for f in ("pieces", "hull")}
    assert med["pieces"] < med["hull"], med
