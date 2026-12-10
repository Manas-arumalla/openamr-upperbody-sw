# SPDX-License-Identifier: MIT
"""The gripper convention in the model each simulator loads (plan r5 parity item; ADR-009 point 5; upperbody test M05).

Closed is 0 on both hands, open is each hand's own far limit (+0.7854 rad left, -0.7854 rad right), finger_joint2 follows finger_joint1.
The names are tied to the geometry: the fingertip gap (openamr_sim/gripper_convention.py) is below 1 mm at closed and above 100 mm at
open, M05's thresholds. The URDF is the reference; MuJoCo's compiled model and the SDF sdformat makes for Gazebo must give the same
ranges and the same gaps, within frame_position of parity_tolerances.yaml (the gap is a length built from frames and mesh vertices).

Measured 4 Dec 2026 (#69 4270e53, platform 8e7a454; bp000 and bp050 alike): URDF gap 0.0825 mm closed, 133.093 mm open on both hands;
Gazebo equal to the URDF to 0 m, MuJoCo to 6.7e-9 m (float32 mesh vertices). Driven in MuJoCo from L1175_home for 3 s: open settles at
0.7764 rad, gap 132.2 mm (the gripper kp of 5 N m/rad holds 0.045 N m of finger weight 9 mrad short of the limit), closed at 0.0000 rad,
gap 0.08 mm. Isaac: the import input is checked here; the USD is BLOCKED without a GPU like the rest of check_usd.py.
"""
import xml.etree.ElementTree as ET

import mujoco
import pytest

from openamr_sim import gripper_convention as gc
from openamr_sim import isaac
from openamr_sim import physics as ph
from openamr_sim.parity import tolerances
from openamr_sim.urdf_model import URDF

CLOSED_BELOW = 0.001  # m, M05: at closed the fingertips are within a millimetre
OPEN_ABOVE = 0.100    # m, M05: at open they are more than 100 mm apart
KEY = "L1175_home"
TOL = tolerances()


@pytest.fixture(scope="module")
def gazebo_hands():
    try:
        from openamr_sim import gazebo_parity
        gazebo_parity.sdformat()
    except ImportError as e:
        pytest.fail(f"BLOCKED: sdformat14 is not importable ({e}); install ros-jazzy-sdformat-vendor and source /opt/ros/jazzy/setup.bash",
                    pytrace=False)
    return gc.GazeboHands


def reference(expansion):
    hands = gc.UrdfHands(URDF(expansion.text), expansion.package_dirs)
    return hands, gc.gaps(hands)


def gap_failures(report, side):
    return [f for f in report.failures if f["parameter"] == "gripper.gap" and f["where"].startswith(side)]


def test_the_expansion_keeps_the_convention(expansions):
    hands, ref = reference(expansions["bp000"])
    assert not gc.convention_problems(hands.ranges(), TOL["joint_limit_position"]["abs"])
    for side in gc.SIDES:
        assert ref[side]["closed"] < CLOSED_BELOW, (side, ref[side])
        assert ref[side]["open"] > OPEN_ABOVE, (side, ref[side])


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_simulators_carry_the_convention(expansions, models, gazebo_hands, evidence, name):
    """Same finger ranges, same convention, MuJoCo control range = joint range, same fingertip gaps at closed and open."""
    e = expansions[name]
    ref_hands = gc.UrdfHands(URDF(e.text), e.package_dirs)
    reports, out = {}, {}
    for backend, hands in (("mujoco", gc.MujocoHands(mujoco, models[name])), ("gazebo", gazebo_hands(e.text, e.package_dirs))):
        reports[backend], out["reference_gap_m"], gap = gc.compare(hands, ref_hands, TOL)
        out[backend] = {"summary": reports[backend].summary(), "failures": reports[backend].failures, "gap_m": gap}
    evidence(f"gripper_convention_{name}", out)
    expected = {"gazebo": 7, "mujoco": 11}  # 2 ranges, 1 convention, 4 gaps; MuJoCo also 2 limited flags and 2 control ranges
    for backend, r in reports.items():
        assert r.checks == expected[backend] and not r.failures, (backend, r.checks, r.failures)


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_mujoco_commands_open_and_close_each_hand(expansions, models, overrides, evidence, name):
    m = models[name]
    ranges = gc.UrdfHands(URDF(expansions[name].text), expansions[name].package_dirs).ranges()
    period = ph.controller_period_steps(m, overrides)
    opened = gc.drive(mujoco, m, {s: gc.ends(*ranges[s])[1] for s in gc.SIDES}, KEY, period)
    closed = gc.drive(mujoco, m, {s: gc.ends(*ranges[s])[0] for s in gc.SIDES}, KEY, period)
    evidence(f"gripper_commands_{name}", {"key": KEY, "open": opened, "closed": closed})
    for side in gc.SIDES:
        assert opened[side]["gap"] > OPEN_ABOVE, (side, opened[side])
        assert closed[side]["gap"] < CLOSED_BELOW, (side, closed[side])


def test_isaac_import_input_keeps_the_convention(expansions, tmp_path):
    """The URDF the Isaac job imports (meshes made absolute) gives the same ranges and gaps; the finger is a position drive."""
    e = expansions["bp000"]
    job = isaac.build_job(e, tmp_path)
    hands = gc.UrdfHands(URDF((tmp_path / job["urdf"]).read_text()), {})
    r, _, _ = gc.compare(hands, gc.UrdfHands(URDF(e.text), e.package_dirs), TOL)
    assert r.checks >= 7 and not r.failures, r.failures
    for side in gc.SIDES:
        assert job["drives"][gc.leader(side)]["mode"] == "position"


# --- negative controls: each defect the convention guards against fails --------------------------------------------------------------

def test_one_number_for_both_hands_is_detected():
    assert gc.convention_problems({"left": (0.0, 0.7854), "right": (0.0, 0.7854)}, 1e-9)
    assert gc.convention_problems({"left": (0.0, 0.7854), "right": (-0.7854, -0.1)}, 1e-9)


def test_one_number_command_leaves_the_right_hand_closed_in_mujoco(models, overrides):
    """+0.7854 sent to both hands raises nothing in MuJoCo: the right control range clamps it to 0. Only the gap shows it."""
    m = models["bp000"]
    r = gc.drive(mujoco, m, {"left": 0.7854, "right": 0.7854}, KEY, ph.controller_period_steps(m, overrides))
    assert r["left"]["gap"] > OPEN_ABOVE
    assert r["right"]["gap"] < CLOSED_BELOW


def test_flipped_finger_axis_is_detected_in_gazebo(expansions, gazebo_hands):
    e = expansions["bp000"]
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(e.text))
    xyz = root.find("model/joint[@name='openarm_right_finger_joint1']/axis/xyz")
    xyz.text = " ".join(repr(-float(v)) for v in xyz.text.split())
    mutated = gazebo_hands(ET.tostring(root, encoding="unicode"), e.package_dirs)
    r, _, _ = gc.compare(mutated, gc.UrdfHands(URDF(e.text), e.package_dirs), TOL)
    assert gap_failures(r, "right") and not gap_failures(r, "left"), r.failures


def test_flipped_finger_axis_is_detected_in_mujoco(expansions, generated):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))  # a fresh copy: the session model stays untouched
    m.jnt_axis[m.joint("openarm_right_finger_joint1").id] *= -1
    e = expansions["bp000"]
    r, _, _ = gc.compare(gc.MujocoHands(mujoco, m), gc.UrdfHands(URDF(e.text), e.package_dirs), TOL)
    assert gap_failures(r, "right") and not gap_failures(r, "left"), r.failures


def test_range_sign_change_is_detected_in_mujoco(expansions, generated):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))
    m.jnt_range[m.joint("openarm_right_finger_joint1").id] = [0.0, 0.7854]
    e = expansions["bp000"]
    r, _, _ = gc.compare(gc.MujocoHands(mujoco, m), gc.UrdfHands(URDF(e.text), e.package_dirs), TOL)
    assert {f["parameter"] for f in r.failures} >= {"gripper.range", "gripper.convention"}, r.failures


def test_gap_reads_the_urdf_mesh_when_it_does_not_collide(expansions, generated):
    """The finger's URDF collision mesh is found by name, not by its contact bits. Option A of #111 keeps that mesh as a non-colliding
    reference geom and collides with openarm_mujoco's pieces; the gap must still be the URDF mesh's. Here the four finger meshes'
    contacts are switched off, and the gaps must stay equal to the URDF's."""
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))
    fingers = {m.jnt_bodyid[m.joint(j).id] for s in gc.SIDES for j in (gc.leader(s), gc.follower(s))}
    off = [g for g in range(m.ngeom) if m.geom_bodyid[g] in fingers and "__collision_" in (m.geom(g).name or "")]
    assert len(off) == 4, off
    m.geom_contype[off] = 0
    m.geom_conaffinity[off] = 0
    e = expansions["bp000"]
    r, _, _ = gc.compare(gc.MujocoHands(mujoco, m), gc.UrdfHands(URDF(e.text), e.package_dirs), TOL)
    assert not r.failures, r.failures
