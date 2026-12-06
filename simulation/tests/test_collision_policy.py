# SPDX-License-Identifier: MIT
"""The collision policy of each simulator, read from the model it loads (openamr_sim/collision_policy.py), for the parity report.

Measured 4-6 Dec 2026 (#69 4270e53 with #104): Gazebo off (the expansion has no <self_collide>, sdformat's default is false), Isaac off
(import job: self_collision false), MuJoCo off on #69's branch; with #111 MuJoCo is on: 993 robot body pairs pass the contype/conaffinity
filter and the 138 of them the SRDF disables are excluded (180 excludes in all; the other 42 are parent and child or pairs without
collision geometry). The difference is declared, not hidden: parity_report.py prints it. The negative controls flip each backend's
switch and must be seen.
"""
import xml.etree.ElementTree as ET

import mujoco
import pytest

from openamr_sim import collision_policy as cp
from openamr_sim import isaac


@pytest.fixture(scope="module")
def sdformat_ready():
    try:
        from openamr_sim import gazebo_parity
        gazebo_parity.sdformat()
    except ImportError as e:
        pytest.fail(f"BLOCKED: sdformat14 is not importable ({e}); install ros-jazzy-sdformat-vendor and source /opt/ros/jazzy/setup.bash",
                    pytrace=False)


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_collision_policy_is_reported(sdformat_ready, expansions, models, evidence, tmp_path, name):
    e, m = expansions[name], models[name]
    policy = {"gazebo": cp.gazebo(e.text), "mujoco": cp.mujoco(m), "isaac": cp.isaac(isaac.build_job(e, tmp_path))}
    evidence(f"collision_policy_{name}", policy)
    assert policy["gazebo"]["self_collision"] is False
    assert policy["isaac"]["self_collision"] is False
    # MuJoCo collides robot links with each other exactly when the SRDF matrix is applied as excludes (#111), never without it.
    assert policy["mujoco"]["self_collision"] == (policy["mujoco"]["model_excludes"] > 0), policy["mujoco"]


def test_gazebo_self_collide_is_seen(sdformat_ready, expansions):
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(expansions["bp000"].text))
    switch = root.find("model/self_collide")  # sdformat writes the default explicitly; a second element would be ignored
    assert switch is not None and switch.text == "false"
    switch.text = "true"
    assert cp.gazebo(ET.tostring(root, encoding="unicode"))["self_collision"] is True


def test_mujoco_self_collision_is_seen(generated):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))  # a fresh copy: the session model stays untouched
    robot = m.geom_bodyid != 0
    m.geom_conaffinity[robot] |= m.geom_contype[robot]
    r = cp.mujoco(m)
    assert r["self_collision"] is True and r["body_pairs_through_filter"] > 0


def test_isaac_self_collision_is_seen(expansions, tmp_path):
    job = isaac.build_job(expansions["bp000"], tmp_path)
    job["importer"] = {**job["importer"], "self_collision": True}
    assert cp.isaac(job)["self_collision"] is True
