# SPDX-License-Identifier: MIT
"""Camera fields of view of Gazebo and MuJoCo, read from the model each one loads (openamr_sim/camera_fov.py), for the parity report.

Measured 7 Dec 2026: Gazebo has one camera sensor, `camera_sensor` on `camera_link`, 1.047 rad horizontal at 640 x 480, so 46.83 deg
vertical. On #69's branch MuJoCo's `base_camera` takes that angle from the sensor (engine_overrides.yaml `from_gazebo_sensor`) and the
two agree. With #100 it takes the Gemini 336L datasheet's 68 deg vertical (94 horizontal at 1280 x 800), and the report shows a declared
difference until platform-sw #53 updates the Gazebo sensor. Each side's control changes one angle and must be seen.
"""
import math
import xml.etree.ElementTree as ET

import mujoco
import pytest

from openamr_sim import camera_fov as cf
from openamr_sim.parity import tolerances

TOL = tolerances()["frame_rotation"]["abs"]  # rad; angles are stored to full precision on both sides


@pytest.fixture(scope="module")
def sdformat_ready():
    try:
        from openamr_sim import gazebo_parity
        gazebo_parity.sdformat()
    except ImportError as e:
        pytest.fail(f"BLOCKED: sdformat14 is not importable ({e}); install ros-jazzy-sdformat-vendor and source /opt/ros/jazzy/setup.bash",
                    pytrace=False)


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_camera_fields_of_view_are_reported(sdformat_ready, expansions, models, overrides, evidence, name):
    gz, mj = cf.gazebo(expansions[name].text), cf.mujoco(models[name])
    rows = cf.compare(gz, mj, TOL)
    evidence(f"camera_fov_{name}", rows)
    assert set(gz) == {"camera_sensor"}, sorted(gz)
    assert rows["base_camera"]["gazebo"] is not None
    from_sensor = "from_gazebo_sensor" in overrides["cameras"]["base_camera"]["fovy"]
    # Same angle exactly when MuJoCo takes it from the Gazebo sensor; a sourced angle of its own is a declared difference.
    assert rows["base_camera"]["same"] is from_sensor, rows["base_camera"]
    for cam in ("head_camera", "left_wrist_camera", "right_wrist_camera"):
        assert rows[cam]["gazebo"] is None and rows[cam]["same"] is None


def test_changed_gazebo_angle_is_seen(sdformat_ready, expansions, models):
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(expansions["bp000"].text))
    sensor = [s for s in root.iter("sensor") if s.get("name") == "camera_sensor"]
    assert len(sensor) == 1
    h = sensor[0].find("camera/horizontal_fov")
    before = cf.compare(cf.gazebo(ET.tostring(root, encoding="unicode")), cf.mujoco(models["bp000"]), TOL)["base_camera"]
    h.text = repr(float(h.text) + 0.1)
    after = cf.compare(cf.gazebo(ET.tostring(root, encoding="unicode")), cf.mujoco(models["bp000"]), TOL)["base_camera"]
    assert after["same"] is False
    assert abs(after["vertical_difference_rad"] - before["vertical_difference_rad"]) > 0.05


def test_changed_mujoco_angle_is_seen(sdformat_ready, expansions, generated):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))  # a fresh copy: the session model stays untouched
    gz = cf.gazebo(expansions["bp000"].text)
    m.cam_fovy[m.camera("base_camera").id] = math.degrees(gz["camera_sensor"]["vertical_rad"]) + 1.0
    assert cf.compare(gz, cf.mujoco(m), TOL)["base_camera"]["same"] is False


def _with_sensor(urdf_text, name, kind, frame, horizontal):
    """The SDF of `urdf_text` with one more camera-like sensor: a copy of `camera_sensor` renamed, retyped, remounted and re-angled."""
    import copy
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(urdf_text))
    for link in root.iter("link"):
        legacy = [s for s in link.findall("sensor") if s.get("name") == "camera_sensor"]
        if legacy:
            extra = copy.deepcopy(legacy[0])
            extra.set("name", name)
            extra.set("type", kind)
            extra.find("pose").set("relative_to", frame)
            extra.find("camera/horizontal_fov").text = repr(horizontal)
            link.append(extra)
            return ET.tostring(root, encoding="unicode")
    raise AssertionError("no camera_sensor in the SDF")


@pytest.mark.parametrize("kind", ["rgbd_camera", "depth_camera", "camera"])
def test_sensor_on_the_base_camera_frame_is_paired(sdformat_ready, expansions, models, kind):
    """platform-sw #53 mounts the Gemini 336L as `gemini_rgbd_sensor` (rgbd_camera) on base_camera_link: base_camera pairs with it, not
    with the legacy camera_sensor, whatever the camera type. The angle differs from the legacy one so a wrong pairing is visible."""
    gz = cf.gazebo(_with_sensor(expansions["bp000"].text, "gemini_rgbd_sensor", kind, "base_camera_link", 1.2))
    assert set(gz) == {"camera_sensor", "gemini_rgbd_sensor"}, sorted(gz)
    assert gz["gemini_rgbd_sensor"]["type"] == kind and gz["camera_sensor"]["type"] == "camera"
    row = cf.compare(gz, cf.mujoco(models["bp000"]), TOL)["base_camera"]
    assert row["gazebo"]["sensor"] == "gemini_rgbd_sensor"
    assert abs(row["gazebo"]["horizontal_rad"] - 1.2) < 1e-12


def test_sensor_on_another_frame_is_not_paired(sdformat_ready, expansions, models):
    """Control: the same sensor on the head camera's frame leaves base_camera on the legacy sensor."""
    gz = cf.gazebo(_with_sensor(expansions["bp000"].text, "gemini_rgbd_sensor", "rgbd_camera", "head_camera_link", 1.2))
    assert cf.compare(gz, cf.mujoco(models["bp000"]), TOL)["base_camera"]["gazebo"]["sensor"] == "camera_sensor"
