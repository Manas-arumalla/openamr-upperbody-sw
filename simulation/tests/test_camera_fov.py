# SPDX-License-Identifier: MIT
"""Camera fields of view of Gazebo and MuJoCo, read from the model each one loads (openamr_sim/camera_fov.py), for the parity report.

Since the platform pin carries platform-sw #53, Gazebo has two camera sensors: the legacy `camera_sensor` on `camera_link` and the
Gemini 336L `gemini_rgbd_sensor` (rgbd_camera) on `base_camera_link`, both 1.047 rad horizontal at 640 x 480, so 46.82 deg vertical
(provisional simulation settings, per #53). MuJoCo's `base_camera` pairs with the sensor on its own frame, the Gemini one, and takes the
datasheet's 68 deg vertical (94 horizontal at 1280 x 800), so the report shows a declared difference. Each side's control changes one
angle and must be seen; changing the legacy sensor must not be.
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
    assert set(gz) == {"camera_sensor", "gemini_rgbd_sensor"}, sorted(gz)
    assert rows["base_camera"]["gazebo"]["sensor"] == "gemini_rgbd_sensor", rows["base_camera"]
    from_sensor = "from_gazebo_sensor" in overrides["cameras"]["base_camera"]["fovy"]
    # Same angle exactly when MuJoCo takes it from the Gazebo sensor; a sourced angle of its own is a declared difference.
    assert rows["base_camera"]["same"] is from_sensor, rows["base_camera"]
    for cam in ("head_camera", "left_wrist_camera", "right_wrist_camera"):
        assert rows[cam]["gazebo"] is None and rows[cam]["same"] is None


def _changed_angle(urdf_text, models, name):
    """base_camera's row before and after adding 0.1 rad to the horizontal angle of the Gazebo sensor `name`."""
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(urdf_text))
    sensor = [s for s in root.iter("sensor") if s.get("name") == name]
    assert len(sensor) == 1, name
    h = sensor[0].find("camera/horizontal_fov")
    before = cf.compare(cf.gazebo(ET.tostring(root, encoding="unicode")), cf.mujoco(models["bp000"]), TOL)["base_camera"]
    h.text = repr(float(h.text) + 0.1)
    after = cf.compare(cf.gazebo(ET.tostring(root, encoding="unicode")), cf.mujoco(models["bp000"]), TOL)["base_camera"]
    return before, after


def test_changed_gazebo_angle_is_seen(sdformat_ready, expansions, models):
    before, after = _changed_angle(expansions["bp000"].text, models, "gemini_rgbd_sensor")
    assert after["same"] is False
    assert abs(after["vertical_difference_rad"] - before["vertical_difference_rad"]) > 0.05


def test_changed_legacy_angle_is_not_seen(sdformat_ready, expansions, models):
    """Control: base_camera reads the sensor on its own frame, so a change of the legacy camera_sensor leaves its row unchanged."""
    before, after = _changed_angle(expansions["bp000"].text, models, "camera_sensor")
    assert after == before


def test_changed_mujoco_angle_is_seen(sdformat_ready, expansions, generated):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))  # a fresh copy: the session model stays untouched
    gz = cf.gazebo(expansions["bp000"].text)
    m.cam_fovy[m.camera("base_camera").id] = math.degrees(gz[cf.pair("base_camera", gz)]["vertical_rad"]) + 1.0
    assert cf.compare(gz, cf.mujoco(m), TOL)["base_camera"]["same"] is False


def _edited_gemini(urdf_text, kind, frame, horizontal):
    """The SDF of `urdf_text` with platform-sw #53's `gemini_rgbd_sensor` retyped, remounted and re-angled."""
    from openamr_sim.gazebo_parity import to_sdf_text
    root = ET.fromstring(to_sdf_text(urdf_text))
    sensor = [s for s in root.iter("sensor") if s.get("name") == "gemini_rgbd_sensor"]
    assert len(sensor) == 1
    sensor[0].set("type", kind)
    sensor[0].find("pose").set("relative_to", frame)
    sensor[0].find("camera/horizontal_fov").text = repr(horizontal)
    return ET.tostring(root, encoding="unicode")


@pytest.mark.parametrize("kind", ["rgbd_camera", "depth_camera", "camera"])
def test_sensor_on_the_base_camera_frame_is_paired(sdformat_ready, expansions, models, kind):
    """platform-sw #53 mounts the Gemini 336L as `gemini_rgbd_sensor` (rgbd_camera) on base_camera_link: base_camera pairs with it, not
    with the legacy camera_sensor, whatever the camera type. The angle differs from the legacy one so a wrong pairing is visible."""
    gz = cf.gazebo(_edited_gemini(expansions["bp000"].text, kind, "base_camera_link", 1.2))
    assert set(gz) == {"camera_sensor", "gemini_rgbd_sensor"}, sorted(gz)
    assert gz["gemini_rgbd_sensor"]["type"] == kind and gz["camera_sensor"]["type"] == "camera"
    row = cf.compare(gz, cf.mujoco(models["bp000"]), TOL)["base_camera"]
    assert row["gazebo"]["sensor"] == "gemini_rgbd_sensor"
    assert abs(row["gazebo"]["horizontal_rad"] - 1.2) < 1e-12


def test_sensor_on_another_frame_is_not_paired(sdformat_ready, expansions, models):
    """Control: the Gemini sensor moved to the head camera's frame leaves base_camera on the legacy sensor."""
    gz = cf.gazebo(_edited_gemini(expansions["bp000"].text, "rgbd_camera", "head_camera_link", 1.2))
    assert cf.compare(gz, cf.mujoco(models["bp000"]), TOL)["base_camera"]["gazebo"]["sensor"] == "camera_sensor"
