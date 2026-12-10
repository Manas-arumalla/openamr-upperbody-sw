# SPDX-License-Identifier: MIT
"""Structural parity of the model Gazebo loads (the expansion converted by sdformat, as gz-sim does) with the pinned expansion.

Topology after fixed-joint lumping, joint limits and dynamics, mimic, link and joint frames, lumped masses, centres of mass and
inertias, collision and visual geometry, the friction of the <gazebo> tags, and the DiffDrive plugin against the wheel geometry.
Tolerances: simulation/parity_tolerances.yaml. The mutation tests change one value in the SDF and show that it fails.
sdformat 14 comes from ros-jazzy-sdformat-vendor (on the Python path after `source /opt/ros/jazzy/setup.bash`); without it the tests
fail as BLOCKED.
"""
import subprocess
import xml.etree.ElementTree as ET

import pytest

from openamr_sim import expand as ex


@pytest.fixture(scope="module")
def gz():
    try:
        from openamr_sim import gazebo_parity
        gazebo_parity.sdformat()
    except ImportError as e:
        pytest.fail(f"BLOCKED: sdformat14 is not importable ({e}); install ros-jazzy-sdformat-vendor and source /opt/ros/jazzy/setup.bash",
                    pytrace=False)
    return gazebo_parity


@pytest.fixture(scope="module")
def results(gz, expansions, evidence):
    out = {}
    for name, e in expansions.items():
        rep = gz.GazeboParity(e.text).run()
        out[name] = rep
        evidence(f"parity_gazebo_{name}", {"summary": rep.summary(), "failures": rep.failures[:50]})
    return out


def structural(rep):
    return [f for f in rep.failures if not f["parameter"].startswith("surface.")]


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_parity(results, name):
    rep = results[name]
    assert rep.checks > 900
    assert not structural(rep), structural(rep)[:10]


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_every_parameter_class_is_checked(results, name):
    by = results[name].by_parameter
    for prefix in ("topology.links", "topology.parent", "limits.position", "limits.effort", "limits.velocity", "dynamics.damping",
                   "dynamics.friction", "mimic.polycoef", "frames.position", "frames.rotation", "frames.joint_axis", "frames.joint_anchor",
                   "inertial.mass", "inertial.com", "inertial.inertia", "geometry.collision_pairing", "geometry.size", "geometry.mesh_uri",
                   "geometry.mesh_scale", "surface.mu", "plugin.wheel_separation", "plugin.wheel_radius"):
        assert any(k.startswith(prefix) and v["checks"] > 0 for k, v in by.items()), prefix


def test_lumping_keeps_the_mass(results, expansions):
    """sdformat merges 67 URDF links into 22 SDF links and keeps every gram: the declared difference costs nothing."""
    from openamr_sim.urdf_model import URDF
    u = URDF(expansions["bp000"].text)
    assert len(u.links) > results["bp000"].by_parameter["frames.position"]["checks"]
    assert results["bp000"].by_parameter["inertial.total_mass"]["failures"] == 0


def friction_commit_expansion(platform_sw_main, openarm_description, monkeypatch):
    """bp000 expanded with platform-sw at the friction commit engine_overrides.yaml cites (#135), not at the pin. Not locked: a control
    input, never a model the backends use."""
    pins = ex.pins()
    head = subprocess.run(["git", "-C", str(platform_sw_main), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    monkeypatch.setattr(ex, "pins", lambda: {**pins, "openamr_platform_sw": head})
    return ex.expand("bp000", platform_sw_main, openarm_description, check_lock=False).text


@pytest.mark.xfail(strict=True, reason=(  # tracking: platform-sw #218 (base_link), upperbody-sw #145 (platform pin)
    "Measured 4 Dec 2026 at the platform pin 8e7a454: 20 of the friction checks fail in bp000. Every robot collision Gazebo gets has "
    "sdformat's default friction mu = mu2 = 1, slip 0: the expansion states friction as <surface> blocks under <gazebo reference>, which "
    "sdformat copies under <link>, where gz-sim never reads them. Drive wheels: stated mu 1.5, mu2 0.5, slip 0.001, fdir1 1 0 0; castor "
    "spheres: stated 0; base_link: stated 0.2. platform-sw #135 (0741778) writes the wheel and castor friction as mu1/mu2 tags, and "
    "test_friction_reaches_gazebo_at_the_friction_commit shows they then arrive; base_link's block is still a <surface> on platform-sw "
    "main d60edbd. Moving the pin (upperbody-sw #145) changes this result; strict, so the change is noticed."))
@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_friction_reaches_gazebo(results, name):
    failures = [f for f in results[name].failures if f["parameter"].startswith("surface.")]
    assert not failures, failures[:10]


def test_friction_reaches_gazebo_at_the_friction_commit(gz, platform_sw_main, openarm_description, monkeypatch):
    """Positive control of the friction check: with platform-sw at the commit of #135, wheel and castor friction reach the SDF."""
    rep = gz.GazeboParity(friction_commit_expansion(platform_sw_main, openarm_description, monkeypatch)).run()
    wheels = [f for f in rep.failures if f["parameter"].startswith("surface.") and "base_link:" not in f["where"]]
    assert rep.by_parameter["surface.mu"]["checks"] >= 6
    assert not wheels, wheels
    assert not structural(rep), structural(rep)[:10]


def _sdf(gz, text):
    return ET.fromstring(gz.to_sdf_text(text))


def _set(root, path, value):
    e = root.find(path)
    assert e is not None, path
    e.text = value


def _scale(root, path, factor):
    e = root.find(path)
    assert e is not None, path
    e.text = repr(float(e.text) * factor)


def _shift_pose(root, path, dx=0.0, dz=0.0):
    e = root.find(path)
    v = [float(x) for x in e.text.split()]
    v[0] += dx
    v[2] += dz
    e.text = " ".join(repr(x) for x in v)


def _mesh_scale(root):
    for s in root.iter("scale"):
        s.text = "1 1 1.01"
        return
    raise AssertionError("no mesh scale")


MUTATIONS = [
    ("inertial.mass", lambda r: _scale(r, "model/link[@name='openarm_left_link3']/inertial/mass", 1.0001)),
    ("inertial.inertia", lambda r: _scale(r, "model/link[@name='lift_carriage_link']/inertial/inertia/ixx", 1.001)),
    ("inertial.com", lambda r: _shift_pose(r, "model/link[@name='openarm_right_link5']/inertial/pose", dx=1e-5)),
    ("limits.position", lambda r: _set(r, "model/joint[@name='openarm_right_joint4']/axis/limit/upper", "2.44")),
    ("limits.effort", lambda r: _set(r, "model/joint[@name='lift_joint']/axis/limit/effort", "1")),
    ("dynamics.damping", lambda r: _set(r, "model/joint[@name='openarm_left_joint1']/axis/dynamics/damping", "0")),
    ("dynamics.friction", lambda r: _set(r, "model/joint[@name='openarm_left_joint5']/axis/dynamics/friction", "0.05")),
    ("frames.joint_axis", lambda r: _set(r, "model/joint[@name='openarm_left_joint2']/axis/xyz", "0 0 1")),
    ("frames.position", lambda r: _shift_pose(r, "model/joint[@name='openarm_left_joint4']/pose", dz=1e-5)),
    ("mimic.polycoef", lambda r: _set(r, "model/joint[@name='openarm_left_finger_joint2']/axis/mimic/multiplier", "0.9")),
    ("geometry.size", lambda r: _scale(r, "model/link[@name='left_wheel_link']/collision/geometry/cylinder/radius", 0.98)),
    ("geometry.mesh_scale", _mesh_scale),
    ("topology.joint_type", lambda r: r.find("model/joint[@name='lift_joint']").set("type", "revolute")),
]


@pytest.mark.parametrize("parameter,mutate", MUTATIONS, ids=[p for p, _ in MUTATIONS])
def test_mutation_is_detected(gz, expansions, parameter, mutate):
    text = expansions["bp000"].text
    root = _sdf(gz, text)
    mutate(root)
    rep = gz.GazeboParity(text, sdf_text=ET.tostring(root, encoding="unicode")).run()
    assert any(f["parameter"].startswith(parameter) for f in rep.failures), (parameter, structural(rep)[:5])


def test_unmutated_round_trip_passes(gz, expansions):
    """The mutation tests start from the SDF text sdformat writes; unchanged, that text passes like the direct conversion."""
    text = expansions["bp000"].text
    rep = gz.GazeboParity(text, sdf_text=gz.to_sdf_text(text)).run()
    assert not structural(rep), structural(rep)[:10]


def test_mutated_friction_is_detected(gz, platform_sw_main, openarm_description, monkeypatch):
    text = friction_commit_expansion(platform_sw_main, openarm_description, monkeypatch)
    root = _sdf(gz, text)
    _set(root, "model/link[@name='left_wheel_link']/collision/surface/friction/ode/mu", "1.4")
    rep = gz.GazeboParity(text, sdf_text=ET.tostring(root, encoding="unicode")).run()
    assert any(f["parameter"] == "surface.mu" and "left_wheel_link" in f["where"] for f in rep.failures)


def test_diff_drive_separation_is_checked(gz, expansions):
    """The plugin value is compared with the wheel joints: a plugin separation that differs from the geometry fails."""
    text = expansions["bp000"].text.replace("<wheel_separation>0.400</wheel_separation>", "<wheel_separation>0.460</wheel_separation>")
    assert text != expansions["bp000"].text
    rep = gz.GazeboParity(text).run()
    assert any(f["parameter"] == "plugin.wheel_separation" for f in rep.failures)


def interface_mismatches(text, m):
    """Differences between the joints Gazebo commands (ros2_control command interfaces, DiffDrive wheels) and the joints MuJoCo
    actuates, and joints whose MuJoCo actuator kind (position or velocity) Gazebo does not offer."""
    from openamr_sim.urdf_model import URDF
    u = URDF(text)
    gazebo = {}
    for rc in u.ros2_control:
        for j in rc.findall("joint"):
            gazebo[j.get("name")] = {c.get("name") for c in j.findall("command_interface")}
    for g in u.gazebo:
        for p in g.iter("plugin"):
            if "diff-drive" in (p.get("filename") or ""):
                for tag in ("left_joint", "right_joint"):
                    gazebo[p.findtext(tag)] = {"velocity"}
    mujoco = {m.joint(m.actuator_trnid[a, 0]).name: m.actuator(a).name.rsplit("_", 1)[1] for a in range(m.nu)}
    out = [f"only Gazebo: {j}" for j in sorted(set(gazebo) - set(mujoco))]
    out += [f"only MuJoCo: {j}" for j in sorted(set(mujoco) - set(gazebo))]
    out += [f"{j}: MuJoCo {k}, Gazebo {sorted(gazebo[j])}" for j, k in sorted(mujoco.items()) if j in gazebo and k not in gazebo[j]]
    return out


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_control_interfaces_match_mujoco(expansions, models, name):
    """Same joints commanded, same kind of command: position for the arms, grippers and lift, velocity for the wheels."""
    assert not interface_mismatches(expansions[name].text, models[name])


def test_interface_mismatch_is_detected(expansions, models):
    text = expansions["bp000"].text
    lift = text.index('<joint name="lift_joint">', text.index("<ros2_control"))
    mutated = text[:lift] + text[lift:].replace('<command_interface name="position"/>', '<command_interface name="velocity"/>', 1)
    assert mutated != text
    assert any(s.startswith("lift_joint") for s in interface_mismatches(mutated, models["bp000"]))
