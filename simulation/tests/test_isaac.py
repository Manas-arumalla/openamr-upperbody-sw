# SPDX-License-Identifier: MIT
"""Isaac Sim: the import job from the pinned expansion (no GPU), and the USD checker on a small known USD.

The USD of the combined model needs Isaac Sim on a GPU. Without it the check is BLOCKED (exit 3), which is not a pass.
"""
import importlib.util
import json
import math
import pathlib
import subprocess
import sys

import pytest

from openamr_sim import isaac, usd_scene

TOOLS = pathlib.Path(__file__).resolve().parents[1] / "tools"


@pytest.fixture(scope="module")
def job(expansions, tmp_path_factory):
    out = tmp_path_factory.mktemp("isaac")
    return out, isaac.build_job(expansions["bp000"], out)


def test_job_settings(job, overrides):
    out, j = job
    assert j["isaac_sim_version"] == "5.1.0" and j["container_image"].endswith(":5.1.0")
    imp = j["importer"]
    assert imp["merge_fixed_joints"] is False and imp["fix_base"] is False and imp["import_inertia_tensor"] is True
    assert imp["self_collision"] is False and imp["parse_mimic"] is True
    assert j["physics"]["time_steps_per_second"] == 1500


def test_job_urdf_is_the_expansion_with_absolute_mesh_paths(job, expansions):
    out, j = job
    text = (out / j["urdf"]).read_text()
    assert "package://" not in text
    import re
    normalised = re.sub(r'filename="[^"]*?/(meshes|assets)/', r'filename="X/\1/', text)
    reference = re.sub(r'filename="package://[^"]*?/(meshes|assets)/', r'filename="X/\1/', expansions["bp000"].text)
    assert normalised == reference
    for f in re.findall(r'<mesh filename="([^"]+)"', text):
        assert pathlib.Path(f).is_file(), f


def test_job_drives_in_usd_units(job, overrides):
    out, j = job
    d = j["drives"]["openarm_left_joint1"]
    kp = overrides["actuators"]["arm_position_gains"]["per_joint"]["joint1"]["kp"]
    assert d["type"] == "angular" and d["mode"] == "position"
    assert d["stiffness"] == pytest.approx(kp * math.pi / 180, rel=1e-12)  # USD angular drives are per degree
    assert d["max_force"] == 40.0
    assert j["drives"]["lift_joint"]["type"] == "linear"
    assert j["drives"]["left_wheel_joint"]["mode"] == "velocity" and j["drives"]["left_wheel_joint"]["stiffness"] == 0.0
    assert len(j["drives"]) == 19 and len(j["armature"]) == 18


def test_without_usd_the_check_is_blocked(job, platform_sw, openarm_description):
    out, j = job
    run = subprocess.run([sys.executable, str(TOOLS / "check_usd.py"), "--job", str(out / "isaac_job.json"),
                          "--platform-sw", str(platform_sw), "--openarm-description", str(openarm_description)],
                         capture_output=True, text=True)
    assert run.returncode == 3, run.stderr
    assert "BLOCKED" in run.stderr


# ------------------------------------------------------------------------------------------------ checker self-test
MINI = """<robot name="mini">
  <link name="base"><inertial><origin xyz="0 0 0.1"/><mass value="2.0"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.04"/></inertial></link>
  <link name="arm"><inertial><origin xyz="0.1 0 0"/><mass value="0.5"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.003"/></inertial></link>
  <link name="fa"><inertial><mass value="0.1"/><inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/></inertial></link>
  <link name="fb"><inertial><mass value="0.1"/><inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/></inertial></link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="0 0 0.5"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
  <joint name="f1" type="revolute"><parent link="arm"/><child link="fa"/><origin xyz="0.2 0 0"/><axis xyz="1 0 0"/><limit lower="0" upper="0.7" effort="2" velocity="1"/></joint>
  <joint name="f2" type="revolute"><parent link="arm"/><child link="fb"/><origin xyz="0.2 0.05 0"/><axis xyz="1 0 0"/><limit lower="0" upper="0.7" effort="2" velocity="1"/><mimic joint="f1" multiplier="1" offset="0"/></joint>
</robot>"""

MINI_JOB = {"drives": {"j1": {"type": "angular", "stiffness": 70 * math.pi / 180, "damping": 2.75 * math.pi / 180, "max_force": 10.0},
                       "f1": {"type": "angular", "stiffness": 5 * math.pi / 180, "damping": 0.1 * math.pi / 180, "max_force": 2.0}},
            "armature": {"j1": 0.016, "f1": 0.002, "f2": 0.002},
            "mimic": {"f2": {"joint": "f1", "multiplier": 1.0, "offset": 0.0}},
            "physics": {"time_steps_per_second": 1500, "gravity": [0.0, 0.0, -9.81]},
            "expansion_sha256": "0" * 64}


def write_mini_usd(path, with_mimic=True, stiffness_scale=1.0, mass_scale=1.0, stamp="job", scene=True, duplicate=None,
                   limit_delta_deg=None):
    """duplicate: None; "untargeted" adds a second prim named base, as the importer's payload does for the root link,
    that no joint targets; "targeted" makes j1 target it instead of the real one; "both" adds a joint that targets it
    while j1 still targets the real one.
    limit_delta_deg: {joint: (lower, upper)} added to that joint's limits in degrees, as Isaac Sim 5.1 widens a mimic
    follower's limits (-9, +9 on the OpenArm finger_joint2)."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    stage = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(stage, "/mini")
    stage.SetDefaultPrim(root.GetPrim())
    if scene:
        s = UsdPhysics.Scene.Define(stage, "/physicsScene")
        s.GetPrim().CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.Int).Set(1500)
    if stamp is not None:
        stage.GetRootLayer().customLayerData = {usd_scene.STAMP_KEY: MINI_JOB["expansion_sha256"] if stamp == "job" else stamp}
    poses = {"base": (0, 0, 0), "arm": (0, 0, 0.5), "fa": (0.2, 0, 0.5), "fb": (0.2, 0.05, 0.5)}
    masses = {"base": (2.0, (0, 0, 0.1), (0.02, 0.03, 0.04)), "arm": (0.5, (0.1, 0, 0), (0.001, 0.002, 0.003)),
              "fa": (0.1, (0, 0, 0), (1e-5, 1e-5, 1e-5)), "fb": (0.1, (0, 0, 0), (1e-5, 1e-5, 1e-5))}
    for name, xyz in poses.items():
        x = UsdGeom.Xform.Define(stage, f"/mini/{name}")
        x.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
        m = UsdPhysics.MassAPI.Apply(x.GetPrim())
        mass, com, diag = masses[name]
        m.CreateMassAttr(mass * mass_scale)
        m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*diag))
        m.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
    for name, parent, child, lo, hi in (("j1", "base", "arm", -1, 1), ("f1", "arm", "fa", 0, 0.7), ("f2", "arm", "fb", 0, 0.7)):
        j = UsdPhysics.RevoluteJoint.Define(stage, f"/mini/joints/{name}")
        j.CreateBody0Rel().SetTargets([f"/mini/{parent}"])
        j.CreateBody1Rel().SetTargets([f"/mini/{child}"])
        dlo, dhi = (limit_delta_deg or {}).get(name, (0.0, 0.0))
        j.CreateLowerLimitAttr(math.degrees(lo) + dlo)
        j.CreateUpperLimitAttr(math.degrees(hi) + dhi)
        j.GetPrim().CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(MINI_JOB["armature"][name])
        if name in MINI_JOB["drives"]:
            spec = MINI_JOB["drives"][name]
            dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
            dr.CreateStiffnessAttr(spec["stiffness"] * stiffness_scale)
            dr.CreateDampingAttr(spec["damping"])
            dr.CreateMaxForceAttr(spec["max_force"])
        if name == "f2" and with_mimic:
            p = j.GetPrim()
            p.AddAppliedSchema("PhysxMimicJointAPI:rotX")
            p.CreateRelationship("physxMimicJoint:rotX:referenceJoint").SetTargets(["/mini/joints/f1"])
            p.CreateAttribute("physxMimicJoint:rotX:gearing", Sdf.ValueTypeNames.Float).Set(-1.0)
            p.CreateAttribute("physxMimicJoint:rotX:offset", Sdf.ValueTypeNames.Float).Set(0.0)
    if duplicate is not None:
        UsdGeom.Xform.Define(stage, "/mini/base/base")
        if duplicate == "targeted":
            UsdPhysics.Joint(stage.GetPrimAtPath("/mini/joints/j1")).GetBody0Rel().SetTargets(["/mini/base/base"])
        elif duplicate == "both":
            extra = UsdPhysics.FixedJoint.Define(stage, "/mini/joints/extra")
            extra.CreateBody0Rel().SetTargets(["/mini/base/base"])
            extra.CreateBody1Rel().SetTargets(["/mini/base"])
    stage.GetRootLayer().Save()
    return path


def test_usd_checker_passes_a_correct_usd(tmp_path):
    rep = isaac.check_usd(write_mini_usd(tmp_path / "ok.usda"), MINI, MINI_JOB)
    assert rep.checks > 30
    assert not rep.failures, rep.failures


@pytest.mark.parametrize("kwargs,parameter", [({"with_mimic": False}, "usd.mimic_api"),
                                              ({"stiffness_scale": 1.01}, "usd.drive_stiffness"),
                                              ({"mass_scale": 1.001}, "usd.mass"),
                                              ({"stamp": None}, "usd.expansion_stamp"),
                                              ({"stamp": "1" * 64}, "usd.expansion_stamp"),
                                              ({"scene": False}, "usd.physics_scene")])
def test_usd_checker_finds_errors(tmp_path, kwargs, parameter):
    rep = isaac.check_usd(write_mini_usd(tmp_path / "bad.usda", **kwargs), MINI, MINI_JOB)
    assert any(f["parameter"] == parameter for f in rep.failures), rep.failures


def test_a_duplicate_link_prim_is_resolved_by_the_joints_that_target_it(tmp_path):
    rep = isaac.check_usd(write_mini_usd(tmp_path / "dup.usda", duplicate="untargeted"), MINI, MINI_JOB)
    assert not rep.failures, rep.failures
    assert rep.checks == isaac.check_usd(write_mini_usd(tmp_path / "ok.usda"), MINI, MINI_JOB).checks


@pytest.mark.parametrize("duplicate,parameters", [
    # j1 targets the empty duplicate: the link resolves to it, and its missing mass fails.
    ("targeted", {"usd.mass"}),
    # Both prims are targeted: no single prim is the link.
    ("both", {"usd.link"}),
])
def test_a_duplicate_link_prim_is_not_hidden(tmp_path, duplicate, parameters):
    rep = isaac.check_usd(write_mini_usd(tmp_path / "dup.usda", duplicate=duplicate), MINI, MINI_JOB)
    failed = {f["parameter"] for f in rep.failures}
    assert parameters <= failed, rep.failures


def test_a_widened_mimic_follower_is_a_declared_difference(tmp_path):
    ok = isaac.check_usd(write_mini_usd(tmp_path / "ok.usda"), MINI, MINI_JOB)
    assert not ok.declared
    rep = isaac.check_usd(write_mini_usd(tmp_path / "wide.usda", limit_delta_deg={"f2": (-9.0, 9.0)}), MINI, MINI_JOB)
    assert not rep.failures, rep.failures
    assert rep.checks == ok.checks
    [d] = rep.declared
    assert d["parameter"] == "usd.joint_limit_mimic_follower" and d["where"] == "f2"
    assert d["error"] == pytest.approx(9.0, abs=1e-4)
    assert rep.summary()["declared"] == rep.declared
    assert "declared" not in ok.summary()


def test_the_parity_report_prints_a_declared_difference(tmp_path):
    spec = importlib.util.spec_from_file_location("parity_report", TOOLS / "parity_report.py")
    parity_report = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(parity_report)
    wide = isaac.check_usd(write_mini_usd(tmp_path / "wide.usda", limit_delta_deg={"f2": (-9.0, 9.0)}), MINI, MINI_JOB)
    text = parity_report.render({"mini": {"isaac": wide.summary()}})
    assert "Declared differences" in text and "usd.joint_limit_mimic_follower f2" in text and "difference 9" in text
    ok = isaac.check_usd(write_mini_usd(tmp_path / "ok.usda"), MINI, MINI_JOB)
    assert "Declared differences" not in parity_report.render({"mini": {"isaac": ok.summary()}})


@pytest.mark.parametrize("delta,parameter", [
    ({"f2": (1.0, 9.0)}, "usd.joint_limit_mimic_follower"),   # follower narrower at the lower end
    ({"f2": (-9.0, -1.0)}, "usd.joint_limit_mimic_follower"),  # follower narrower at the upper end
    ({"f1": (-9.0, 9.0)}, "usd.joint_limit"),                  # a leader stays exact
    ({"j1": (-9.0, 9.0)}, "usd.joint_limit"),                  # so does a joint outside any mimic
])
def test_mimic_limits_that_are_not_declared_still_fail(tmp_path, delta, parameter):
    rep = isaac.check_usd(write_mini_usd(tmp_path / "bad.usda", limit_delta_deg=delta), MINI, MINI_JOB)
    assert any(f["parameter"] == parameter for f in rep.failures), rep.failures
    assert not rep.declared


def test_the_importers_raw_output_fails_the_check(tmp_path):
    """The file the importer leaves when the script stops (#181): no physics scene, no stamp. It must never pass."""
    rep = isaac.check_usd(write_mini_usd(tmp_path / "raw.usda", stamp=None, scene=False), MINI, MINI_JOB)
    assert {"usd.expansion_stamp", "usd.physics_scene"} <= {f["parameter"] for f in rep.failures}, rep.failures


def _stage_with_scenes(n):
    from pxr import Usd, UsdPhysics
    stage = Usd.Stage.CreateInMemory()
    for i in range(n):
        UsdPhysics.Scene.Define(stage, f"/scene{i}")
    return stage


def test_physics_scene_defined_when_the_importer_wrote_none():
    """Isaac Sim 5.1's importer writes no scene (#180): the script defines one from the job."""
    from pxr import UsdPhysics
    stage = _stage_with_scenes(0)
    prim, created = usd_scene.ensure_physics_scene(stage, MINI_JOB["physics"])
    assert created and str(prim.GetPath()) == usd_scene.SCENE_PATH
    assert [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)] == [prim]
    assert prim.GetAttribute("physxScene:timeStepsPerSecond").Get() == 1500
    assert "PhysxSceneAPI" in prim.GetMetadata("apiSchemas").GetAddedOrExplicitItems()
    scene = UsdPhysics.Scene(prim)
    assert scene.GetGravityMagnitudeAttr().Get() == pytest.approx(9.81)
    assert tuple(scene.GetGravityDirectionAttr().Get()) == pytest.approx((0.0, 0.0, -1.0))


def test_physics_scene_reused_when_present_and_refused_when_two():
    stage = _stage_with_scenes(1)  # keep the stage: its prims expire with it
    prim, created = usd_scene.ensure_physics_scene(stage, MINI_JOB["physics"])
    assert not created and str(prim.GetPath()) == "/scene0"
    assert prim.GetAttribute("physxScene:timeStepsPerSecond").Get() == 1500
    with pytest.raises(RuntimeError, match="at most one physics scene, found 2"):
        usd_scene.ensure_physics_scene(_stage_with_scenes(2), MINI_JOB["physics"])


FAKE_ISAAC = {  # stand-ins for the Isaac Sim modules: SimulationApp.close() ends the process with 0, as seen in #181, and so does
    # Kit's shutdown after an uncaught exception (the read-only job folder of the exact-candidate run, #181)
    "isaacsim/__init__.py": ("import atexit, os\nclass SimulationApp:\n    def __init__(self, cfg): atexit.register(os._exit, 0)\n"
                             "    def close(self): os._exit(0)\n"),
    "omni/__init__.py": "",
    "omni/kit/__init__.py": "",
    "omni/kit/app.py": "def get_app():\n    raise RuntimeError('stand-in: no Isaac Sim here')\n",
    "omni/kit/commands.py": "",
}


def _fake_isaac(tmp_path):
    root = tmp_path / "fake_isaac"
    for rel, text in FAKE_ISAAC.items():
        (root / rel).parent.mkdir(parents=True, exist_ok=True)
        (root / rel).write_text(text)
    return root


def test_a_failed_import_exits_nonzero_although_close_exits_zero(tmp_path):
    """#181: every failure of the first GPU run exited 0. With an Isaac stand-in that fails the import, the script must exit 1
    and log the failure. The control shows the stand-in's close() does end the process with 0, so the test would see a regression."""
    fake = _fake_isaac(tmp_path)
    env = {"PYTHONPATH": str(fake), "PATH": "/usr/bin:/bin"}
    control = subprocess.run([sys.executable, "-c", "import isaacsim, sys; isaacsim.SimulationApp({}).close(); sys.exit(5)"],
                             env=env, capture_output=True, text=True)
    assert control.returncode == 0, control.stderr
    job_dir = tmp_path / "job"
    job_dir.mkdir()
    (job_dir / "isaac_job.json").write_text(json.dumps({"expansion_sha256": "0" * 64}))
    run = subprocess.run([sys.executable, str(TOOLS / "isaac_generate_usd.py"), "--job", str(job_dir / "isaac_job.json")],
                         env=env, capture_output=True, text=True)
    log = json.loads((job_dir / "isaac_import_log.json").read_text())
    assert log["result"].startswith("FAIL"), log
    assert run.returncode == 1, (run.returncode, run.stdout, run.stderr)


def _run_generate(tmp_path, job, log_blocked=False):
    fake = _fake_isaac(tmp_path)
    env = {"PYTHONPATH": str(fake), "PATH": "/usr/bin:/bin"}
    job_dir = tmp_path / "job"
    job_dir.mkdir()
    (job_dir / "isaac_job.json").write_text(json.dumps(job))
    if log_blocked:  # the log write raises, as in a read-only job folder, also for root
        (job_dir / "isaac_import_log.json").mkdir()
    run = subprocess.run([sys.executable, str(TOOLS / "isaac_generate_usd.py"), "--job", str(job_dir / "isaac_job.json")],
                         env=env, capture_output=True, text=True)
    return run, job_dir


def test_the_stand_in_exits_zero_after_an_uncaught_exception(tmp_path):
    """Control for the two tests below: like Kit, the stand-in turns an uncaught exception into exit 0."""
    env = {"PYTHONPATH": str(_fake_isaac(tmp_path)), "PATH": "/usr/bin:/bin"}
    run = subprocess.run([sys.executable, "-c", "import isaacsim; isaacsim.SimulationApp({}); raise RuntimeError('x')"],
                         env=env, capture_output=True, text=True)
    assert run.returncode == 0 and "RuntimeError" in run.stderr, (run.returncode, run.stderr)


def test_a_failed_import_exits_nonzero_when_the_log_cannot_be_written(tmp_path):
    """#181, exact-candidate run: with a read-only job folder the log write raised before the exit and Kit exited 0."""
    run, job_dir = _run_generate(tmp_path, {"expansion_sha256": "0" * 64}, log_blocked=True)
    assert (job_dir / "isaac_import_log.json").is_dir()
    assert run.returncode == 1, (run.returncode, run.stdout, run.stderr)
    assert "isaac_import_log.json not written" in run.stderr and "FAIL" in run.stderr, run.stderr


def test_any_uncaught_error_after_the_app_starts_exits_nonzero(tmp_path):
    """A job without expansion_sha256 fails before the import's own error handling; that too must not exit 0."""
    run, _ = _run_generate(tmp_path, {})
    assert run.returncode == 1, (run.returncode, run.stdout, run.stderr)
    assert "KeyError" in run.stderr, run.stderr
