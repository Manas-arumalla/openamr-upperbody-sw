# SPDX-License-Identifier: MIT
"""Isaac Sim representation: the import job, built from the same expansion as MuJoCo, and the USD parity check.

Three steps, two of which run anywhere:
  1. build_job (here, no GPU): the URDF for the importer (the pinned expansion with package:// mesh paths made absolute, nothing else
     changed) and isaac_job.json (importer settings, drives, armature, physics scene, mimic), all from engine_overrides.yaml.
  2. tools/isaac_generate_usd.py (inside Isaac Sim, needs a GPU): imports the URDF with isaacsim.asset.importer.urdf and the job's
     settings, applies the drives, writes the USD.
  3. check_usd (here, with usd-core): reads the USD and compares it with the expansion. Without a USD the result is BLOCKED.
"""
import json
import math
import pathlib
import re

import numpy as np

from . import usd_scene
from .mjcf import OVERRIDES, PROFILE, load_yaml, subtree_mass
from .parity import Report, rotation_angle, tolerances
from .urdf_model import URDF

USD_ANGULAR_PER_DEGREE = math.pi / 180.0


def _absolute_meshes(text, package_dirs):
    def repl(match):
        pkg, rel = match.group(1), match.group(2)
        return f'filename="{pathlib.Path(package_dirs[pkg]) / rel}"'
    return re.sub(r'filename="package://([^/]+)/([^"]+)"', repl, text)


def build_job(expansion, out_dir, overrides=OVERRIDES, profile=PROFILE):
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    ov = load_yaml(overrides)
    prof = load_yaml(profile)
    u = URDF(expansion.text)
    urdf_path = out_dir / f"openamrobot_{expansion.name}_isaac.urdf"
    urdf_path.write_text(_absolute_meshes(expansion.text, expansion.package_dirs))
    act = ov["actuators"]
    drives = {}
    for side in ("left", "right"):
        for k in range(1, 8):
            g = act["arm_position_gains"]["per_joint"][f"joint{k}"]
            drives[f"openarm_{side}_joint{k}"] = ("angular", "position", g["kp"], g["kd"])
        g = act["gripper_position_gains"]
        drives[f"openarm_{side}_finger_joint1"] = ("angular", "position", g["kp"], g["kd"])
    lift = u.joints["lift_joint"]
    m = subtree_mass(u, lift.child)
    par = act["lift_position_servo"]["parameters"]
    kp = m * 9.81 / par["sag"]["value"]
    drives["lift_joint"] = ("linear", "position", kp, 2 * par["zeta"]["value"] * math.sqrt(kp * m))
    M = u.total_mass()
    for jn in act["wheel_velocity_servo"]["applies_to"]:
        r = u.links[u.joints[jn].child].collisions[0].params["radius"]
        drives[jn] = ("angular", "velocity", 0.0, (M / 2) * r * r / act["wheel_velocity_servo"]["parameters"]["tau"]["value"])
    job_drives = {}
    for jn, (kind, mode, kp, kd) in drives.items():
        j = u.joints[jn]
        scale = USD_ANGULAR_PER_DEGREE if kind == "angular" else 1.0
        job_drives[jn] = {"type": kind, "mode": mode, "stiffness": kp * scale, "damping": kd * scale,
                          "max_force": j.effort if j.effort is not None else None, "si": {"kp": kp, "kd": kd}}
    armature = {jn: prof["joints"][jn]["armature"]["value"] for jn in prof["joints"]}
    mimic = {jn: u.joints[jn].mimic for jn in ov["mimic"]["joints"]}
    job = {
        "schema_version": 1,
        "configuration": expansion.name, "expansion_sha256": expansion.sha256, "lock_status": expansion.lock_status,
        "urdf": urdf_path.name, "usd": f"openamrobot_{expansion.name}.usd",
        "isaac_sim_version": ov["isaac"]["version"]["value"], "container_image": ov["isaac"]["container_image"],
        "importer": ov["isaac"]["importer"],
        "physics": {"time_steps_per_second": round(1.0 / ov["common"]["physics_step"]["value"]),
                    "gravity": ov["common"]["gravity"]["value"]},
        "drives": job_drives, "armature": armature, "mimic": mimic, "castors": ov["isaac"]["drives"]["castors"],
        "unsupported": [
            {"item": "joint friction", "handling": "PhysX joint friction is a unitless coefficient; URDF friction torque not applied"},
            {"item": "passive castors", "handling": "castor joints stay fixed as in the URDF"},
            {"item": "gazebo plugins and sensors", "handling": "not imported"},
            {"item": "collision meshes", "handling": "one convex hull per mesh (convex_decomp false)"},
            {"item": "wheel torque limit", "handling": "unknown; no maxForce on the wheel drives"},
        ],
    }
    (out_dir / "isaac_job.json").write_text(json.dumps(job, indent=1) + "\n")
    return job


# ---------------------------------------------------------------------------------------------------------------- USD check
def applied_schemas(prim):
    """Applied API schemas, including those whose plugin is not registered (usd-core does not register PhysxSchema)."""
    names = list(prim.GetAppliedSchemas())
    listop = prim.GetMetadata("apiSchemas")
    if listop is not None:
        for item in list(listop.GetAddedOrExplicitItems()) + list(listop.prependedItems) + list(listop.appendedItems):
            if item not in names:
                names.append(item)
    return names


def _find(stage, name, predicate):
    hits = [p for p in stage.Traverse() if p.GetName() == name and predicate(p)]
    return hits[0] if len(hits) == 1 else (None if not hits else hits)


def _joint_body_paths(stage):
    """Paths of every prim a joint's body0 or body1 targets."""
    from pxr import UsdPhysics
    paths = set()
    for p in stage.Traverse():
        if p.IsA(UsdPhysics.Joint):
            jo = UsdPhysics.Joint(p)
            paths.update(jo.GetBody0Rel().GetTargets())
            paths.update(jo.GetBody1Rel().GetTargets())
    return paths


def _find_link(stage, name, predicate, targeted):
    """A link's prim. When several prims carry the link's name (the importer's payload repeats the root link one level
    down), the link is the one that joints target, and that must be exactly one prim; otherwise all hits are returned
    and the check fails."""
    hits = _find(stage, name, predicate)
    if isinstance(hits, list):
        chosen = [p for p in hits if p.GetPath() in targeted]
        return chosen[0] if len(chosen) == 1 else hits
    return hits


def check_usd(usd_path, urdf_text, job):
    """Structural parity of the imported USD with the expansion. Returns a Report."""
    from pxr import Usd, UsdGeom, UsdPhysics

    tol = tolerances()
    r = Report()
    u = URDF(urdf_text)
    stage = Usd.Stage.Open(str(usd_path))
    is_body = lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI) or p.HasAPI(UsdPhysics.MassAPI) or p.IsA(UsdGeom.Xform)
    is_joint = lambda p: p.IsA(UsdPhysics.Joint)
    xcache = UsdGeom.XformCache(Usd.TimeCode.Default())
    poses = u.fk({})
    targeted = _joint_body_paths(stage)
    root = _find_link(stage, u.root_link, is_body, targeted)
    root_world = np.array(xcache.GetLocalToWorldTransform(root)).T if root is not None and not isinstance(root, list) else np.eye(4)
    link_paths = {}
    for name, link in u.links.items():
        prim = _find_link(stage, name, is_body, targeted)
        r.check("usd.link", name, prim is not None and not isinstance(prim, list), name, None if prim is None else str(prim))
        if prim is None or isinstance(prim, list):
            continue
        link_paths[name] = prim.GetPath()
        # Gf matrices are row-major with row vectors; the transpose is the usual column-vector form.
        M = np.linalg.inv(root_world) @ np.array(xcache.GetLocalToWorldTransform(prim)).T
        r.near("usd.frame_position", name, poses[name][:3, 3], M[:3, 3], 1e-5)
        Rm = M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0)
        err = rotation_angle(poses[name][:3, :3], Rm)
        r.check("usd.frame_rotation", name, err <= 1e-5, None, None, err)
        if link.inertial is not None:
            mass_api = UsdPhysics.MassAPI(prim)
            mass = mass_api.GetMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
            r.near("usd.mass", name, link.inertial.mass, mass if mass is not None else float("nan"), max(tol["mass"]["abs"], 1e-6 * link.inertial.mass))
            com = mass_api.GetCenterOfMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
            if com is not None:
                r.near("usd.com", name, link.inertial.origin[:3, 3], list(com), 1e-6)
            diag = mass_api.GetDiagonalInertiaAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
            axes = mass_api.GetPrincipalAxesAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
            if diag is not None and axes is not None:
                q = axes
                w, (x, y, z) = q.GetReal(), q.GetImaginary()
                Rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
                Igot = Rq @ np.diag(list(diag)) @ Rq.T
                R = link.inertial.origin[:3, :3]
                Iref = R @ link.inertial.inertia @ R.T
                rel = float(np.linalg.norm(Igot - Iref) / max(np.linalg.norm(Iref), 1e-300))
                r.check("usd.inertia", name, rel <= 1e-5, None, None, rel)
    kinds = {"revolute": UsdPhysics.RevoluteJoint, "continuous": UsdPhysics.RevoluteJoint, "prismatic": UsdPhysics.PrismaticJoint,
             "fixed": UsdPhysics.FixedJoint}
    for j in u.joints.values():
        prim = _find(stage, j.name, is_joint)
        r.check("usd.joint", j.name, prim is not None and not isinstance(prim, list), j.name, None if prim is None else str(prim))
        if prim is None or isinstance(prim, list):
            continue
        r.check("usd.joint_type", j.name, prim.IsA(kinds[j.type]), j.type, str(prim.GetTypeName()))
        jo = UsdPhysics.Joint(prim)
        # The bodies must be the very prims the link checks used, not just prims with the right names.
        b0 = [str(t) for t in jo.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in jo.GetBody1Rel().GetTargets()]
        want = [str(link_paths.get(j.parent, j.parent)), str(link_paths.get(j.child, j.child))]
        r.check("usd.joint_bodies", j.name, b0 == want[:1] and b1 == want[1:], want, [b0, b1])
        if j.type in ("revolute", "prismatic"):
            api = UsdPhysics.RevoluteJoint(prim) if j.type == "revolute" else UsdPhysics.PrismaticJoint(prim)
            scale = 180.0 / math.pi if j.type == "revolute" else 1.0
            lo, hi = api.GetLowerLimitAttr().Get(), api.GetUpperLimitAttr().Get()
            ref = [j.lower * scale, j.upper * scale]
            if j.name in job["mimic"]:
                # Declared difference (rc.2, decided on #183): Isaac Sim 5.1's importer widens a mimic follower's limits
                # (9 degrees at each end on the OpenArm finger_joint2). The leader's limits stay exact and bound the
                # follower through the mimic, so the follower's range must contain the URDF range; the widening is printed.
                widening = max(ref[0] - lo, hi - ref[1]) if lo is not None and hi is not None else float("nan")
                contains = lo is not None and hi is not None and lo <= ref[0] + 1e-4 * scale and hi >= ref[1] - 1e-4 * scale
                r.declare("usd.joint_limit_mimic_follower", j.name, contains, ref, [lo, hi],
                          widening if widening > 1e-4 * scale else 0.0,
                          f"mimic follower of {job['mimic'][j.name]['joint']}: USD range contains the URDF range; "
                          "declared difference for rc.2 (#183)")
            else:
                r.near("usd.joint_limit", j.name, ref, [lo, hi], 1e-4 * scale)
        if j.name in job["drives"]:
            spec = job["drives"][j.name]
            drive = UsdPhysics.DriveAPI(prim, spec["type"])
            ok = prim.HasAPI(UsdPhysics.DriveAPI, spec["type"])
            r.check("usd.drive_present", j.name, ok, spec["type"], ok)
            if ok:
                r.near("usd.drive_stiffness", j.name, spec["stiffness"], drive.GetStiffnessAttr().Get(), 1e-5 * max(1.0, spec["stiffness"]))
                r.near("usd.drive_damping", j.name, spec["damping"], drive.GetDampingAttr().Get(), 1e-5 * max(1.0, spec["damping"]))
                if spec["max_force"] is not None:
                    r.near("usd.drive_max_force", j.name, spec["max_force"], drive.GetMaxForceAttr().Get(), 1e-4)
        if j.name in job["armature"]:
            attr = prim.GetAttribute("physxJoint:armature")
            r.near("usd.armature", j.name, job["armature"][j.name], attr.Get() if attr and attr.HasValue() else float("nan"), 1e-6)
        if j.name in job["mimic"]:
            schemas = applied_schemas(prim)
            has = any("PhysxMimicJointAPI" in s for s in schemas)
            r.check("usd.mimic_api", j.name, has, "PhysxMimicJointAPI", schemas)
            if has:
                inst = [s.split(":", 1)[1] for s in schemas if s.startswith("PhysxMimicJointAPI:")]
                if inst:
                    ref = prim.GetRelationship(f"physxMimicJoint:{inst[0]}:referenceJoint").GetTargets()
                    r.check("usd.mimic_reference", j.name, [t.name for t in ref] == [job["mimic"][j.name]["joint"]],
                            job["mimic"][j.name]["joint"], [t.name for t in ref])
                    gearing = prim.GetAttribute(f"physxMimicJoint:{inst[0]}:gearing").Get()
                    r.near("usd.mimic_gearing", j.name, -job["mimic"][j.name]["multiplier"], gearing if gearing is not None else float("nan"), 1e-6)
    stamp = dict(stage.GetRootLayer().customLayerData or {}).get(usd_scene.STAMP_KEY)
    r.check("usd.expansion_stamp", "root layer", stamp == job["expansion_sha256"], job["expansion_sha256"], stamp)
    scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    r.check("usd.physics_scene", "scene", len(scenes) == 1, 1, len(scenes))
    if len(scenes) == 1:
        steps = scenes[0].GetAttribute("physxScene:timeStepsPerSecond").Get()
        r.check("usd.time_steps", "scene", steps == job["physics"]["time_steps_per_second"], job["physics"]["time_steps_per_second"], steps)
    return r
