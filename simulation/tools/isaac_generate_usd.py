# SPDX-License-Identifier: MIT
"""Generate the Isaac Sim USD of the combined model from an import job. Runs INSIDE Isaac Sim (its python.sh), on a GPU machine.

The job comes from simulation/tools/generate.py --isaac (no GPU needed): the URDF of the pinned expansion with absolute mesh paths,
and isaac_job.json with the importer settings and drive values of engine_overrides.yaml.

  # on a GPU machine, from the repository root, with the job in build/sim/bp000/isaac (see docs/simulators.md)
  chmod a+rwx build/sim/bp000/isaac   # the image runs as uid 1234
  docker run --rm --gpus all -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -v "$PWD":"$PWD" -w "$PWD" --entrypoint /isaac-sim/python.sh \
      nvcr.io/nvidia/isaac-sim:5.1.0 simulation/tools/isaac_generate_usd.py --job build/sim/bp000/isaac/isaac_job.json

The repository is mounted at its own path: the URDF names the meshes by absolute path (#180).
Writes the USD next to the job and isaac_import_log.json, and exits 1 unless the result is "written" and the log is written (#181).
The USD is a build product: never commit it and never edit it.
Then run simulation/tools/check_usd.py on it (no GPU needed).
"""
import argparse
import json
import os
import pathlib
import sys
import traceback

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from openamr_sim import usd_scene  # noqa: E402  (pxr only)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--job", required=True)
    opts = parser.parse_args()
    job_path = pathlib.Path(opts.job).resolve()
    job = json.loads(job_path.read_text())
    out = job_path.parent

    from isaacsim import SimulationApp  # noqa: E402  (only inside Isaac Sim)

    app = SimulationApp({"headless": True})
    log = {"job": str(job_path), "expansion_sha256": job["expansion_sha256"], "settings": {}, "missing_settings": []}
    try:
        import omni.kit.app
        import omni.kit.commands
        from pxr import PhysxSchema, Usd, UsdPhysics

        version = omni.kit.app.get_app().get_build_version()
        log["isaac_sim_build"] = version
        if not version.startswith(job["isaac_sim_version"]):
            log["version_warning"] = f"job pins {job['isaac_sim_version']}, running {version}"
        from isaacsim.asset.importer.urdf import _urdf

        status, config = omni.kit.commands.execute("URDFCreateImportConfig")
        for key, value in job["importer"].items():
            if key in ("note", "default_drive_type"):
                continue
            if hasattr(config, key):
                setattr(config, key, value)
                log["settings"][key] = value
            else:
                log["missing_settings"].append(key)
        drive_types = {"position": _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION,
                       "velocity": _urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY}
        config.default_drive_type = drive_types[job["importer"]["default_drive_type"]]
        required = {"merge_fixed_joints", "fix_base", "import_inertia_tensor", "self_collision", "parse_mimic"}
        if required & set(log["missing_settings"]):
            raise RuntimeError(f"importer has no setting {sorted(required & set(log['missing_settings']))}; this Isaac Sim is not the pinned one")
        usd_path = out / job["usd"]
        status, prim_path = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=str(out / job["urdf"]),
                                                      import_config=config, dest_path=str(usd_path), get_articulation_root=True)
        if not status:
            raise RuntimeError("URDFParseAndImportFile failed")
        log["articulation_root"] = str(prim_path)
        # Drives, armature and the physics scene: written into the root layer of the imported USD, from the job only.
        stage = Usd.Stage.Open(str(usd_path))
        joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
        for name, spec in job["drives"].items():
            prim = joints[name]
            drive = UsdPhysics.DriveAPI.Apply(prim, spec["type"])
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(spec["stiffness"])
            drive.CreateDampingAttr(spec["damping"])
            if spec["max_force"] is not None:
                drive.CreateMaxForceAttr(spec["max_force"])
        for name, value in job["armature"].items():
            api = PhysxSchema.PhysxJointAPI.Apply(joints[name])
            api.CreateArmatureAttr(value)
        # Isaac Sim 5.x's importer writes no physics scene on the robot asset (#180): define it from the job if there is none.
        scene, created = usd_scene.ensure_physics_scene(stage, job["physics"])
        log["physics_scene"] = {"path": str(scene.GetPath()), "defined_by_this_script": created}
        usd_scene.stamp(stage, job["expansion_sha256"], "simulation/tools/isaac_generate_usd.py")
        stage.Save()
        log["usd"] = str(usd_path)
        log["result"] = "written"
    except Exception as err:  # noqa: BLE001  (the log records any failure)
        log["result"] = f"FAIL: {err}"
    rc = 0 if log.get("result") == "written" else 1
    try:
        (out / "isaac_import_log.json").write_text(json.dumps(log, indent=1) + "\n")
    except OSError as err:
        # A job folder the container cannot write (#181): the run has no log, so it is not a result; say why on stderr.
        rc = 1
        print(f"isaac_generate_usd: isaac_import_log.json not written ({err}); result: {log.get('result')}", file=sys.stderr, flush=True)
    print(f"isaac_generate_usd: {log.get('result')}", flush=True)
    if rc:
        # SimulationApp.close() ended the process with exit 0 on every failure of the first GPU run (#181), so a failure leaves
        # before it. The USD, if any, is not a result; the log says why.
        os._exit(rc)
    app.close()
    return rc


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:  # noqa: BLE001  Kit's shutdown turns an uncaught exception into exit 0 (#181): leave with 1 first.
        traceback.print_exc()
        sys.stderr.flush()
        os._exit(1)
