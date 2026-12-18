# SPDX-License-Identifier: MIT
"""The physics scene and the expansion stamp of the Isaac Sim USD. Needs only pxr: it runs inside Isaac Sim
(tools/isaac_generate_usd.py) and in the tests with usd-core, so it does not import the rest of openamr_sim.

Isaac Sim 5.x's URDF importer writes the robot as an asset and puts no UsdPhysics.Scene on the stage, even with
create_physics_scene set (upperbody-sw #180). A physics scene belongs to the simulation stage, so it is defined here from the
job, and the import does not depend on that importer setting. A stage with more than one scene is an error, not a choice.
"""
import math

STAMP_KEY = "openamrobot_expansion_sha256"
SCENE_PATH = "/physicsScene"


def ensure_physics_scene(stage, physics):
    """Return the one physics scene of the stage, defined at SCENE_PATH if the stage has none, with the job's physics rate and
    gravity. Raises if the stage has more than one. Uses the attribute names of PhysxSceneAPI without PhysxSchema, which
    usd-core does not ship; in Isaac Sim the result is the same as PhysxSchema.PhysxSceneAPI.Apply."""
    from pxr import Gf, Sdf, UsdPhysics

    scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if len(scenes) > 1:
        raise RuntimeError(f"expected at most one physics scene, found {len(scenes)}: {[str(p.GetPath()) for p in scenes]}")
    created = not scenes
    prim = UsdPhysics.Scene.Define(stage, SCENE_PATH).GetPrim() if created else scenes[0]
    scene = UsdPhysics.Scene(prim)
    g = [float(x) for x in physics["gravity"]]
    magnitude = math.sqrt(sum(x * x for x in g))
    if magnitude == 0.0:
        raise RuntimeError("the job's gravity is zero")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(*(x / magnitude for x in g)))
    scene.CreateGravityMagnitudeAttr(magnitude)
    prim.AddAppliedSchema("PhysxSceneAPI")  # idempotent; usd-core stores it although it does not know the schema
    prim.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(int(physics["time_steps_per_second"]))
    return prim, created


def stamp(stage, expansion_sha256, generated_by):
    """Name the expansion in the root layer, so check_usd can refuse a USD of another expansion or the importer's raw output."""
    stage.GetRootLayer().customLayerData = {STAMP_KEY: expansion_sha256, "generated_by": generated_by}
