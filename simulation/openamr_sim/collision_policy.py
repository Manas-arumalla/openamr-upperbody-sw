# SPDX-License-Identifier: MIT
"""Which robot collisions each simulator checks against each other: the collision policy, read from the model each one loads.

Plan r5 asks for one collision policy for all simulators. The one source is the SRDF's allowed collision matrix (#111 applies it in
MuJoCo). This module does not decide the policy; it reports what each backend's model does, so a difference shows in the parity report
as a declared difference instead of going unnoticed:
- Gazebo: the SDF sdformat makes of the expansion. A model collides with itself only with <self_collide> true (sdformat default false);
  per collision, <collide_bitmask> can only narrow that further. There is no per-pair list.
- MuJoCo: two robot geoms can touch when (contype_a & conaffinity_b) or (contype_b & conaffinity_a) is non-zero and their bodies are
  not an excluded pair. MuJoCo also never collides a body with its parent; that rule is the same with or without self collision.
- Isaac Sim: the import job's importer setting self_collision (the USD itself needs a GPU; check_usd.py).
"""
import itertools


def gazebo(sdf_text):
    from .gazebo_parity import load_sdf_model
    _, model = load_sdf_model(sdf_text)
    bitmasks = set()
    for i in range(model.link_count()):
        L = model.link_by_index(i)
        for k in range(L.collision_count()):
            surface = L.collision_by_index(k).surface()
            if surface is not None and surface.contact() is not None:
                bitmasks.add(int(surface.contact().collide_bitmask()))
    return {"self_collision": bool(model.self_collide()), "rule": "<self_collide> of the model (one switch, no per-pair list)",
            "collide_bitmasks": sorted(bitmasks)}


def mujoco_robot_pairs(m):
    """Robot body pairs (not parent and child) with at least one geom pair the contype/conaffinity filter lets through, and how many
    of those pairs the model excludes."""
    geoms = {}
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        if b != 0 and (m.geom_contype[g] or m.geom_conaffinity[g]):
            geoms.setdefault(b, []).append(g)
    excluded = {tuple(sorted((int(p >> 16), int(p & 0xFFFF)))) for p in m.exclude_signature}
    passing = set()
    for a, b in itertools.combinations(sorted(geoms), 2):
        if m.body_parentid[a] == b or m.body_parentid[b] == a:
            continue
        if any((m.geom_contype[x] & m.geom_conaffinity[y]) or (m.geom_contype[y] & m.geom_conaffinity[x])
               for x in geoms[a] for y in geoms[b]):
            passing.add((a, b))
    return passing, passing & excluded


def mujoco(m):
    passing, excluded = mujoco_robot_pairs(m)
    return {"self_collision": len(passing - excluded) > 0, "rule": "contype/conaffinity filter, then <exclude> body pairs",
            "body_pairs_through_filter": len(passing), "excluded_pairs": len(excluded), "model_excludes": int(m.nexclude)}


def isaac(job):
    return {"self_collision": bool(job["importer"].get("self_collision", False)), "rule": "importer self_collision of the import job"}
