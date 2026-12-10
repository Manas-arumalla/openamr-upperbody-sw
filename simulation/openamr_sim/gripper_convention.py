# SPDX-License-Identifier: MIT
"""The gripper convention in the model each simulator loads, tied to where the fingers are.

Plan r5 lists the gripper convention among the parity items (RC2-D06/D07). The convention (ADR-009 point 5, upperbody test M05): closed
is 0 on both hands, open is each hand's own far limit (+0.7854 rad left, -0.7854 rad right), and finger_joint2 follows finger_joint1.
M05 ties the names to the geometry of the expanded URDF: the fingertips meet at closed and are far apart at open. Here the same
measurement is made on the compiled MuJoCo model and on the SDF sdformat makes for Gazebo, and compared with the URDF.

The gap of a hand: the smallest distance between the distal thirds of its two finger collision meshes, in the hand frame
(openarm_{side}_ee_base_link), where the fingers point along -z. The distal third is cut at one third of the z extent from the tip,
not at one third of the vertex count as M05 does: MuJoCo drops repeated STL vertices for some meshes, which moves a count-based cut
but not an extent-based one. The minimum is exact (nearest neighbour over all vertices), not subsampled.

Isaac: the USD is needed (GPU). The import job carries the URDF limits and the mimic unchanged (test_sw09_mimic.py); the geometry
check on the USD is BLOCKED like the rest of check_usd.py.
"""
import pathlib

import numpy as np

from .urdf_model import axis_angle_matrix

SIDES = ("left", "right")
CLOSED = 0.0


def leader(side):
    return f"openarm_{side}_finger_joint1"


def follower(side):
    return f"openarm_{side}_finger_joint2"


def hand(side):
    return f"openarm_{side}_ee_base_link"


def ends(lower, upper):
    """(closed, open) of a finger range: closed is the end nearer zero, open is the far end."""
    return (lower, upper) if abs(lower) < abs(upper) else (upper, lower)


def convention_problems(ranges, tolerance):
    """Messages for each way finger_joint1 ranges {side: (lower, upper)} break the convention; empty when they keep it."""
    problems, opened = [], {}
    for side in SIDES:
        closed, opened[side] = ends(*ranges[side])
        if abs(closed - CLOSED) > tolerance:
            problems.append(f"{side}: the near end of {list(ranges[side])} is {closed:+.4f}, not {CLOSED:+.4f}")
    if opened["left"] * opened["right"] >= 0:
        problems.append(f"open ends {opened['left']:+.4f} (left) and {opened['right']:+.4f} (right) do not have opposite signs")
    return problems


def mesh_vertices(uri, scale, package_dirs):
    """Vertices (N, 3) of a package://, model:// (sdformat writes package:// as model://) or absolute mesh, scaled, in the geometry
    frame."""
    import trimesh
    if uri.startswith(("package://", "model://")):
        pkg, rel = uri.split("://", 1)[1].split("/", 1)
        path = pathlib.Path(package_dirs[pkg]) / rel
    else:
        path = pathlib.Path(uri.removeprefix("file://"))
    mesh = trimesh.load(path, force="mesh", process=False)
    return np.asarray(mesh.vertices, float) * np.asarray(scale, float)


def gap(fingers):
    """Smallest distance (m) between the distal thirds of two point sets (N, 3) in the hand frame, fingers along -z."""
    from scipy.spatial import cKDTree
    tips = []
    for p in fingers:
        z0, z1 = p[:, 2].min(), p[:, 2].max()
        tips.append(p[p[:, 2] <= z0 + (z1 - z0) / 3.0])
    return float(cKDTree(tips[1]).query(tips[0])[0].min())


def _apply(T, points):
    return points @ T[:3, :3].T + T[:3, 3]


class UrdfHands:
    """The reference: the expanded URDF, its own kinematics."""

    def __init__(self, u, package_dirs):
        self.u, self.package_dirs = u, package_dirs

    def ranges(self):
        return {s: (self.u.joints[leader(s)].lower, self.u.joints[leader(s)].upper) for s in SIDES}

    def finger_points(self, side, q):
        poses = self.u.fk({leader(side): q})
        H = np.linalg.inv(poses[hand(side)])
        out = []
        for jn in (leader(side), follower(side)):
            link = self.u.joints[jn].child
            pts = [_apply(H @ poses[link] @ g.origin, mesh_vertices(g.params["filename"], g.params["scale"], self.package_dirs))
                   for g in self.u.links[link].collisions if g.kind == "mesh"]
            assert pts, f"{link}: no collision mesh"
            out.append(np.vstack(pts))
        return out


class MujocoHands:
    """The compiled MuJoCo model: its joint ranges, actuator control ranges, mimic equality and collision mesh vertices."""

    def __init__(self, mujoco, m):
        self.mj, self.m, self.d = mujoco, m, mujoco.MjData(m)

    def ranges(self):
        return {s: tuple(float(v) for v in self.m.jnt_range[self.m.joint(leader(s)).id]) for s in SIDES}

    def limited(self):
        return {s: bool(self.m.jnt_limited[self.m.joint(leader(s)).id]) for s in SIDES}

    def control_ranges(self):
        a = {s: self.m.actuator(f"{leader(s)}_position").id for s in SIDES}
        return {s: tuple(float(v) for v in self.m.actuator_ctrlrange[a[s]]) for s in SIDES}

    def follow(self, side, q):
        """finger_joint2 for finger_joint1 = q, from the equality the model enforces (obj1 = c0 + c1 obj2)."""
        e = self.m.equality(f"{follower(side)}_mimic").id
        assert self.m.joint(self.m.eq_obj1id[e]).name == follower(side) and self.m.joint(self.m.eq_obj2id[e]).name == leader(side)
        c = self.m.eq_data[e]
        return float(c[0] + c[1] * q + c[2] * q ** 2 + c[3] * q ** 3 + c[4] * q ** 4)

    def points_now(self, side, d):
        """Vertices of the finger's URDF collision mesh (geoms `<link>__collision_<i>`) in the hand frame for the state in d (after
        kinematics). Selected by name, not by contact bits: a model may keep the URDF mesh as a non-colliding reference geom and collide
        with other geometry (finger pieces, option A of #111). The comparison stays like for like with the URDF and the SDF."""
        m = self.m
        hb = m.body(hand(side)).id
        HR, Hp = d.xmat[hb].reshape(3, 3), d.xpos[hb]
        out = []
        for jn in (leader(side), follower(side)):
            body = m.jnt_bodyid[m.joint(jn).id]
            pts = []
            for g in range(m.ngeom):
                if m.geom_bodyid[g] != body or not (m.geom(g).name or "").startswith(f"{m.body(body).name}__collision_"):
                    continue
                assert m.geom_type[g] == self.mj.mjtGeom.mjGEOM_MESH, m.geom(g).name
                k = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]].astype(float)
                world = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
                pts.append((world - Hp) @ HR)
            assert pts, f"{m.body(body).name}: no URDF collision geom"
            out.append(np.vstack(pts))
        return out

    def finger_points(self, side, q):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qpos[m.jnt_qposadr[m.joint(leader(side)).id]] = q
        d.qpos[m.jnt_qposadr[m.joint(follower(side)).id]] = self.follow(side, q)
        self.mj.mj_kinematics(m, d)
        return self.points_now(side, d)


class GazeboHands:
    """The SDF sdformat makes of the expansion (what gz-sim loads): joint ranges, mimic, joint frames and collision meshes."""

    def __init__(self, sdf_text, package_dirs):
        from .gazebo_parity import load_sdf_model
        self.root, self.model = load_sdf_model(sdf_text)
        self.package_dirs = package_dirs

    def _world(self, semantic_pose):
        from .gazebo_parity import pose_matrix
        return pose_matrix(semantic_pose.resolve("__model__"))

    def ranges(self):
        return {s: (self.model.joint_by_name(leader(s)).axis(0).lower(), self.model.joint_by_name(leader(s)).axis(0).upper())
                for s in SIDES}

    def follow(self, side, q):
        mimic = self.model.joint_by_name(follower(side)).axis(0).mimic()
        assert mimic is not None and mimic.joint() == leader(side), f"{follower(side)}: no mimic of {leader(side)}"
        return mimic.multiplier() * q + mimic.offset()

    def _axis(self, J, T):
        from .gazebo_parity import vec
        a = J.axis(0)
        xyz = vec(a.xyz())
        expressed = a.xyz_expressed_in()
        if expressed in ("", None):
            return T[:3, :3] @ xyz
        assert expressed == "__model__", expressed
        return xyz

    def finger_points(self, side, q):
        from .gazebo_parity import vec
        H = np.linalg.inv(self._world(self.model.link_by_name(hand(side)).semantic_pose()))
        out = []
        for jn, angle in ((leader(side), q), (follower(side), self.follow(side, q))):
            J = self.model.joint_by_name(jn)
            assert J.parent_name() == hand(side), (jn, J.parent_name())
            TJ = self._world(J.semantic_pose())
            R = axis_angle_matrix(self._axis(J, TJ), angle)
            L = self.model.link_by_name(J.child_name())
            pts = []
            for i in range(L.collision_count()):
                c = L.collision_by_index(i)
                ms = c.geometry().mesh_shape()
                assert ms is not None, c.name()
                p = _apply(self._world(c.semantic_pose()), mesh_vertices(ms.uri(), vec(ms.scale()), self.package_dirs))
                pts.append(_apply(H, (p - TJ[:3, 3]) @ R.T + TJ[:3, 3]))
            assert pts, f"{L.name()}: no collision"
            out.append(np.vstack(pts))
        return out


def gaps(hands, ranges=None):
    """{side: {"closed": m, "open": m}} with finger_joint1 at each end of the hand's own range (default: the model's own ranges)."""
    ranges = ranges or hands.ranges()
    out = {}
    for side in SIDES:
        closed, opened = ends(*ranges[side])
        out[side] = {"closed": gap(hands.finger_points(side, closed)), "open": gap(hands.finger_points(side, opened))}
    return out


def drive(mujoco, m, targets, key, period, seconds=3.0):
    """Start from keyframe `key`, command finger_joint1 of each hand to targets {side: rad} at the controller rate (every `period`
    physics steps) for `seconds`, and return {side: {"q": finger_joint1, "gap": m}} at the end. 3 s: the hands settle within 1e-5 rad
    by then (measured 4 Dec 2026: 3 s and 6 s give the same 0.77639 rad)."""
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    actuators = {side: m.actuator(f"{leader(side)}_position").id for side in targets}
    for k in range(int(round(seconds / m.opt.timestep))):
        if k % period == 0:
            for side, target in targets.items():
                d.ctrl[actuators[side]] = target
        mujoco.mj_step(m, d)
    mujoco.mj_kinematics(m, d)
    hands = MujocoHands(mujoco, m)
    return {side: {"q": float(d.qpos[m.jnt_qposadr[m.joint(leader(side)).id]]), "gap": gap(hands.points_now(side, d))}
            for side in targets}


def compare(hands, reference_hands, tol):
    """A parity Report (gripper.range, gripper.convention, gripper.gap; gripper.ctrlrange for MuJoCo) of `hands` against the URDF
    reference. tol: parity_tolerances.yaml parameters; the gap is a length built from frames and mesh vertices, so frame_position."""
    from .parity import Report
    r = Report()
    ref_ranges, ranges = reference_hands.ranges(), hands.ranges()
    for side in SIDES:
        r.near("gripper.range", leader(side), ref_ranges[side], ranges[side], tol["joint_limit_position"]["abs"])
    problems = convention_problems(ranges, tol["joint_limit_position"]["abs"])
    r.check("gripper.convention", "closed 0, open each hand's far limit, opposite signs", not problems, [], problems)
    if isinstance(hands, MujocoHands):
        limited, ctrl = hands.limited(), hands.control_ranges()
        for side in SIDES:
            r.check("gripper.ctrlrange", f"{leader(side)} limited", limited[side], True, limited[side])
            r.near("gripper.ctrlrange", f"{leader(side)}_position", ref_ranges[side], ctrl[side], tol["joint_limit_position"]["abs"])
    ref, got = gaps(reference_hands), gaps(hands, ref_ranges)
    for side in SIDES:
        for state in ("closed", "open"):
            r.near("gripper.gap", f"{side} {state}", ref[side][state], got[side][state], tol["frame_position"]["abs"])
    return r, ref, got
