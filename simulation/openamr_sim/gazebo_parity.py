# SPDX-License-Identifier: MIT
"""Structural parity of the model Gazebo loads with the pinned expansion.

Gazebo never reads the URDF itself. gz-sim hands the robot description to sdformat, which converts it to SDF, and simulates the SDF.
This module runs the same conversion (the Python bindings of sdformat 14, the library gz-sim 8 links, from ros-jazzy-sdformat-vendor)
and compares the result with the URDF text the lock hashes (urdf_model.URDF), with the tolerances of parity_tolerances.yaml. It reports
with parity.Report, so the counts read like the MuJoCo ones.

Declared differences, the only ones allowed:
  - sdformat lumps fixed joints. A URDF link whose parent joint is fixed becomes part of its nearest ancestor reached through a movable
    joint (or of the root). Its mass is added, its centre of mass and inertia are combined with the parallel axis theorem, its
    collisions and visuals move with it. The reference values here are those lumped values, computed from the URDF.
  - A continuous joint becomes a revolute joint with infinite limits.
Surfaces: the friction a <gazebo reference="link"> tag states (mu1, mu2, fdir1, or a <surface> block) must reach the SDF collisions of
that link. An element sdformat does not know is copied under <link>, where gz-sim never reads it.
Plugins: the DiffDrive wheel separation and radius must equal the wheel joint distance and the wheel collision radius of the model.

A pass says Gazebo was given the numbers the expansion states. It says nothing about how the physics engine uses them (#106 compares
behaviour) or how well either model matches the robot.
"""
import math
import re

import numpy as np

from .parity import Report, rotation_angle, tolerances
from .urdf_model import URDF


def sdformat():
    import sdformat14
    return sdformat14


def pose_matrix(pose):
    """gz.math Pose3d -> 4x4."""
    q = pose.rot()
    w, x, y, z = q.w(), q.x(), q.y(), q.z()
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [pose.pos().x(), pose.pos().y(), pose.pos().z()]
    return T


def vec(v):
    return np.array([v.x(), v.y(), v.z()], float)


def load_sdf_model(text):
    """Load URDF or SDF text with sdformat, as gz-sim does with a robot description. Returns (root, model)."""
    root = sdformat().Root()
    root.load_sdf_string(text)  # raises on an sdformat error
    return root, root.model()


def to_sdf_text(urdf_text):
    """The SDF sdformat makes of the URDF (what `gz sdf -p` prints)."""
    root, _ = load_sdf_model(urdf_text)
    return root.to_string()


def intended_surfaces(u):
    """Friction stated per link in the expansion's <gazebo reference> tags: {link: {"mu": .., "mu2": .., "fdir1": [..], "source": ..}}."""
    out = {}
    for g in u.gazebo:
        link = g.get("reference")
        if link not in u.links:
            continue
        spec = {}
        for tag, key in (("mu1", "mu"), ("mu2", "mu2")):
            e = g.find(tag)
            if e is not None:
                spec[key] = float(e.text)
                spec["source"] = "short tags"
        e = g.find("fdir1")
        if e is not None:
            spec["fdir1"] = [float(v) for v in e.text.split()]
        ode = g.find("surface/friction/ode")
        if ode is not None:
            for tag in ("mu", "mu2", "slip1", "slip2"):
                e = ode.find(tag)
                if e is not None:
                    spec[tag] = float(e.text)
            e = ode.find("fdir1")
            if e is not None:
                spec["fdir1"] = [float(v) for v in e.text.split()]
            spec["source"] = "surface block"
        if spec:
            out[link] = spec
    return out


class GazeboParity:
    """Compare the model sdformat makes of the expansion (or a given SDF text) with the expansion."""

    def __init__(self, urdf_text, sdf_text=None):
        self.u = URDF(urdf_text)
        self.root, self.m = load_sdf_model(sdf_text if sdf_text is not None else urdf_text)
        self.tol = tolerances()
        self.report = Report()
        self.poses = self.u.fk({})
        self.lump = {name: self._lump_root(name) for name in self.u.links}
        self.groups = {}
        for name in self.u.tree_order() if hasattr(self.u, "tree_order") else self.u.links:
            self.groups.setdefault(self.lump[name], []).append(name)

    def _lump_root(self, name):
        u = self.u
        while name in u.child_joint and u.child_joint[name].type == "fixed":
            name = u.child_joint[name].parent
        return name

    def _links(self):
        return {self.m.link_by_index(i).name(): self.m.link_by_index(i) for i in range(self.m.link_count())}

    def _joints(self):
        return {self.m.joint_by_index(i).name(): self.m.joint_by_index(i) for i in range(self.m.joint_count())}

    def _world(self, semantic_pose):
        return pose_matrix(semantic_pose.resolve("__model__"))

    # --- checks
    def topology(self):
        r, u = self.report, self.u
        links, joints = self._links(), self._joints()
        expected = set(self.groups)
        r.check("topology.links", "lumped link set", set(links) == expected, sorted(expected - set(links)), sorted(set(links) - expected))
        movable = {j.name for j in u.movable()}
        r.check("topology.joints", "joint set", set(joints) == movable, sorted(movable - set(joints)), sorted(set(joints) - movable))
        kinds = {"revolute": "REVOLUTE", "continuous": "REVOLUTE", "prismatic": "PRISMATIC"}
        for name in movable & set(joints):
            J, j = joints[name], u.joints[name]
            got = str(J.type()).split(".")[-1]
            r.check("topology.joint_type", name, got == kinds[j.type], kinds[j.type], got)
            parent = self.lump[j.parent]
            r.check("topology.parent", name, J.parent_name() == parent, parent, J.parent_name())
            r.check("topology.joint_child", name, J.child_name() == j.child, j.child, J.child_name())

    def joints(self):
        r, u, t = self.report, self.u, self.tol
        joints = self._joints()
        for j in u.movable():
            if j.name not in joints:
                continue
            a = joints[j.name].axis(0)
            if j.type == "continuous":
                r.check("limits.position", j.name, math.isinf(a.lower()) and math.isinf(a.upper()), "unlimited", [a.lower(), a.upper()])
            else:
                r.near("limits.position", j.name, [j.lower, j.upper], [a.lower(), a.upper()], t["joint_limit_position"]["abs"])
            for key, ref, got, tol in (("limits.effort", j.effort, a.effort(), t["joint_limit_effort"]["abs"]),
                                       ("limits.velocity", j.velocity, a.max_velocity(), t["joint_limit_position"]["abs"])):
                if ref is None or not math.isfinite(ref):  # no <limit> in the URDF: SDF leaves it unlimited
                    r.check(key, j.name + " (not stated)", math.isinf(got), "unlimited", got)
                else:
                    r.near(key, j.name, ref, got, tol)
            r.near("dynamics.damping", j.name, j.damping or 0.0, a.damping(), t["joint_dynamics"]["abs"])
            r.near("dynamics.friction", j.name, j.friction or 0.0, a.friction(), t["joint_dynamics"]["abs"])
            mimic = a.mimic()
            if j.mimic is None:
                r.check("mimic.none", j.name, mimic is None, None, None if mimic is None else mimic.joint())
            else:
                r.check("mimic.leader", j.name, mimic is not None and mimic.joint() == j.mimic["joint"], j.mimic["joint"],
                        None if mimic is None else mimic.joint())
                if mimic is not None:
                    r.near("mimic.polycoef", j.name, [j.mimic["multiplier"], j.mimic["offset"]], [mimic.multiplier(), mimic.offset()],
                           t["mimic_polycoef"]["abs"])

    def frames(self):
        """Link poses, joint anchors and axes in the model frame at the zero configuration."""
        r, u, t = self.report, self.u, self.tol
        links, joints = self._links(), self._joints()
        for name, L in links.items():
            if name not in self.poses:
                continue
            T = self._world(L.semantic_pose())
            r.near("frames.position", name, self.poses[name][:3, 3], T[:3, 3], t["frame_position"]["abs"])
            err = rotation_angle(self.poses[name][:3, :3], T[:3, :3])
            r.check("frames.rotation", name, err <= t["frame_rotation"]["abs"], None, None, err)
        jf = u.joint_frames({})
        for j in u.movable():
            if j.name not in joints:
                continue
            J = joints[j.name]
            T = self._world(J.semantic_pose())
            r.near("frames.joint_anchor", j.name, jf[j.name][:3, 3], T[:3, 3], t["frame_position"]["abs"])
            axis_ref = jf[j.name][:3, :3] @ (j.axis / np.linalg.norm(j.axis))
            a = J.axis(0)
            expressed = a.xyz_expressed_in()
            xyz = vec(a.xyz())
            if expressed in ("", None):  # the joint frame
                axis_got = T[:3, :3] @ xyz
            elif expressed == "__model__":
                axis_got = xyz
            else:
                r.check("frames.joint_axis", j.name, False, "axis in the joint or model frame", expressed)
                continue
            r.near("frames.joint_axis", j.name, axis_ref, axis_got / np.linalg.norm(axis_got), t["joint_axis"]["abs"])

    def inertials(self):
        r, u, t = self.report, self.u, self.tol
        links = self._links()
        total = 0.0
        for root_name, members in self.groups.items():
            if root_name not in links:
                continue
            parts = []
            for n in members:
                ine = u.links[n].inertial
                if ine is None:
                    continue
                Tw = self.poses[n] @ ine.origin
                parts.append((ine.mass, Tw[:3, 3], Tw[:3, :3] @ ine.inertia @ Tw[:3, :3].T))
            M = sum(p[0] for p in parts)
            L = links[root_name]
            ine = L.inertial()
            mm = ine.mass_matrix()
            total += mm.mass()
            where = f"{root_name} ({len(members)} URDF links)"
            r.near("inertial.mass", where, M, mm.mass(), t["mass"]["abs"] * max(1, len(parts)))
            if not M:
                continue
            c = sum(m * p for m, p, _ in parts) / M
            Iref = np.zeros((3, 3))
            for m, p, I in parts:
                d = p - c
                Iref += I + m * (d @ d * np.eye(3) - np.outer(d, d))
            Tin = self._world(L.semantic_pose()) @ pose_matrix(ine.pose())
            r.near("inertial.com", where, c, Tin[:3, 3], t["com"]["abs"])
            moi = mm.moi()
            Is = np.array([[moi(i, k) for k in range(3)] for i in range(3)])
            Igot = Tin[:3, :3] @ Is @ Tin[:3, :3].T
            diff = np.linalg.norm(Igot - Iref)
            ok = diff <= t["inertia"]["abs"] + t["inertia"]["rel"] * np.linalg.norm(Iref)
            r.check("inertial.inertia", where, bool(ok), Iref.tolist(), Igot.tolist(), float(diff / max(np.linalg.norm(Iref), 1e-300)))
        r.near("inertial.total_mass", "robot", u.total_mass(), total, t["mass"]["abs"] * len(u.links))

    def _pairs(self, root_name, kind):
        """Pair every URDF collision (or visual) lumped into SDF link `root_name` with its SDF element.

        sdformat names an element <base>_<kind>, where <base> is the URDF element's name or else its link's name, prefixes
        <root>_fixed_joint_lump__ once anything was lumped into the link, and appends _<n> to repeated names. URDF links may repeat an
        element name (the three lift stop sensors do), so elements of one base name are paired by nearest world position, one to one.
        Returns (pairs, unpaired_urdf, unpaired_sdf); a pair is (urdf_link, geometry, sdf_element).
        """
        L = self._links().get(root_name)
        items = [] if L is None else ([L.collision_by_index(i) for i in range(L.collision_count())] if kind == "collision" else
                                      [L.visual_by_index(i) for i in range(L.visual_count())])
        refs = [(n, g) for n in self.groups.get(root_name, [])
                for g in (self.u.links[n].collisions if kind == "collision" else self.u.links[n].visuals)]
        pattern = re.compile("^(?:" + re.escape(root_name) + "_fixed_joint_lump__)?(.*)_" + kind + r"(?:_\d+)?$")
        by_base = {}
        for e in items:
            mt = pattern.match(e.name())
            by_base.setdefault(mt.group(1) if mt else None, []).append(e)
        pairs, lonely = [], []
        for base in {g.name or n for n, g in refs}:
            group = [(n, g) for n, g in refs if (g.name or n) == base]
            cands = list(by_base.pop(base, []))
            dist = sorted((float(np.linalg.norm((self.poses[n] @ g.origin)[:3, 3] - self._world(e.semantic_pose())[:3, 3])), i, k)
                          for i, (n, g) in enumerate(group) for k, e in enumerate(cands))
            used_i, used_k = set(), set()
            for _, i, k in dist:
                if i not in used_i and k not in used_k:
                    used_i.add(i), used_k.add(k)
                    pairs.append((group[i][0], group[i][1], cands[k]))
            lonely += [group[i] for i in range(len(group)) if i not in used_i]
            by_base.setdefault("__unpaired__", []).extend(cands[k] for k in range(len(cands)) if k not in used_k)
        extra = [e for es in by_base.values() for e in es]
        return pairs, lonely, extra

    def _sdf_elements(self, link, kind):
        """The SDF elements paired with URDF link `link`'s collisions or visuals."""
        pairs, _, _ = self._pairs(self.lump[link], kind)
        return [e for n, _, e in pairs if n == link]

    def geometry(self):
        r, t = self.report, self.tol
        for root_name in self.groups:
            for kind in ("collision", "visual"):
                pairs, lonely, extra = self._pairs(root_name, kind)
                r.check(f"geometry.{kind}_pairing", root_name, not lonely and not extra,
                        [f"{n}:{g.name}" for n, g in lonely], [e.name() for e in extra])
                for name, g, e in pairs:
                    where = f"{name}:{e.name()}"
                    G = e.geometry()
                    kindname = str(G.type()).split(".")[-1].lower()
                    r.check("geometry.type", where, kindname == g.kind, g.kind, kindname)
                    Tref = self.poses[name] @ g.origin
                    T = self._world(e.semantic_pose())
                    r.near("geometry.position", where, Tref[:3, 3], T[:3, 3], t["frame_position"]["abs"])
                    if g.kind == "box" and G.box_shape():
                        r.near("geometry.size", where, list(g.params["size"]), vec(G.box_shape().size()), t["geometry_primitive"]["abs"])
                    elif g.kind == "cylinder" and G.cylinder_shape():
                        c = G.cylinder_shape()
                        r.near("geometry.size", where, [g.params["radius"], g.params["length"]], [c.radius(), c.length()],
                               t["geometry_primitive"]["abs"])
                    elif g.kind == "sphere" and G.sphere_shape():
                        r.near("geometry.size", where, [g.params["radius"]], [G.sphere_shape().radius()], t["geometry_primitive"]["abs"])
                    elif g.kind == "mesh" and G.mesh_shape():
                        ms = G.mesh_shape()
                        ref_uri = re.sub(r"^(package|model)://", "", g.params["filename"])
                        got_uri = re.sub(r"^(package|model)://", "", ms.uri())
                        r.check("geometry.mesh_uri", where, ref_uri == got_uri, g.params["filename"], ms.uri())
                        r.near("geometry.mesh_scale", where, list(g.params["scale"]), vec(ms.scale()), t["geometry_primitive"]["abs"])
                    if g.kind != "sphere":
                        err = rotation_angle(Tref[:3, :3], T[:3, :3])
                        r.check("geometry.rotation", where, err <= t["frame_rotation"]["abs"], None, None, err)
        links = self._links().values()
        for kind, count in (("collision", lambda L: L.collision_count()), ("visual", lambda L: L.visual_count())):
            n_ref = sum(len(l.collisions if kind == "collision" else l.visuals) for l in self.u.links.values())
            n_got = sum(count(L) for L in links)
            r.check(f"geometry.{kind}_count", "all", n_ref == n_got, n_ref, n_got)

    def surfaces(self):
        """Friction stated in the expansion reaches every SDF collision of that link."""
        r = self.report
        for link, spec in intended_surfaces(self.u).items():
            cols = self._sdf_elements(link, "collision")
            r.check("surface.collisions", link, bool(cols), "at least one collision", len(cols))
            for c in cols:
                s = c.surface()
                ode = s.friction().ode() if s is not None and s.friction() is not None else None
                where = f"{link}:{c.name()} ({spec.get('source')})"
                for key in ("mu", "mu2", "slip1", "slip2"):
                    if key in spec:
                        got = getattr(ode, key)() if ode is not None else None
                        ok = got is not None and abs(got - spec[key]) <= 1e-12
                        r.check(f"surface.{key}", where, ok, spec[key], got, None if got is None else abs(got - spec[key]))
                if "fdir1" in spec:
                    got = vec(ode.fdir1()).tolist() if ode is not None else None
                    r.check("surface.fdir1", where, got is not None and np.allclose(got, spec["fdir1"], atol=1e-12), spec["fdir1"], got)

    def diff_drive(self):
        """DiffDrive plugin parameters against the model geometry."""
        r, u = self.report, self.u
        plugins = [p for g in u.gazebo for p in g.iter("plugin") if "diff-drive" in (p.get("filename") or "")]
        r.check("plugin.diff_drive", "count", len(plugins) == 1, 1, len(plugins))
        if len(plugins) != 1:
            return
        p = plugins[0]
        left, right = p.findtext("left_joint"), p.findtext("right_joint")
        jf = u.joint_frames({})
        sep = float(np.linalg.norm(jf[left][:3, 3] - jf[right][:3, 3]))
        r.near("plugin.wheel_separation", f"{left}..{right}", sep, float(p.findtext("wheel_separation")),
               self.tol["geometry_primitive"]["abs"])
        for jn in (left, right):
            child = u.joints[jn].child
            radii = [g.params["radius"] for g in u.links[child].collisions if g.kind in ("cylinder", "sphere")]
            r.check("plugin.wheel_radius", child, len(radii) == 1 and abs(radii[0] - float(p.findtext("wheel_radius"))) <= 1e-9,
                    radii, float(p.findtext("wheel_radius")))

    def run(self):
        self.topology()
        self.joints()
        self.frames()
        self.inertials()
        self.geometry()
        self.surfaces()
        self.diff_drive()
        return self.report
