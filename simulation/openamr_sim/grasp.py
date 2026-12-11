# SPDX-License-Identifier: MIT
"""A self-contained top-down pick-and-place check on the generated MuJoCo model (finger collision evidence, option A of #111).

Scene: the generated model with its base fixed to the world, a table and one block. The arm joints are gravity-compensated
(qfrc_applied = the gravity and Coriolis forces MuJoCo computes for them) and driven by the model's own position actuators.
Targets come from damped least squares on the grasp frame's Jacobian (position and the top-down orientation of the keyframe).

One episode: above the block, open, descend, close, lift, carry, lower, open, retreat. Success: the block was lifted by at least
5 cm, and it ends upright, resting on the table, within 6 cm of the place point in x and y (the dataset criterion of step 5).

fingers: "pieces" is the model as generated (openarm_mujoco's convex pieces); "hull" switches the pieces off and the finger's
URDF mesh on (its convex hull, the model before option A), as a control.
"""
import numpy as np

SIDES = ("left", "right")
TABLE_TOP = 0.75          # m, top surface height (as step 5)
TABLE_X = 0.42            # m, near edge of the table in front of the robot
HOVER = 0.12              # m above the grasp height for approach, lift and carry
CLOSE_S, SETTLE_S = 0.8, 0.4
SUCCESS_XY, LIFT_MIN, UPRIGHT_DEG = 0.06, 0.05, 20.0
OBJECTS = {  # half sizes (m), mass (kg), sliding friction: step 5's objects
    "ordinary": ((0.02, 0.02, 0.03), 0.05, 2.5),
    "low_friction": ((0.02, 0.02, 0.03), 0.05, 0.5),
    "heavy": ((0.02, 0.02, 0.03), 0.20, 2.5),
    "narrow": ((0.015, 0.015, 0.03), 0.05, 2.5),
}


def build(mujoco, xml_path, fingers="pieces", obj="ordinary", mu=None, priority=0, condim=3):
    """The scene as a compiled model. mu overrides the block's sliding friction; priority 1 makes the block's friction govern."""
    spec = mujoco.MjSpec.from_file(str(xml_path))
    # The base is welded to the world at its spawn pose. The free joint stays (deleting it would shift every keyframe's qpos).
    weld = spec.add_equality(name="base_weld", type=mujoco.mjtEq.mjEQ_WELD)
    weld.name1, weld.objtype = "base_footprint", mujoco.mjtObj.mjOBJ_BODY
    half, mass, friction = OBJECTS[obj]
    world = spec.worldbody
    table = world.add_body(name="table", pos=[TABLE_X + 0.25, 0.0, TABLE_TOP / 2])  # near edge clear of the base (front 0.39 m)
    table.add_geom(name="table_top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.45, TABLE_TOP / 2], rgba=[0.6, 0.5, 0.4, 1])
    block = world.add_body(name="block", pos=[0.5, 0.0, TABLE_TOP + half[2]])
    block.add_freejoint(name="block_free")
    a, b, c = (2 * h for h in half)  # the generated model does not infer inertia from geoms: state the box's own
    block.explicitinertial = True
    block.ipos, block.iquat = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]   # centre of mass at the box centre
    block.mass = mass
    block.inertia = [mass / 12 * (b * b + c * c), mass / 12 * (a * a + c * c), mass / 12 * (a * a + b * b)]
    g = block.add_geom(name="block_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half), rgba=[0.8, 0.1, 0.1, 1])
    g.friction = [mu if mu is not None else friction, 0.005, 0.0001]
    g.priority, g.condim = priority, condim
    if fingers == "hull":
        # The finger's URDF mesh takes over the pieces' collision bits (the robot's, including self collision when it is on).
        pieces = {g.parent.name: g for g in spec.geoms if "__finger_piece_" in g.name}
        bits = {name: (g.contype, g.conaffinity) for name, g in pieces.items()}
        for geom in spec.geoms:
            if "__finger_piece_" in geom.name:
                geom.contype, geom.conaffinity = 0, 0
            elif geom.name.endswith("__collision_0") and geom.parent.name in bits:
                geom.contype, geom.conaffinity = bits[geom.parent.name]
    m = spec.compile()
    return m


class Arm:
    def __init__(self, mujoco, m, side):
        self.mj, self.m, self.side = mujoco, m, side
        self.joints = [m.joint(f"openarm_{side}_joint{k}").id for k in range(1, 8)]
        self.dofs = [int(m.jnt_dofadr[j]) for j in self.joints]
        self.qadr = [int(m.jnt_qposadr[j]) for j in self.joints]
        self.act = [m.actuator(f"openarm_{side}_joint{k}_position").id for k in range(1, 8)]
        self.grip = m.actuator(f"openarm_{side}_finger_joint1_position").id
        lo, hi = m.jnt_range[m.joint(f"openarm_{side}_finger_joint1").id]
        self.open, self.closed = (hi, lo) if abs(hi) > abs(lo) else (lo, hi)   # each hand's own far limit is open; 0 is closed
        self.frame = m.body(f"openarm_{side}_grasp_frame").id
        self.lo = m.jnt_range[self.joints, 0]
        self.hi = m.jnt_range[self.joints, 1]

    def _solve(self, work, pos, R, iters, damping, max_step):
        mj, m = self.mj, self.m
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            mj.mj_kinematics(m, work)
            mj.mj_comPos(m, work)
            err_p = pos - work.xpos[self.frame]
            Rc = work.xmat[self.frame].reshape(3, 3)
            # Top-down: only the approach axis (the grasp frame's x) is constrained to point down; the hand may turn about the
            # vertical. The block is turned to match the hand instead (Episode.run), so the fingers meet two opposite faces.
            err_r = np.cross(Rc[:, 0], R[:, 0])
            if np.linalg.norm(err_p) < 1e-5 and np.linalg.norm(err_r) < 1e-4:
                break
            mj.mj_jacBody(m, work, jacp, jacr, self.frame)
            J = np.vstack([jacp[:, self.dofs], jacr[:, self.dofs]])
            e = np.concatenate([err_p, err_r])
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
            dq *= min(1.0, max_step / (np.abs(dq).max() + 1e-12))
            work.qpos[self.qadr] = np.clip(work.qpos[self.qadr] + dq, self.lo, self.hi)
        mj.mj_kinematics(m, work)
        Rc = work.xmat[self.frame].reshape(3, 3)
        err = float(np.linalg.norm(pos - work.xpos[self.frame])) + 0.1 * float(np.linalg.norm(Rc[:, 0] - R[:, 0]))
        return work.qpos[self.qadr].copy(), err

    # Deterministic starting poses (arm joints 1..7, rad): elbow bent at several shoulder yaws. From the hanging keyframe alone,
    # damped least squares stalls near the straight arm.
    SEEDS = ((0, 0, 0, 1.2, 0, 0, 0), (0, -0.3, 0, 1.5, 0, -0.5, 0), (0.5, 0, 0, 1.8, 0, -0.8, 0), (-0.5, 0, 0, 1.8, 0, -0.8, 0))

    def ik(self, d, pos, R, iters=600, damping=1e-3, max_step=0.1, seeds=None):
        """Joint positions placing the grasp frame at pos with rotation R. Starts from the joint positions in d and from each
        deterministic seed (arm joint vectors), keeps the best; d is not changed. Returns (q, error: m + 0.1 x rotation norm)."""
        best = None
        seeds = [np.array(v, float) for v in (self.SEEDS if seeds is None else seeds)]
        for seed in (None, *seeds):
            work = self.mj.MjData(self.m)
            work.qpos[:] = d.qpos
            if seed is not None:
                work.qpos[self.qadr] = seed
            q, err = self._solve(work, pos, R, iters, damping, max_step)
            if best is None or err < best[1]:
                best = (q, err)
            if err < 1e-4:
                break
        return best


class Episode:
    def __init__(self, mujoco, m, side, key="L1175_home"):
        self.mj, self.m = mujoco, m
        self.d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, self.d, m.key(key).id)
        self.d.ctrl[:] = m.key(key).ctrl
        self.arm = Arm(mujoco, m, side)
        mujoco.mj_forward(m, self.d)
        self.R = self.d.xmat[self.arm.frame].reshape(3, 3).copy()      # the keyframe's top-down hand orientation
        self.gravity_dofs = [int(m.jnt_dofadr[j]) for j in range(m.njnt)
                             if m.joint(j).name.startswith(f"openarm_{side}_joint")]
        self.block = m.body("block").id
        self.block_q = int(m.jnt_qposadr[m.joint("block_free").id])

    def step(self, seconds):
        mj, m, d = self.mj, self.m, self.d
        for _ in range(int(round(seconds / m.opt.timestep))):
            d.qfrc_applied[:] = 0
            d.qfrc_applied[self.gravity_dofs] = d.qfrc_bias[self.gravity_dofs]
            mj.mj_step(m, d)

    def place_block(self, x, y, yaw=0.0):
        """The block on the table at (x, y), one pair of faces normal to the closing direction yaw."""
        half = self.m.geom_size[self.m.geom("block_geom").id]
        c, s = np.cos(yaw / 2), np.sin(yaw / 2)
        self.d.qpos[self.block_q:self.block_q + 7] = [x, y, TABLE_TOP + half[2], c, 0, 0, s]
        self.d.qvel[:] = 0
        self.mj.mj_forward(self.m, self.d)

    def closing_yaw(self, pos):
        """Yaw (rad, about world z) of the finger closing axis when the grasp frame is at pos, pointing down."""
        work = self.mj.MjData(self.m)
        work.qpos[:] = self.d.qpos
        work.qpos[self.arm.qadr] = self.arm.ik(self.d, pos, self.R)[0]
        self.mj.mj_kinematics(self.m, work)
        y = work.xmat[self.arm.frame].reshape(3, 3)[:, 1]
        return float(np.arctan2(y[1], y[0]))

    def move(self, pos, seconds=1.0, steps=20, R=None):
        """Straight-line Cartesian move of the grasp frame to pos, as `steps` IK targets over `seconds`, at rotation R."""
        R = self.R if R is None else R
        start = self.d.xpos[self.arm.frame].copy()
        for k in range(1, steps + 1):
            target = start + (pos - start) * k / steps
            # Continue from the current pose along a path (no jump to another arm configuration mid-motion); fall back to
            # the seeds only if that does not solve.
            q, err = self.arm.ik(self.d, target, R, seeds=())
            if err > 1e-4:
                q, err = self.arm.ik(self.d, target, R)
            self.d.ctrl[self.arm.act] = q
            self.step(seconds / steps)
        return err

    def grip(self, closed, seconds):
        self.d.ctrl[self.arm.grip] = self.arm.closed if closed else self.arm.open
        self.step(seconds)

    def block_pose(self):
        q = self.d.qpos[self.block_q:self.block_q + 7]
        R = np.zeros(9)
        self.mj.mju_quat2Mat(R, q[3:])
        tilt = float(np.degrees(np.arccos(np.clip(R.reshape(3, 3)[2, 2], -1, 1))))
        return q[:3].copy(), tilt

    def run(self, pick, place):
        """One pick and place; pick and place are (x, y). Returns a result dict."""
        half = self.m.geom_size[self.m.geom("block_geom").id]
        z_grasp = TABLE_TOP + half[2]
        self.place_block(*pick, yaw=self.closing_yaw(np.array([pick[0], pick[1], z_grasp])))
        self.grip(False, 0.3)
        # Up first, behind the table's near edge, then over the block: a straight line from the hanging keyframe would sweep the
        # hand through the block.
        self.move(np.array([TABLE_X - 0.10, pick[1], z_grasp + HOVER]), 1.5)
        e1 = self.move(np.array([pick[0], pick[1], z_grasp + HOVER]), 1.0)
        e2 = self.move(np.array([pick[0], pick[1], z_grasp]), 1.0)
        self.grip(True, CLOSE_S)
        z0 = self.block_pose()[0][2]
        self.move(np.array([pick[0], pick[1], z_grasp + HOVER]), 1.0)
        lifted = self.block_pose()[0][2] - z0
        self.move(np.array([place[0], place[1], z_grasp + HOVER]), 1.0)
        self.move(np.array([place[0], place[1], z_grasp + 0.005]), 1.0)
        self.grip(False, 0.5)
        self.move(np.array([place[0], place[1], z_grasp + HOVER]), 0.8)
        self.step(SETTLE_S)
        p, tilt = self.block_pose()
        err = float(np.hypot(p[0] - place[0], p[1] - place[1]))
        resting = abs(p[2] - z_grasp) < 0.01
        ok = lifted >= LIFT_MIN and err <= SUCCESS_XY and tilt <= UPRIGHT_DEG and resting
        return {"pick": list(pick), "place": list(place), "lifted_m": float(lifted), "place_error_m": err, "tilt_deg": tilt,
                "resting": bool(resting), "ik_error_m": max(e1, e2), "success": bool(ok)}


PICK_X, PICK_ABS_Y, PLACE_DIST = (0.45, 0.52), (0.10, 0.22), (0.10, 0.15)


def draws(mujoco, m, side, n, seed, key="L1175_home"):
    """n (pick, place) pairs for one arm from a seeded stream: pick in the reachable area on its own side, place 10-15 cm away;
    a pair is kept only if the IK reaches the grasp and hover points of both within 0.1 mm (as step 5 kept the draws its planner
    accepted). The same pairs serve every object and finger variant, so the variants are compared on identical motions."""
    rng = np.random.default_rng(seed)
    ep = Episode(mujoco, m, side, key=key)
    sign = 1.0 if side == "left" else -1.0
    z = TABLE_TOP + 0.03
    out, tries = [], 0
    while len(out) < n and tries < 50 * n:
        tries += 1
        pick = (rng.uniform(*PICK_X), sign * rng.uniform(*PICK_ABS_Y))
        a, r = rng.uniform(0, 2 * np.pi), rng.uniform(*PLACE_DIST)
        place = (pick[0] + r * np.cos(a), pick[1] + r * np.sin(a))
        # The whole block on the table with a margin: the near edge is TABLE_X, the block 4 cm wide (place x >= 0.455 m).
        if not (TABLE_X + 0.035 <= place[0] <= PICK_X[1] and 0.04 <= sign * place[1] <= 0.28):
            continue
        if all(ep.arm.ik(ep.d, np.array([p[0], p[1], h]), ep.R)[1] < 1e-4 for p in (pick, place) for h in (z, z + HOVER)):
            out.append((tuple(round(v, 4) for v in pick), tuple(round(v, 4) for v in place)))
    return out


def suite(mujoco, xml_path, fingers, n=10, seed=2026, mu=None, objects=tuple(OBJECTS), key="L1175_home"):
    """Every object x arm x draw for one finger variant. mu: if given, every block's sliding friction, at priority 1 so it governs
    the contact (MuJoCo otherwise takes the larger friction of the pair, the fingers' 1.0). Returns rows and a summary."""
    rows = []
    for obj in objects:
        kwargs = {"mu": mu, "priority": 1} if mu is not None else {}
        m = build(mujoco, xml_path, fingers=fingers, obj=obj, **kwargs)
        for i, side in enumerate(SIDES):
            for pick, place in draws(mujoco, m, side, n, seed + i, key=key):
                r = Episode(mujoco, m, side, key=key).run(pick, place)
                rows.append({"object": obj, "side": side, **r})
    ok = [r for r in rows if r["success"]]
    errs = sorted(r["place_error_m"] for r in ok)
    summary = {"fingers": fingers, "mu": mu, "episodes": len(rows), "success": len(ok),
               "by_object": {o: sum(r["success"] for r in rows if r["object"] == o) for o in objects},
               "place_error_median_mm": round(1000 * float(np.median(errs)), 1) if errs else None,
               "place_error_p90_mm": round(1000 * float(np.percentile(errs, 90)), 1) if errs else None}
    return rows, summary
