# Simulators: MuJoCo and Isaac Sim

The combined model in MuJoCo and in Isaac Sim, generated from the same pinned expansion that Gazebo uses (issue #58). This page says
what each backend models and what it does not, how parity is proved, and how to regenerate everything.

Simulation is development evidence only. Nothing here is hardware evidence, physical acceptance or safety evidence. No safety logic.

## Rules

- **One source.** Every backend file is generated from `combined_robot.xacro` with `hardware_profile:=gazebo` for a named
  configuration (`bp000`, `bp050`). That is the text Gazebo gets. Its SHA-256 is checked against the digital-twin lock before
  anything is written (`simulation/expansion_lock.yaml`, generated from the lock `simulation/digital_twin.lock.yaml` by
  `simulation/tools/mirror_lock.py`; `test_lock_file.py` checks that the mirror comes from exactly that file). The lock moved here from
  openAMRobot/audits (`d54dcf3`) on 10 Dec 2026 with its model sections only; audits keeps audit records. A different hash for the same inputs stops the generator (exit 2). When the description files
  differ from every locked commit, the result counts only if the hash is the locked one for the same configuration, pins and xacro
  build; the status then reads `hash in lock, inputs changed (... re-lock pending)`, never `matches lock`. Otherwise the generator
  stops (exit 3, BLOCKED). On PR #66 head `5adeba3` the status is the second one: a re-lock of the description digest is pending.
- **Lift position is joint state.** It is never an xacro argument. MuJoCo gets one keyframe per lift stop (L1000, L1175, L1350, from
  the SRDF, cross-checked with the shoulder heights of `upperbody_configuration.yaml`). One hash covers every lift position.
- **Generated files are build products.** MJCF, converted meshes, Isaac jobs and USD go to `build/` (git-ignored). They are never
  committed and never edited. A test fails if one is tracked.
- **What URDF cannot carry** lives in one reviewed file next to the joint dynamics profile:
  `ros2/src/openamrobot_upperbody_description/config/sim_dynamics/engine_overrides.yaml` (schema beside it). Every value has a source
  and a locator, or is an engine choice with its method, or is `unknown` with what would supply it. xacro does not read this file, so it
  cannot change the locked expansion (a test checks `xacro --deps`).
- **Parity is not fidelity.** The parity tests assert structure and parameters against the expansion. The physics checks run in one
  backend each, against that backend's own parameters or an independent implementation. No test asserts that two engines behave alike.

## Inputs and pins

| Input | Pin | Where it is pinned |
|---|---|---|
| openamr-upperbody-sw description | locked digest `9dcaa6c2` (the files xacro reads) at PR #66 `6fe5e9c`; PR #66 head `5adeba3` adds a text note to `openarm_v2.yaml`, so its digest is `e4bea9d6` and the expansion hashes are unchanged | `simulation/expansion_lock.yaml` |
| openamr-platform-sw (base description) | `19c62eb7dc374c442bcc93a541002bb460cce206` (platform-sw main for rc.2, with the rc.1 effective track: platform-sw #240) | `config/upstream_pins.yaml` |
| openamr-platform-sw (wheel friction, #135) | `07417783bb602c233f7011599dc12e4d81e38a04` | `engine_overrides.yaml` sources |
| enactic/openarm_description | `14ff67b638ff1c738a1b9a6be8aaa5ce5ed2c831` | `config/upstream_pins.yaml` |
| enactic/openarm_ros2 (gripper gains) | `4e837e1d0dae692ff67b560b69d8d281d7a8d4ed` | `config/upstream_pins.yaml` |
| enactic/openarm_mujoco (finger collision pieces, generation input; arm comparison) | `1daab06716b779376dbe7f01fb0548f8b539bb35` | `simulation/sim_pins.yaml` |
| xacro | PyPI wheel `xacro-2.1.1-py3-none-any.whl` (sha256 `c3b330eb...`, module files = ros/xacro tag 2.1.1); lock input `pypi:xacro==2.1.1`. The deb builds `2.1.1-1noble.20260519.011123` and `2.1.1-1noble.20261025.230251` are superseded in the lock history (same module files, same hashes) | `simulation/requirements-xacro.txt`, installed with `pip --require-hashes` |
| MuJoCo, pinocchio, usd-core, trimesh, pycollada, numpy | exact versions | `simulation/requirements.txt` |
| Isaac Sim | 5.1.0, `nvcr.io/nvidia/isaac-sim:5.1.0` | `engine_overrides.yaml` isaac, `simulation/sim_pins.yaml` |

Licences of the Python dependencies (one per line in `simulation/requirements.txt`): MuJoCo Apache-2.0, pinocchio BSD-2-Clause,
usd-core Apache-2.0 (modified), trimesh MIT, pycollada BSD-3-Clause, SciPy BSD-3-Clause, NumPy BSD-3-Clause, PyYAML MIT, jsonschema
MIT, pytest MIT; xacro (`simulation/requirements-xacro.txt`) BSD-3-Clause. All are permissive; none is copied into this repository.

Locked hashes used here: bp000 `5d9a1b51aadd07b0f074beff37cc7ccacab91ec032eee63c39183ae2b79f40ea`,
bp050 `4d21210ed0b2628f9c11be6312e81b33c58246be7ef8231084d3b6ef3c53eb8a` (gazebo profile, PR #66).

The xacro pin does not depend on the ROS apt repository, whose builds are replaced at each Jazzy sync. Two checks guard it:
`.github/workflows/xacro-lock-reproduction.yml` recomputes every lock hash (all combined-model entries at their locked commits and the
base-model entries) with the pinned wheel whenever the pin, the mirror or the expansion code changes, and
`.github/workflows/upstream-pins-watch.yml` reports daily whether PyPI still serves every pinned package (report only, it changes nothing).
`test_expansion_lock.py` fails when the xacro on PATH is not the pinned one (lock input and module files).

## Regenerate

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
python3 -m venv --system-site-packages .venv && .venv/bin/pip install -r simulation/requirements.txt
.venv/bin/pip install --require-hashes --no-deps --ignore-installed -r simulation/requirements-xacro.txt && export PATH="$PWD/.venv/bin:$PATH"
export PYTHONPATH="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):$PYTHONPATH"
```

`python3 -m venv` needs the `python3-venv` package. The `PYTHONPATH` line matters on a machine with `ros-jazzy-xacro` installed: after
sourcing ROS, Python finds that xacro first even though `.venv/bin/xacro` is first on `PATH`, and the generator stops with "BLOCKED: no
lock entry" (xacro_package_version `2.1.1-1noble...`). The CI runner has no ROS xacro, so it does not need the line. Measured on a fresh
clone on 6 Dec 2026: without the line exit 3, with it exit 0.

```bash
.venv/bin/python simulation/tools/generate.py --isaac --platform-sw <platform-sw at the pin> --openarm-description <openarm_description at the pin> --openarm-mujoco <openarm_mujoco at the pin> --out build/sim
```

Output per configuration: `build/sim/<config>/openamrobot_<config>.xml` (robot, floor, light, cameras, keyframes),
`meshes/`, `report_<config>.json` (hash, inputs, counts, derived gains, unsupported list) and `isaac/` (importer URDF and
`isaac_job.json`). View it with `python3 -m mujoco.viewer --mjcf build/sim/bp000/openamrobot_bp000.xml`.

Tests (each checkout at its pin; a missing one fails as BLOCKED):

```bash
OPENAMR_PLATFORM_SW=<pin> OPENAMR_PLATFORM_SW_MAIN=<#135 commit> OPENARM_DESCRIPTION=<pin> OPENARM_ROS2=<pin> OPENARM_MUJOCO=<pin> .venv/bin/python -m pytest -p no:cacheprovider simulation/tests
```

A new lock entry goes into `simulation/digital_twin.lock.yaml`, computed with the hash definition of `openamr_sim/expand.py`; then
regenerate the mirror (never by hand) and check every entry with `reproduce_lock.py` below:

```bash
.venv/bin/python simulation/tools/mirror_lock.py --clone . --platform-sw <clone> --openarm-description <pin>
```

CI: `.github/workflows/simulators.yml`, job `mujoco` on every pull request (it also runs the CPU Isaac checks: import job and USD checker). Job `isaac` runs only on the GPU runner named by `ISAAC_GPU_RUNNER`; without one it is skipped and the `mujoco` job reports the USD import as BLOCKED (summary and warning annotation).
All lock hashes with the installed xacro: `.venv/bin/python simulation/tools/reproduce_lock.py --upperbody . --platform-sw <clone> --upstream <dir with openarm_description and openarm_ros2 at the pins>`.

## What each backend models

| Item | Gazebo (reference, unchanged) | MuJoCo | Isaac Sim |
|---|---|---|---|
| Links and frames | every URDF link (fixed joints lumped by the SDF conversion) | one body per URDF link, same name, never fused | one prim per link (`merge_fixed_joints` false) |
| Joints | URDF types | same names and types; free joint `base_free_joint` at `base_footprint` | importer joints, same names |
| Limits | position, effort, velocity | position range; effort as actuator force range; **no velocity limit** | position (degrees in USD), effort as drive max force |
| Inertials | URDF | mass, CoM, full tensor, never from geometry | importer (`import_inertia_tensor`) |
| Damping, friction | URDF `<dynamics>` (PR #66) | damping, frictionloss | damping in the drive; **joint friction not applied** (PhysX coefficient is unitless) |
| Armature | not applied | from `openarm_v2.yaml` (18 joints) | `physxJoint:armature` |
| Arm and gripper actuators | gz_ros2_control position interface (ideal servo) | position actuators, the real driver's MIT gains (`control_gains.yaml`; gripper kp 5, kd 0.1), clamped to the URDF effort | position drives, same gains in USD units |
| Lift | gz_ros2_control position interface | stiff position servo, gains from the carried mass (0.5 mm static sag), 800 N limit | linear position drive, same gains |
| Wheels | DiffDrive plugin sets wheel velocity | velocity servos, time constant 0.05 s, **no torque limit (unknown)** | velocity drives |
| Castors | fixed spheres (platform-sw calls them a slider approximation) | **passive swivel and roll hinges** (declared difference) | fixed, as the URDF |
| finger_joint2 (SW-09) | URDF mimic; held only with Bullet-Featherstone | equality constraint from the URDF mimic | importer mimic joint (`parse_mimic`) |
| Collision | URDF shapes and meshes | same shapes; convex hull per mesh; self collision minus the SRDF's disabled pairs | convex hull per mesh; no self collision |
| Visuals | meshes | STL copied; DAE converted to OBJ; mirrored meshes rewritten | importer |
| Contact friction | at the pin, the wheel `<surface>` is dropped (mu 1); #135 gives mu1 1.5, mu2 0.5 | mu 1.5 drive wheels (one coefficient), 1.0 castors and floor | importer defaults |
| Sensors | lidars, IMU, base camera | four cameras on the optical frames; only the base camera (Gemini 336L, datasheet) has a sourced field of view | not imported |
| Step and rate | 1/1500 s, 750 Hz (fine profile) | 1/1500 s; tests write controls at 750 Hz | 1500 steps per second |

### Unsupported semantics (MuJoCo, from `report_<config>.json`)

72 entries per configuration: 19 joint velocity limits, 1 lift velocity limit, 4 Gazebo plugins, 9 Gazebo sensors (7 lidar-type,
1 IMU, 1 camera: the legacy `camera_link` sensor, not represented), 27 Gazebo link tags, 2 ros2_control systems, 2 unknown wheel torque limits, 3 unknown camera
fields of view, and one entry each for collision meshes as convex hulls, anisotropic wheel friction, the soft mimic constraint, DAE
colours and the castor joints. Self collision is modelled (minus the SRDF's disabled pairs), so it is no longer an entry. The Isaac job lists its own five (joint friction, castors, Gazebo items, convex hulls,
wheel torque).

## Finger collision: openarm_mujoco's convex pieces

Each finger collides as the four convex pieces of openarm_mujoco's model (`engine_overrides.yaml` `contact.finger_collision`, option A
of #111), not as the convex hull of openarm_description's one finger mesh, which is 2.5 times the finger's volume and wedges the jaws
on the top edge of an object. The generator copies the 16 pieces from the pinned openarm_mujoco checkout (`--openarm-mujoco`), checks
each against its SHA-256 in `simulation/sim_pins.yaml` and stops on a mismatch; without the checkout it stops as BLOCKED. condim 4
is upstream's `fingertip` class (torsional friction, so a pinched object cannot pivot about the pinch axis); friction and solref stay
this model's. The finger's URDF mesh stays in the model as a reference geom that does not collide, so parity still compares it with
the URDF; the pieces are checked against the pin, and their vertices sit where upstream puts them (worst 2.2e-14 m in the hand frame,
`test_finger_collision.py`). Gazebo and Isaac keep the URDF mesh: a declared difference. Licence: NOTICE.md.

Evidence, repeatable: `simulation/tools/grasp_check.py --mjcf build/sim/bp000/openamrobot_bp000.xml [--fingers hull] [--mu 0.3]`
runs a seeded top-down pick and place (`simulation/openamr_sim/grasp.py`: base fixed, arm gravity compensated, damped least squares
on the grasp frame, lift stop L1175; 10 draws per arm, the same for every variant; step 5's four objects; success = lifted 5 cm,
then upright and resting within 6 cm of the place point). `--fingers hull` is the model before this change, as a control. Measured
8 Dec 2026 (bp000, seed 2026, MuJoCo 4.0.1):

| Fingers | Block friction | Success | Heavy block | Placement error, median / p90 |
|---|---|---|---|---|
| pieces | default | 80/80 | 20/20 | 7.4 / 9.4 mm |
| pieces | 0.3 (governs the contact) | 79/80 | 20/20 | 6.9 / 10.4 mm |
| hull | default | 80/80 | 20/20 | 20.0 / 32.2 mm |
| hull | 0.3 | 60/80 | 0/20 | 11.5 / 13.5 mm |

`test_grasp_check.py` runs the deciding case in CI (the heavy block at 0.3, two draws per arm): the pieces hold all, the hull
drops all. Not shown: any comparison with the real gripper.

## SW-09: finger_joint2

The single-writer map records that `openarm_*_finger_joint2` has no physics constraint with Gazebo's default engine. Here:

- MuJoCo: an equality constraint per hand, `polycoef = [offset, multiplier, 0, 0, 0]` read from the URDF mimic, solver values from
  openarm_mujoco. No actuator on the follower. Tests: structural (`mimic.*` parity checks) and dynamic (`test_sw09_mimic.py`: the
  follower tracks within 1e-3 rad when the gripper opens; with the constraint switched off it lags by more than 0.3 rad, so the test
  can fail).
- Isaac Sim: the importer's mimic joint. The job asserts `parse_mimic` and the leader, multiplier and offset. `check_usd.py` asserts
  `PhysxMimicJointAPI`, its reference joint and gearing on the USD; its self-test fails a USD without the API. The import itself is
  BLOCKED here. **Declared difference (rc.2):** Isaac Sim 5.1's importer widens each follower's limits, by 9 degrees at each end on
  the OpenArm `finger_joint2` (#180). The leaders' limits stay exact and bound the followers through the mimic, so a follower passes
  `usd.joint_limit_mimic_follower` when its USD range contains the URDF range, and the widening is printed by `check_usd.py` and
  `parity_report.py`. A follower narrower than the URDF range, or a leader that differs, fails. Writing the URDF limits back on the
  followers needs an Isaac run at the limit first; it is left for after rc.2.

## Parity tests

`simulation/tests/test_mujoco_parity.py`, tolerances in `simulation/parity_tolerances.yaml`. Each tolerance is at most a tenth of the
precision its source states (a test checks it): masses 1e-6 kg against sources to 1 g, positions 1e-6 m against datums in mm and
upstream origins to 0.1 mm, rotations 1e-6 rad against rpy to 1e-4 rad, limits 1e-9, dynamics 1e-12, mesh bounds 2e-6 m (float32
vertices), gravity torques 1e-6 N*m against the smallest opposing friction 0.04 N*m.

Checked per configuration at nine configurations (three lift stops by three SRDF arm poses, grippers open): topology (bodies, parents,
joints, types), limits, actuators and gains, damping, frictionloss, armature, mimic, masses, CoM, inertia tensors, every link frame,
every joint axis and anchor, camera frames, visual and collision geometry. 2922 checks per configuration, 0 failures locally.
Ten mutation tests change one value each in the compiled model and must fail. The parity reference (the URDF forward kinematics) is
itself checked against pinocchio's frame placements.

### Gazebo: the model sdformat makes of the expansion

Gazebo never reads the URDF itself: gz-sim passes the robot description to sdformat, which converts it to SDF. The Gazebo parity
(`simulation/openamr_sim/gazebo_parity.py`, `simulation/tests/test_gazebo_parity.py`) runs that conversion with the Python bindings of
sdformat 14 (`ros-jazzy-sdformat-vendor`, the library gz-sim 8 links) and compares the SDF with the expansion, with the same tolerances
and the same report as the MuJoCo parity. Declared differences: sdformat lumps fixed joints (67 URDF links become 22 SDF links; the
reference values are the lumped masses, centres of mass and inertias computed from the URDF with the parallel axis theorem), and a
continuous joint becomes a revolute joint with infinite limits.

Checked for bp000 and bp050: topology after lumping, joint types, parents and children, position, effort and velocity limits, damping,
friction, mimic, link and joint frames and joint axes at the zero configuration, lumped inertials and the total mass, every collision and
visual (type, size, mesh file and scale, position, rotation), the friction of the `<gazebo>` tags on the collisions of their link, and
the DiffDrive wheel separation and radius against the wheel joints and the wheel collision. 957 checks per configuration: the 937
structural checks pass, the 20 friction checks fail (below). Thirteen mutation tests change one value each in the SDF text and must fail, and the unchanged SDF text passes.

Friction does not reach Gazebo at the platform pin `8e7a454` (a strict xfail with the measurement): every robot collision gets
sdformat's default friction (mu = mu2 = 1, slip 0), because the expansion states friction as `<surface>` blocks, which sdformat copies
under `<link>` where gz-sim never reads them. platform-sw #135 (`0741778`) writes wheel and castor friction as `mu1`/`mu2` tags; with
that commit the drive wheel and castor values arrive (positive control in the tests). base_link's block (mu 0.2) is still a `<surface>`
on platform-sw main `d60edbd`. The MuJoCo model already takes its friction from #135, so until the pin moves Gazebo and MuJoCo differ
in friction.

A Gazebo pass says Gazebo was given the stated numbers, not how its physics engine uses them (the benchmark scenarios compare behaviour).

Control interfaces: the joints Gazebo commands (ros2_control command interfaces and the DiffDrive wheels) are the joints MuJoCo actuates,
with the same kind of command (position for the arms, grippers and lift, velocity for the wheels); a test with one interface changed
must fail. The control law differs on purpose: Gazebo's position interface is an ideal servo, MuJoCo's position actuator is the real
driver's MIT law (table "What each backend models").

### Gripper convention in each simulator

Closed is 0 on both hands and open is each hand's own far limit (+0.7854 rad left, -0.7854 rad right), finger_joint2 following
finger_joint1 (ADR-009 point 5, test M05). `simulation/openamr_sim/gripper_convention.py` ties the names to where the fingers are, in
the model each simulator loads: the fingertip gap (smallest distance between the distal thirds of the two finger collision meshes, in
the hand frame) with finger_joint1 at each end of its range, in the URDF, the compiled MuJoCo model and the SDF sdformat makes for Gazebo.
`simulation/tests/test_gripper_convention.py`, bp000 and bp050 alike:

| | URDF (reference) | Gazebo (SDF) | MuJoCo |
|---|---|---|---|
| finger_joint1 range | left [0, 0.7854], right [-0.7854, 0] | same | same; actuator control range the same |
| gap at closed / open | 0.0825 mm / 133.093 mm | difference 0 m | difference 6.7e-9 m (float32 mesh vertices) |
| commanded from `L1175_home`, 3 s | | | open: 0.7764 rad, 132.2 mm; closed: 0.0000 rad, 0.08 mm |

The commanded open stops 9 mrad short of the limit: the gripper kp (5 N m/rad) holds 0.045 N m, the weight of both fingers in that pose.
Negative controls: a range with one sign for both hands, a flipped finger axis (open gap 5.2 mm instead of 133 mm, in Gazebo and in
MuJoCo) and a changed MuJoCo range each fail. One number sent to both hands raises nothing in MuJoCo: the right control range clamps
+0.7854 to 0 and the right hand stays closed, so only the gap shows it. Isaac: the URDF the import job reads gives the same ranges and
gaps; the USD is BLOCKED without a GPU.

### Collision policy: which robot links collide with each other

The source of the policy is the SRDF's allowed collision matrix. `simulation/openamr_sim/collision_policy.py` reads what each backend's
model does with it, and `parity_report.py` prints it per backend, marked as a declared difference when the backends disagree
(`simulation/tests/test_collision_policy.py`, with a control per backend that flips its switch):

- Gazebo: off. The expansion has no `<self_collide>`, and sdformat writes its default, false. Gazebo has one switch per model and a
  bitmask per collision, but no per-pair list, so the SRDF's pairs cannot be carried over one to one.
- Isaac Sim: off (the import job sets `self_collision` false). PhysX can filter pairs, so the SRDF's list could be applied after import;
  that needs the GPU host.
- MuJoCo: on (#111): 993 robot body pairs pass the contype/conaffinity filter and the 138 the SRDF disables are excluded. The report
  prints this as a declared difference against Gazebo and Isaac. The cost in steps per second is in "Not verified" below (1 to 5 %).

### Cameras: field of view in Gazebo and MuJoCo

`simulation/openamr_sim/camera_fov.py` reads the camera sensors of the Gazebo SDF and the cameras of the MuJoCo model, and
`parity_report.py` prints them (`simulation/tests/test_camera_fov.py`, with a control on each side). Gazebo's base camera sensor is
`gemini_rgbd_sensor` (rgbd_camera) on `base_camera_link`, the Gemini 336L of platform-sw #53, in the pin since the rc.2 platform
commit: 1.047 rad horizontal at 640 x 480, so 46.82 degrees vertical (provisional simulation settings, per #53). It pairs with MuJoCo's
`base_camera` because it sits on the camera's own frame; the legacy `camera_sensor` on `camera_link` (the same angles) is the fallback
when no sensor is mounted there, as at the earlier pins. MuJoCo's `base_camera` takes the Gemini 336L datasheet's 68 degrees vertical
(94.36 horizontal at 1280 x 800), so the report shows a declared difference until #53's provisional settings follow the datasheet.
(Before #100 MuJoCo took the sensor's angle and the report showed "same".) The head and wrist cameras have no Gazebo sensor; Isaac's import takes no sensors.

One table for all backends: `simulation/tools/parity_report.py --evidence <SIM_EVIDENCE_DIR>` reads the parity evidence the tests write
(and `check_usd.py --json` output for Isaac) and prints checks, failures and largest error per parameter class and backend. A backend
without evidence is BLOCKED; Isaac is BLOCKED until a GPU machine has written the USD.

## Physics checks (MuJoCo only)

Local results, MuJoCo 4.0.1, bp000 (bp050 alike):

| Check | Expectation | Result |
|---|---|---|
| Static gravity torques | MuJoCo `qfrc_bias` at rest equals pinocchio 4.1.0 generalized gravity on the same expansion, 9 named and 50 seeded configurations | largest difference 6e-14 N*m |
| Base on a flat floor | only wheels touch, both drive wheels touch, normal forces sum to the weight | 854.54 N on 854.54 N; drive wheels and the front castors |
| Castor swivel | driving straight, every castor on the floor trails its mount: 0 rad forward, pi backward, from 90 degrees | front castors within 1e-5 rad |
| Lift travel | ramp 0 to 0.350 m at 0.018 m/s, controls at 750 Hz; error at most the 0.5 mm servo sag; tracking at most sag plus servo lag | final error 0.50 mm, tracking 0.77 mm, peak force 218 N of 800 N, shoulder 1.3495 m above `base_footprint` |
| Both arms hold at 750 Hz | position held with the MIT gains, controls written every two 1/1500 s steps; at rest each actuator torque equals pinocchio's gravity torque within the joint's frictionloss | all 16 actuated joints within frictionloss plus 1e-3 N*m; 2250 updates in 3 s |

### Findings (reported, not changed: no kinematics, mass or limit changes here)

1. **Drive wheels at rest.** At platform-sw `2ac4070` and at the rc.2 pin `19c62eb` (the MuJoCo model is the same at both) the drive wheel collision radius is 0.098 m, the loaded radius, on an axle
   0.098 m above `base_footprint` (platform-sw #164). On a floor the base settles 0.19 mm into the soft contact and pitches 0.14 degrees
   (bp000; bp050 0.17 mm and 0.20 degrees) onto the front castors. At the earlier pin `8e7a454` the radius was 0.100 m: the base rose
   1.82 mm and pitched 0.59 degrees. The rear castors never touch, so the swivel check covers the front pair only. The same geometry
   is in Gazebo, where the spawn height is 0.0 for the same reason.
2. **Gazebo friction.** At `2ac4070` and `19c62eb` the wheel and castor friction reach Gazebo as `mu1`/`mu2` tags (platform-sw #135). base_link's
   friction is still a `<surface>` block, which the URDF to SDF conversion drops (platform-sw #218). At `8e7a454` all of them were
   dropped.
3. **openarm base_link CoM.** openarm_description gives the arm base_link CoM at x +2.53 mm, z +0.03 mm in the base frame;
   openarm_mujoco gives the opposite signs. The link is welded to the lift carriage, so arm dynamics do not depend on it.
4. **Camera fields of view.** The base camera is the Gemini 336L on `base_camera_color_optical_frame` (the C9 `base` stream), with the
   vertical field of view of its RGB module from the Orbbec Gemini 330 Series Datasheet V1.6, Table 3-4-5: 68 degrees (94 horizontal,
   16:10, 1280 x 800, tolerance 3 degrees; page 19 of the PDF named in `engine_overrides.yaml`). The camera carries the sensor's
   `resolution` 1280 x 800, so a render at the model's own size keeps the 94 degree horizontal angle; a test checks both. Gazebo's
   Gemini sensor (platform-sw #53) is provisional, 1.047 rad horizontal at 640 x 480, and the legacy `camera_link` with its sensor is
   not 2.0 hardware: Gazebo and MuJoCo differ here on purpose, a declared difference. Head and wrist cameras use MuJoCo's 45 degrees until a datasheet is filed.

## The arms against openarm_mujoco

`simulation/tools/compare_openarm_mujoco.py` compiles both models and compares each arm in its base frame: joint ranges, damping,
frictionloss, armature, actuator gains and ranges, every body frame at the zero pose and eight seeded poses, masses, CoM, inertia
tensors, collision geom counts, the mimic constraint and the solver options. Joint ranges, dynamics, frames, masses, inertia tensors
and the mimic constraint agree. The differences (a test keeps this table equal to the tool's output):

- Actuator gains: this model uses the real driver's MIT gains, upstream its own simulator gains.
- Control ranges: upstream rounds the URDF limits to five digits; the gripper's upstream range reaches past the joint limit.
- Collision geoms: upstream splits link5 and the fingers into convex parts; this model has one mesh each (one hull).
- Base_link CoM sign (finding 3). Timestep 1/1500 s here, 1 ms upstream.

<!-- openarm_mujoco differences: begin -->
| Item | Where | This model | openarm_mujoco |
|---|---|---|---|
| actuator kp | openarm_left_joint1 | 70.0 | 230.0 |
| actuator kv | openarm_left_joint1 | 2.75 | 2.7 |
| actuator control range | openarm_left_joint1 | [-3.4907, 1.3963] | [-3.49066, 1.39626] |
| actuator kp | openarm_left_joint2 | 70.0 | 230.0 |
| actuator kv | openarm_left_joint2 | 2.5 | 2.7 |
| actuator kp | openarm_left_joint3 | 70.0 | 190.0 |
| actuator kv | openarm_left_joint3 | 2.0 | 2.2 |
| actuator kp | openarm_left_joint4 | 60.0 | 190.0 |
| actuator kv | openarm_left_joint4 | 2.0 | 2.2 |
| actuator control range | openarm_left_joint4 | [0.0, 2.4435] | [0.0, 2.44346] |
| actuator kp | openarm_left_joint5 | 10.0 | 30.0 |
| actuator kv | openarm_left_joint5 | 0.7 | 1.5 |
| actuator kp | openarm_left_joint6 | 10.0 | 30.0 |
| actuator kv | openarm_left_joint6 | 0.6 | 1.5 |
| actuator kp | openarm_left_joint7 | 10.0 | 30.0 |
| actuator kv | openarm_left_joint7 | 0.5 | 1.5 |
| actuator kp | openarm_left_finger_joint1 | 5.0 | 10.0 |
| actuator kv | openarm_left_finger_joint1 | 0.1 | 0.2 |
| actuator control range | openarm_left_finger_joint1 | [0.0, 0.7854] | [-0.4, 0.7854] |
| centre of mass in arm base frame, m | openarm_left_base_link / openarm_left_base_link | [0.002531, 0.025819, 2.7e-05] | [-0.002531, 0.025819, -2.7e-05] |
| collision geoms | openarm_left_link5 | 1 | 3 |
| actuator kp | openarm_right_joint1 | 70.0 | 230.0 |
| actuator kv | openarm_right_joint1 | 2.75 | 2.7 |
| actuator control range | openarm_right_joint1 | [-1.3963, 3.4907] | [-1.39626, 3.49066] |
| actuator kp | openarm_right_joint2 | 70.0 | 230.0 |
| actuator kv | openarm_right_joint2 | 2.5 | 2.7 |
| actuator kp | openarm_right_joint3 | 70.0 | 190.0 |
| actuator kv | openarm_right_joint3 | 2.0 | 2.2 |
| actuator kp | openarm_right_joint4 | 60.0 | 190.0 |
| actuator kv | openarm_right_joint4 | 2.0 | 2.2 |
| actuator control range | openarm_right_joint4 | [0.0, 2.4435] | [0.0, 2.44346] |
| actuator kp | openarm_right_joint5 | 10.0 | 30.0 |
| actuator kv | openarm_right_joint5 | 0.7 | 1.5 |
| actuator kp | openarm_right_joint6 | 10.0 | 30.0 |
| actuator kv | openarm_right_joint6 | 0.6 | 1.5 |
| actuator kp | openarm_right_joint7 | 10.0 | 30.0 |
| actuator kv | openarm_right_joint7 | 0.5 | 1.5 |
| actuator kp | openarm_right_finger_joint1 | 5.0 | 10.0 |
| actuator kv | openarm_right_finger_joint1 | 0.1 | 0.2 |
| actuator control range | openarm_right_finger_joint1 | [-0.7854, 0.0] | [-0.7854, 0.4] |
| centre of mass in arm base frame, m | openarm_right_base_link / openarm_right_base_link | [0.002531, -0.025819, 2.7e-05] | [-0.002531, -0.025819, -2.7e-05] |
| collision geoms | openarm_right_link5 | 1 | 3 |
| timestep s | option | 0.000667 | 0.001 |

270 items compared, 43 differ.
<!-- openarm_mujoco differences: end -->

## Isaac Sim

Status: **BLOCKED** (no GPU in CI or in the session that wrote this). BLOCKED is not PASS. What runs without a GPU: the import job
(`generate.py --isaac`), its tests, and the USD checker's self-test on a small USD built with usd-core.

On a machine with an NVIDIA GPU, Docker with the NVIDIA runtime, ROS 2 Jazzy and the pinned checkouts, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
.venv/bin/python simulation/tools/generate.py --isaac --config bp000 --platform-sw <pin checkout> --openarm-description <pin checkout> --openarm-mujoco <pin checkout> --out build/sim
```

```bash
chmod a+rwx build/sim/bp000/isaac   # the image runs as uid 1234 and writes the USD next to the job
```

```bash
docker run --rm --gpus all -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -v "$PWD":"$PWD" -w "$PWD" --entrypoint /isaac-sim/python.sh nvcr.io/nvidia/isaac-sim:5.1.0 simulation/tools/isaac_generate_usd.py --job build/sim/bp000/isaac/isaac_job.json
```

```bash
.venv/bin/python simulation/tools/check_usd.py --job build/sim/bp000/isaac/isaac_job.json --platform-sw <pin checkout> --openarm-description <pin checkout> --json build/sim/bp000/isaac/check_usd.json
```

The importer URDF uses absolute mesh paths under the checkouts, so the container must see them at the same paths: mount the
repository at its own path (`-v "$PWD":"$PWD"`, not `/work`), and keep the checkouts inside it or mount them at their paths too
(both seen on the first GPU run, #180). The script exits 1 on any result other than "written" (#181) and writes
`isaac_import_log.json` either way. If that log cannot be written (a job folder the container cannot write, which is why the
`chmod a+rwx` step is there), or any other error escapes, it also exits 1, and the result goes to stderr. `isaac_generate_usd.py` sets every importer setting of the job and
stops if the installed importer lacks one of `merge_fixed_joints`, `fix_base`, `import_inertia_tensor`, `self_collision`,
`parse_mimic`. It then writes drives (angular stiffness and damping per degree, as USD physics defines them) and armature, defines the
physics scene with 1500 steps per second and the job's gravity (Isaac Sim 5.1's importer writes none on the robot asset, #180;
more than one is an error), and records the expansion hash in the USD layer, which `check_usd.py` requires. `check_usd.py` re-expands from the pins, checks the job
belongs to that expansion, and compares links, frames, masses, CoM, inertias, joints, limits, drives, armature, mimic and the scene.
When several prims carry a link's name (the importer's payload repeats the root link one level down), the link is the one prim that
joints target; joint bodies are compared by full prim path.
For CI, set the repository variable `ISAAC_GPU_RUNNER` to a GPU runner label; the `isaac` job then runs there.

## Prior work

- Issue #58 (Manas) set the scope: MJCF from the xacro, actuators, cameras, a parity test at L1000, L1175, L1350 for bp000 and bp050.
  No comments or linked branches were on the issue on 15 Nov 2026.
- OpenRAL pull request 497 (merged 12 Nov 2026) generates a MuJoCo twin of this robot for navigation from a composed URDF. It was read
  for approach only. No file of it is used here; its licence could not be confirmed from the repository page.
- enactic/openarm_mujoco (Apache-2.0) is the comparison reference and the source of the solver values and mimic constraint values,
  copied as numbers. No file of it is copied or loaded into the generated model.
- PR #66 (sim dynamics, head `5adeba3`) provides the damping, friction and armature profile, the 750 Hz overlay and the 1/1500 s world. This work is
  stacked on it while it is not merged.

## Not verified

- Isaac Sim was not run: no USD exists, so `check_usd.py` has only run on its self-test USD. The importer API names and the
  `PhysxMimicJointAPI` attribute names and gearing sign are from the Isaac Sim 5.x documentation as recalled, not from a run.
- No value is measured. MuJoCo results say the model follows its parameters, not that it follows the robot.
- The lift and wheel servo gains are engine choices with a stated method, not actuator data. Wheel torque limits and castor bearing
  friction are unknown and not applied.
- Self collision is on in MuJoCo only (minus the SRDF's disabled pairs); Gazebo and Isaac keep it off, as before. Its cost, with no
  self contact in the motion, is 1 to 5 % of the steps per second on one core (four runs of `simulation/tools/self_collision_speed.py`
  on a Ryzen 9 8940HX, 6 and 7 Dec 2026: ratios 0.954 to 0.994). Repeat it when the Gym adds contacts.
- The anisotropic drive wheel friction of #135 cannot be represented; one coefficient (1.5) is used.
- Gazebo parity reads the SDF sdformat produces, not gz-sim's entity components or the physics engine: an SDF value that
  gz-physics ignores is not detected. Contact stiffness and damping (`kp`, `kd`) are not compared.
