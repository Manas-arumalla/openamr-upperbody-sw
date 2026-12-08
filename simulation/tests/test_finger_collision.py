# SPDX-License-Identifier: MIT
"""Finger collision (engine_overrides contact.finger_collision, option A of #111): each finger collides as openarm_mujoco's four
convex pieces, loaded from the pinned checkout and checked against their SHA-256 in sim_pins.yaml. The finger's URDF mesh stays as a
non-colliding reference geom, so parity still compares it with the URDF; the substitution is a declared difference.

The pieces must sit exactly where upstream puts them: their vertices, in the hand frame, are compared with upstream's model.
"""
import hashlib
import shutil

import mujoco
import numpy as np
import pytest

from openamr_sim import mjcf
from openamr_sim import parity
from openamr_sim.mjcf import load_yaml

PINS = load_yaml(mjcf.SIM_PINS)["finger_collision_pieces"]
TOL = parity.tolerances()


def colliding(m, body):
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] == body and (m.geom_contype[g] or m.geom_conaffinity[g])]


@pytest.mark.parametrize("name", ["bp000", "bp050"])
def test_pieces_replace_the_finger_hull(models, generated, overrides, name):
    m = models[name]
    condim = overrides["contact"]["finger_collision"]["condim"]
    assert len(PINS) == 4
    for link, spec in PINS.items():
        body = m.body(link).id
        pieces = [m.geom(f"{link}__finger_piece_{k}").id for k in range(len(spec["files"]))]
        assert sorted(colliding(m, body)) == sorted(pieces), link
        assert all(int(m.geom_condim[g]) == condim for g in pieces), link
        ref = m.geom(f"{link}__collision_0").id  # the URDF mesh, kept as a reference
        assert not (m.geom_contype[ref] or m.geom_conaffinity[ref])
    report = generated[name]["report"]["finger_collision"]
    assert sum(len(v) for v in report.values()) == 16


def test_pieces_are_the_pinned_files(generated):
    out = generated["bp000"]["dir"]
    for link, spec in PINS.items():
        for k, piece in enumerate(spec["files"]):
            copied = out / "meshes" / f"{link}__finger_piece_{k}.stl"
            assert hashlib.sha256(copied.read_bytes()).hexdigest() == piece["sha256"], copied.name


def test_pieces_sit_where_upstream_puts_them(models, openarm_mujoco):
    """Vertices of every piece in the hand frame (parent of the finger body), ours against upstream's, at the zero configuration."""
    up = mujoco.MjModel.from_xml_path(str(openarm_mujoco / "v2" / "openarm_bimanual.xml"))
    m = models["bp000"]
    d, ud = mujoco.MjData(m), mujoco.MjData(up)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_kinematics(up, ud)

    def in_parent(model, data, body):
        parent = model.body_parentid[body]
        R, p = data.xmat[parent].reshape(3, 3), data.xpos[parent]
        out = []
        for g in colliding(model, body):
            k = model.geom_dataid[g]
            v = model.mesh_vert[model.mesh_vertadr[k]:model.mesh_vertadr[k] + model.mesh_vertnum[k]].astype(float)
            world = v @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
            out.append((world - p) @ R)
        return sorted(out, key=lambda a: tuple(np.round(a.mean(0), 6)))

    worst = 0.0
    for link, spec in PINS.items():
        ours, theirs = in_parent(m, d, m.body(link).id), in_parent(up, ud, up.body(spec["upstream_body"]).id)
        assert len(ours) == len(theirs) == 4, link
        for a, b in zip(ours, theirs):
            assert a.shape == b.shape, link
            worst = max(worst, float(np.abs(a - b).max()))
    assert worst <= TOL["geometry_mesh_bounds"]["abs"], worst


def test_changed_piece_file_is_refused(expansions, openarm_mujoco, tmp_path):
    """A checkout whose piece differs from the pin stops the generator; the model is never written with it."""
    fake = tmp_path / "openarm_mujoco"
    first = next(iter(PINS.values()))["files"][0]["file"]
    for spec in PINS.values():
        for piece in spec["files"]:
            dst = fake / piece["file"]
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(openarm_mujoco / piece["file"], dst)
    with open(fake / first, "ab") as f:
        f.write(b"\0")
    with pytest.raises(ValueError, match="is not the pinned"):
        mjcf.generate(expansions["bp000"], tmp_path / "out", openarm_mujoco=fake)


def test_missing_checkout_is_blocked(expansions, tmp_path):
    with pytest.raises(RuntimeError, match="^BLOCKED"):
        mjcf.generate(expansions["bp000"], tmp_path / "out")


def test_wrong_piece_condim_fails_parity(generated, mesh_loader):
    m = mujoco.MjModel.from_xml_path(str(generated["bp000"]["xml"]))  # a fresh copy: the session model stays untouched
    link = next(iter(PINS))
    m.geom_condim[m.geom(f"{link}__finger_piece_0").id] = 3
    p = parity.MujocoParity(m, generated["bp000"]["expansion"].text)
    rep = p.run(parity.named_configurations(p.u), mesh_loader)
    assert any(f["parameter"] == "geometry.finger_piece" and "condim" in f["where"] for f in rep.failures), rep.failures[:5]
