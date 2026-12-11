# SPDX-License-Identifier: MIT
"""The lock lives in this repository (simulation/digital_twin.lock.yaml, moved from openAMRobot/audits on 10 Dec 2026), and the
checks read its mirror (simulation/expansion_lock.yaml). The mirror must be generated from exactly this lock file: same SHA-256, and
the same entries (commit, configuration, profile, hash). A lock edited without regenerating the mirror, or a mirror edited by hand,
fails here."""
import copy
import hashlib

import yaml

from openamr_sim import expand as ex


def mismatches(lock, lock_sha256, mirror):
    out = []
    if mirror["lock"].get("sha256") != lock_sha256:
        out.append(f"mirror generated from lock {mirror['lock'].get('sha256')}, the lock file is {lock_sha256}")
    want = sorted((e["sha"], e["base_plate"], e["hardware_profile"], e["sha256"]) for e in lock["expansions"]["combined_model"])
    got = sorted((e["commit"], e["inputs"]["base_plate"], e["inputs"]["hardware_profile"], e["sha256"]) for e in mirror["entries"])
    if want != got:
        out.append(f"combined-model entries differ: {sorted(set(want) ^ set(got))[:4]}")
    want_b = sorted((b["sha"], b["sha256"]) for b in lock["expansions"].get("base_model", []))
    got_b = sorted((b["commit"], b["sha256"]) for b in mirror.get("base_model", []))
    if want_b != got_b:
        out.append(f"base-model entries differ: {sorted(set(want_b) ^ set(got_b))[:4]}")
    return out


def load():
    raw = ex.LOCK_FILE.read_bytes()
    return yaml.safe_load(raw), hashlib.sha256(raw).hexdigest(), ex.load_lock()


def test_the_mirror_is_generated_from_the_lock_in_this_repository():
    lock, digest, mirror = load()
    assert mirror["lock"]["repository"] == "openAMRobot/openamr-upperbody-sw"
    assert mirror["lock"]["file"] == "simulation/digital_twin.lock.yaml"
    assert not mismatches(lock, digest, mirror)


def test_a_changed_hash_is_caught():
    lock, digest, mirror = load()
    edited = copy.deepcopy(lock)
    edited["expansions"]["combined_model"][-1]["sha256"] = "0" * 64
    assert mismatches(edited, digest, mirror)
    assert mismatches(lock, "0" * 64, mirror)


def test_the_lock_holds_no_audit_records():
    """Only the model sections moved; the audit records (documents, repositories, ...) stay in audits."""
    lock, _, _ = load()
    assert set(lock) <= {"schema_version", "status", "title", "date", "note", "moved_from", "upstream", "configurations", "expansions"}
