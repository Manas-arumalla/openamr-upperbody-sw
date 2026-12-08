# SPDX-License-Identifier: MIT
"""Packages are found by the name their package.xml declares, not by the directory they are in (Om's review of #69: a checkout of
openarm_description in a differently named directory failed with "package 'openarm_description' not found"). The normalised
expansion names each package the same way, so the hash does not depend on directory names, and no locked hash changes."""
import subprocess

from openamr_sim import expand as ex


def test_a_checkout_in_a_differently_named_directory_expands_the_same(expansions, platform_sw, openarm_description, tmp_path):
    renamed = tmp_path / "oad_checkout_under_another_name"
    subprocess.run(["git", "clone", "--quiet", "--shared", "--no-checkout", str(openarm_description), str(renamed)], check=True)
    subprocess.run(["git", "-C", str(renamed), "checkout", "--quiet", ex.pins()["openarm_description"]], check=True)
    e = ex.expand("bp000", platform_sw, renamed)
    assert e.sha256 == expansions["bp000"].sha256
    assert "oad_checkout_under_another_name" not in e.text


def test_package_name_comes_from_package_xml(tmp_path):
    pkg = tmp_path / "some_directory"
    pkg.mkdir()
    (pkg / "package.xml").write_text('<?xml version="1.0"?><package format="3"><name>declared_name</name></package>')
    assert ex._package_name(pkg / "package.xml") == "declared_name"
