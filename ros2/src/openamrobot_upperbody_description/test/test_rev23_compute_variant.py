# SPDX-License-Identifier: MIT
"""Hardware rev23 (data pack issue 2, 14 Dec 2026): the combined model declares compute_variant with default A.

The platform description (openamr-platform-sw robo_urdf.urdf.xacro, compute.xacro) reads the arg and adds the compute links:
A (default) compute_j401_link; B compute_thor_link, dcdc_ddr240_link and lower_panel_lwp01_link. This file checks what this
repository owns: the declaration and its default, and that the default expansion carries no option-B link, whatever the
platform pin. Geometry only; nothing here is a measurement.
"""
import re

from conftest import COMBINED, expand, read_text

OPTION_B_LINKS = {"compute_thor_link", "dcdc_ddr240_link", "lower_panel_lwp01_link"}


def test_combined_declares_compute_variant_with_default_a():
    found = re.findall(r'<xacro:arg name="compute_variant" default="([^"]*)"/>', read_text(COMBINED))
    assert found == ["A"]


def test_default_expansion_has_no_option_b_link():
    links = {e.get("name") for e in expand().findall("link")}
    assert not OPTION_B_LINKS & links, sorted(OPTION_B_LINKS & links)
