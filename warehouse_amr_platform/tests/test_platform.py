"""What the asset check must catch, and what the render probe must report.

The failure mode this guards against is silence: a model with a negative principal moment loads and
simulates, and the only signal is a report like this one.
"""
from __future__ import annotations

import os

import pytest

from warehouse_amr_platform import asset_check

GOOD = """<mujoco>
  <worldbody>
    <body name="link_a"><inertial mass="2" pos="0 0 0" diaginertia="0.1 0.1 0.05"/><geom size=".1"/></body>
  </worldbody>
</mujoco>"""

BAD_MASS = """<mujoco><worldbody>
  <body name="zero_mass"><inertial mass="0" diaginertia="1 1 1"/><geom size=".1"/></body>
</worldbody></mujoco>"""

BAD_INERTIA = """<mujoco><worldbody>
  <body name="negative"><inertial mass="1" diaginertia="1 1 -2"/><geom size=".1"/></body>
</worldbody></mujoco>"""

BAD_TRIANGLE = """<mujoco><worldbody>
  <body name="triangle"><inertial mass="1" diaginertia="1 1 5"/><geom size=".1"/></body>
</worldbody></mujoco>"""

MISSING_MESH = """<mujoco><compiler meshdir="assets"/><asset><mesh file="ghost.stl"/></asset>
  <worldbody><body name="b"><inertial mass="1" diaginertia="1 1 1"/><geom size=".1"/></body></worldbody>
</mujoco>"""


def _write(tmp_path, name, text):
    p = tmp_path / name
    p.write_text(text, encoding='utf-8')
    return str(p)


def test_good_model_is_clean(tmp_path):
    report = asset_check.check(_write(tmp_path, 'good.xml', GOOD))
    assert report['summary']['problems'] == []
    assert report['summary']['bodies'] == 1
    eigs = report['bodies'][0]['inertia_eigs']
    assert eigs == sorted(eigs), 'principal moments must be sorted'


def test_zero_mass_is_flagged(tmp_path):
    report = asset_check.check(_write(tmp_path, 'm.xml', BAD_MASS))
    assert any('not positive' in p for p in report['summary']['problems'])


def test_negative_principal_moment_is_flagged(tmp_path):
    report = asset_check.check(_write(tmp_path, 'i.xml', BAD_INERTIA))
    assert any('positive definite' in p for p in report['summary']['problems'])


def test_triangle_inequality_is_flagged(tmp_path):
    report = asset_check.check(_write(tmp_path, 't.xml', BAD_TRIANGLE))
    assert any('triangle inequality' in p for p in report['summary']['problems'])


def test_missing_mesh_is_flagged(tmp_path):
    report = asset_check.check(_write(tmp_path, 'mesh.xml', MISSING_MESH))
    assert report['summary']['meshes_missing'] == ['ghost.stl']
    assert any('mesh file' in p for p in report['summary']['problems'])


def test_urdf_format_is_supported(tmp_path):
    urdf = """<robot name="r"><link name="l1"><inertial>
      <mass value="3"/><inertia ixx="0.02" iyy="0.02" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial></link></robot>"""
    report = asset_check.check(_write(tmp_path, 'r.urdf', urdf))
    assert report['summary']['format'] == 'urdf'
    assert report['summary']['bodies'] == 1
    assert report['bodies'][0]['condition'] == pytest.approx(2.0, rel=1e-6)


def test_markdown_renders_a_table(tmp_path):
    report = asset_check.check(_write(tmp_path, 'good.xml', GOOD))
    md = asset_check.to_markdown(report)
    assert '| body |' in md and 'link_a' in md


def test_depth_plane_matches_analytic_distance():
    """A depth buffer that is silently offset is worse than no depth buffer."""
    from warehouse_amr_platform import render_probe

    try:
        result = render_probe.plane_depth_check(distance=2.0, width=160, height=120)
    except Exception as exc:  # no GL context in this environment
        pytest.skip(f'rendering unavailable: {type(exc).__name__}')
    assert result['relative_error'] < 0.02, result


def test_intrinsics_are_consistent():
    mujoco = pytest.importorskip('mujoco')
    from warehouse_amr_platform import render_probe

    xml = """<mujoco><worldbody><camera name="c" pos="0 0 0" xyaxes="1 0 0 0 1 0" fovy="45"/></worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    intr = render_probe.intrinsics(model, 0, 640, 480)
    import math
    expected = 0.5 * 480 / math.tan(math.radians(22.5))   # fy = (H/2) / tan(fovy/2)
    assert intr['fx'] == pytest.approx(expected, rel=1e-3)
    assert intr['cx'] == 320 and intr['cy'] == 240
