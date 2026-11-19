"""Check generated fence placement against non-square map bounds."""

import math
import xml.etree.ElementTree as ET

import pytest

from sjtu_drone_bringup.pasture import fence_sdf


def test_panels_cover_each_side_and_colliders_close_the_corners(tmp_path):
    bounds = (2.5, 19.2, -6.0, 1.2)
    min_x, max_x, min_y, max_y = bounds
    mesh_path = tmp_path / 'fence.dae'
    model = ET.fromstring(fence_sdf(bounds, mesh_path)).find('model')
    assert model.findtext('static') == 'true'

    for name, start, end, fixed, along_x in (
        ('south', min_x, max_x, min_y, True),
        ('north', min_x, max_x, max_y, True),
        ('west', min_y, max_y, min_x, False),
        ('east', min_y, max_y, max_x, False),
    ):
        panels = [v for v in model.findall('link/visual') if v.attrib['name'].startswith(name)]
        edge = start
        axis = 0 if along_x else 1
        for panel in panels:
            x, y, z, roll, pitch, yaw = map(float, panel.findtext('pose').split())
            length, thickness, height = map(float, panel.findtext('geometry/mesh/scale').split())
            assert (x, y)[1 - axis] == pytest.approx(fixed)
            assert (x, y)[axis] - length / 2 == pytest.approx(edge)
            assert (z, roll, pitch) == (0, 0, 0)
            assert yaw == (0 if along_x else math.pi / 2)
            assert panel.findtext('geometry/mesh/uri') == mesh_path.as_uri()
            edge = (x, y)[axis] + length / 2
        assert edge == pytest.approx(end)
        collider = model.find(f'link/collision[@name="{name}"]')
        assert tuple(map(float, collider.findtext('geometry/box/size').split())) == pytest.approx(
            (end - start + thickness, thickness, height))
