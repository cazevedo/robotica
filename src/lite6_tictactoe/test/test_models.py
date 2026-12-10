"""The board and the marks are the challenge's, the files agree with their generator, and the marks
can be grasped by the Lite gripper."""
import pathlib
import struct
import xml.etree.ElementTree as ET

import pytest

from lite6_tictactoe import make_models as mm
from lite6_tictactoe import spawn_board as sb

ROOT = pathlib.Path(__file__).resolve().parents[1]
GRIPPER_OPENING = 0.016         # m, Lite gripper
FINGERTIP_BEYOND_TCP = 0.006    # m, the fingertips reach about 6 mm beyond link_tcp (measured in Gazebo)
GRASP_TCP_HEIGHT = 0.017        # m, link_tcp above the board when grasping


def test_grid_is_3_by_3_cells_of_60_mm():
    assert mm.CELLS == 3
    assert mm.CELL == pytest.approx(0.060)
    assert mm.cell_centre(0, 0) == pytest.approx((-0.060, 0.060))
    assert mm.line_offsets() == pytest.approx([-0.030, 0.030])


def test_the_handle_fits_the_gripper_and_the_fingertips_clear_the_base():
    assert mm.GRIP_D < GRIPPER_OPENING - 0.004               # 2 mm or more each side
    fingertips = GRASP_TCP_HEIGHT - FINGERTIP_BEYOND_TCP
    assert fingertips > mm.BASE_H + 0.003                    # over the ring and the bars at any yaw
    assert mm.GRIP_TOP - fingertips > 0.010                  # and 10 mm or more of handle to hold


def test_the_marks_fit_a_cell():
    assert mm.O_D < mm.CELL - 0.015
    assert mm.X_LEN < mm.CELL - 0.015


@pytest.mark.parametrize('name', ['tictactoe_board', 'mark_x', 'mark_o'])
def test_the_installed_models_are_what_the_generator_produces(name):
    sdf, config = mm.models()[name]
    assert (ROOT / 'models' / name / 'model.sdf').read_text() == sdf, \
        'models/*/model.sdf is stale: python3 -m lite6_tictactoe.make_models models/'
    assert (ROOT / 'models' / name / 'model.config').read_text() == config


def _stl_bounds(path):
    d = path.read_bytes()
    n = struct.unpack('<I', d[80:84])[0]
    assert len(d) == 84 + 50 * n
    pts = [struct.unpack('<3f', d[84 + 50 * i + 12 + 12 * k: 84 + 50 * i + 24 + 12 * k])
           for i in range(n) for k in range(3)]
    return [(min(p[a] for p in pts), max(p[a] for p in pts)) for a in range(3)]


@pytest.mark.parametrize('name,size', [
    ('mark_o', (mm.O_D, mm.O_D, mm.GRIP_TOP)),
    ('mark_x', (None, None, mm.GRIP_TOP)),
    ('tictactoe_board', (mm.CELLS * mm.CELL + 2 * mm.BORDER,) * 2 + (mm.THICKNESS,)),
])
def test_the_printable_meshes_have_the_dimensions_in_mm(name, size):
    b = _stl_bounds(ROOT / 'print' / f'{name}.stl')
    assert b[2][0] == pytest.approx(0.0, abs=1e-3)           # on the print bed
    for axis, s in enumerate(size):
        if s is not None:
            assert b[axis][1] - b[axis][0] == pytest.approx(s * 1000, abs=0.05)
    if name.startswith('mark_'):
        assert (ROOT / 'models' / name / 'meshes' / f'{name}.stl').read_bytes() == \
            (ROOT / 'print' / f'{name}.stl').read_bytes()


def test_the_marks_have_a_few_grams_and_a_low_centre_of_mass():
    for name in sb.KINDS:
        m, zc, ixx, izz = mm.mass_properties(name)
        assert 0.003 < m < 0.015
        assert 0 < zc < mm.GRIP_TOP / 2
        assert ixx > 0 and izz > 0


def test_supply_is_5_x_and_4_o_off_the_board():
    s = sb.supply()
    assert sum(k == 'mark_x' for k, _, _ in s.values()) == 5
    assert sum(k == 'mark_o' for k, _, _ in s.values()) == 4
    plate_half = mm.CELLS * mm.CELL / 2 + mm.BORDER
    for kind, x, y in s.values():
        assert abs(y) - mm.O_D / 2 > plate_half              # clear of the plate
    names = sorted(s)
    assert names == ['o1', 'o2', 'o3', 'o4', 'x1', 'x2', 'x3', 'x4', 'x5']


def test_cells_parse():
    assert sb.parse_cell('a1') == (0, 0)
    assert sb.parse_cell('C3') == (2, 2)
    with pytest.raises(ValueError):
        sb.parse_cell('d1')
