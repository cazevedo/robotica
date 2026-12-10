"""
The printable meshes of the board and the marks, from the dimensions in make_models.py.

    pip install manifold3d                         # once; not in the lab image, not needed to run
    python3 -m lite6_tictactoe.make_stl .          # from the package folder

Writes, in millimetres (what slicers expect), each a single closed solid:

    print/tictactoe_board.stl     the 200 x 200 mm plate with the grid as grooves
    print/mark_x.stl, print/mark_o.stl
    models/mark_x/meshes/mark_x.stl, models/mark_o/meshes/mark_o.stl
                                  the same marks, as the visual meshes of the Gazebo models
"""
import math
import pathlib
import struct
import sys

from lite6_tictactoe import make_models as mm

SEGMENTS = 96           # facets around a full circle


def _solids():
    from manifold3d import Manifold, CrossSection   # only needed here

    def mm_(v):
        return v * 1000.0

    def cyl(d, h, z0=0.0):
        return Manifold.cylinder(mm_(h), mm_(d) / 2, mm_(d) / 2, SEGMENTS).translate((0, 0, mm_(z0)))

    grip = cyl(mm.GRIP_D, mm.GRIP_TOP)

    ring = (cyl(mm.O_D, mm.BASE_H) - cyl(mm.O_D - 2 * mm.O_WALL, mm.BASE_H, mm.O_FLOOR))
    mark_o = ring + grip

    bar = Manifold.cube((mm_(mm.X_LEN), mm_(mm.X_W), mm_(mm.BASE_H)), center=True).translate(
        (0, 0, mm_(mm.BASE_H) / 2))
    mark_x = bar.rotate((0, 0, 45)) + bar.rotate((0, 0, -45)) + grip

    grid = mm.CELLS * mm.CELL
    plate_side = grid + 2 * mm.BORDER
    board = Manifold.cube((mm_(plate_side), mm_(plate_side), mm_(mm.THICKNESS)), center=True).translate(
        (0, 0, -mm_(mm.THICKNESS) / 2))
    for off in mm.line_offsets():
        for size, pos in (((grid, mm.LINE_W), (0, off)), ((mm.LINE_W, grid), (off, 0))):
            groove = Manifold.cube((mm_(size[0]), mm_(size[1]), mm_(mm.LINE_DEPTH) * 2), center=True)
            board = board - groove.translate((mm_(pos[0]), mm_(pos[1]), 0))
    # The board's printable mesh sits on z = 0 (the slicer's bed); the model frame has the
    # playing surface at z = 0, so lift it by the thickness.
    board = board.translate((0, 0, mm_(mm.THICKNESS)))
    return {'tictactoe_board': board, 'mark_x': mark_x, 'mark_o': mark_o}


def stl_bytes(solid, name):
    mesh = solid.to_mesh()
    verts = mesh.vert_properties[:, :3]
    tris = mesh.tri_verts
    out = bytearray(f'lite6_tictactoe {name}, mm'.encode().ljust(80, b' '))
    out += struct.pack('<I', len(tris))
    for a, b, c in tris:
        p, q, r = verts[a], verts[b], verts[c]
        u = (q[0] - p[0], q[1] - p[1], q[2] - p[2])
        v = (r[0] - p[0], r[1] - p[1], r[2] - p[2])
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        ln = math.sqrt(sum(x * x for x in n)) or 1.0
        out += struct.pack('<12fH', n[0] / ln, n[1] / ln, n[2] / ln, *p, *q, *r, 0)
    return bytes(out)


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: python3 -m lite6_tictactoe.make_stl PACKAGE_DIR')
    root = pathlib.Path(sys.argv[1])
    for name, solid in _solids().items():
        assert solid.genus() == 0 and not solid.is_empty(), f'{name}: not one closed solid'
        data = stl_bytes(solid, name)
        targets = [root / 'print' / f'{name}.stl']
        if name.startswith('mark_'):
            targets.append(root / 'models' / name / 'meshes' / f'{name}.stl')
        for t in targets:
            t.parent.mkdir(parents=True, exist_ok=True)
            t.write_bytes(data)
            print(f'wrote {t}  ({solid.volume():.0f} mm^3)')


if __name__ == '__main__':
    main()
