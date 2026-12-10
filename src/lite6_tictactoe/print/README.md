# Printing the tic-tac-toe set

Each part comes as `.stl` (to slice) and `.step` (exact geometry, to open in FreeCAD, Fusion or
Onshape and measure).

| Part | How many | Size (mm) | Notes |
|---|---|---|---|
| `tictactoe_board` | 1 | 200 × 200 × 4 | grid lines as grooves 2 mm wide, 1 mm deep, on top; needs a bed of 200 mm or more |
| `mark_x` | 5 | 41 × 41 × 25 (two 50 × 8 mm bars, crossed, and a Ø 25 cylinder) | one colour |
| `mark_o` | 4 | Ø 25 × 25, Ø 15 bore | another colour |

Units are millimetres; every part lies flat side down, no supports needed. PLA, 0.2 mm layers,
3 walls and about 20 % infill are enough.

What must hold after printing, because the grasp depends on it:

- **gripped cylinder Ø 25 mm** (X and O): the gripper holds 25 mm and not 11 mm;
- **X's bars at most 6 mm high**: the fingertips pass 5 mm above them;
- **top 25 mm** above the underside.

The files are generated with build123d by `lite6_tictactoe/make_cad.py` from the dimensions in
`lite6_tictactoe/make_models.py`: change a dimension there, not in a CAD tool, so that the
simulation and the print stay the same.
