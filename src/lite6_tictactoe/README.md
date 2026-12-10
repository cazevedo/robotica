# lite6_tictactoe

The tic-tac-toe board of the Final Challenge and its marks, X and O: as Gazebo models, as files to
3D print for the real cell, and the node that puts them in the simulation.

`lab sim` and `lab sim-lite` start the board and the 9 marks for you: they appear a few seconds
after Gazebo opens, and the camera of the Gazebo window moves to look at the robot and the board.

## The board

**3 × 3 cells of 60 mm: a 180 mm × 180 mm grid**, on a plate of 200 mm × 200 mm × 4 mm. The grid
lines are 2 mm wide; on the printed plate they are grooves 1 mm deep, in the simulation dark
strips. Cells are named **a1 .. c3**: file a..c from the robot's left to its right, rank 1..3
from the robot outwards (b2 is the centre).

## The marks

Both marks have the **same handle: a cylinder of Ø 11 mm whose top is 25 mm above the board**.
The Lite gripper opens to 16 mm and closes on it, so one grasp serves both marks. Around the
handle, on the board, lies what tells them apart, **6 mm high**:

| Model | Shape | Mass (PLA, solid) |
|---|---|---|
| `mark_o` | a ring, Ø 40 mm outside, 6 mm wall, on a 2 mm floor that holds the handle | 9.0 g |
| `mark_x` | two bars 44 mm × 8 mm crossed at right angles, the handle at the crossing | 6.9 g |

**Grasping.** Tool vertical, `link_tcp` **17 mm above the surface** the mark stands on, gripper
open (`finger_joint1` = 0.0089), then closed (0). The fingertips reach about 6 mm beyond
`link_tcp`, so they are then 11 mm above the surface: 5 mm over the ring and the bars at any yaw
of the gripper, with 14 mm of handle between the fingers. Lower than about 15 mm, the fingertips
land on the ring or the bars and the gripper does not close. Closed on a handle, `finger_joint1`
stops at about 3.8 mm (0 means it closed on nothing), and the action still reports success: read
`/joint_states` to know whether a mark is held.

Measured in Gazebo (`lab sim`, 2026-12-10): X and O picked from the supply rows and placed on
a3, b1, b2, b3, c2, with no slip while lifted 63 mm, each put down within 0.5 mm of the cell
centre. Every cell and every supply place has an inverse kinematic solution with the tool
vertical at 17 mm and at 60 mm, the nearest joint limit 30° away.

## Where things are

| | World frame |
|---|---|
| Table | top at z = 1.015 |
| Robot base | (−0.2, −0.5, 1.021), yaw −90°: it faces −y, onto the table |
| Board | centre (−0.20, −0.74), playing surface at z = 1.019, yaw −90°: on the robot's axis, centre 0.24 m from the base axis, the grid from 0.15 m to 0.33 m |
| X supply | `x1` .. `x5`, on the table, a row 140 mm to the robot's left of the board centre line, 45 mm apart |
| O supply | `o1` .. `o4`, the same on the robot's right |

The board frame (model origin) is the centre of the grid on the playing surface: `x` from the
robot outwards, `y` to the robot's left, `z` up. Cell (file `i`, rank `j`), counted from 0, has
its centre at `x = (j − 1)·0.06`, `y = (1 − i)·0.06`. A mark's origin is the centre of its
underside, `z` up along the handle.

```bash
ros2 run lite6_tictactoe spawn_mark mark_x b2        # one more mark, on a cell
ros2 run lite6_tictactoe spawn_board --x -0.2 --y -0.74 --z 1.019 --yaw -1.5708   # another pose
```

`spawn_board` takes `--no-marks` and `--no-camera`. To try another pose, start the simulation
with `spawn_board:=false` (for example `lab sim-lite spawn_board:=false`) and run it by hand.

## Printing (real cell)

The files are in `print/`: `tictactoe_board.stl` (once), `mark_x.stl` (5), `mark_o.stl` (4), in
millimetres, each one closed solid, flat side down. See `print/README.md`.

## Changing a dimension

Every dimension is in `lite6_tictactoe/make_models.py`. Change it there, then regenerate the
models and the meshes, and `lab build`:

```bash
cd ~/dev_ws/src/lite6_tictactoe
python3 -m lite6_tictactoe.make_models models/
pip install manifold3d && python3 -m lite6_tictactoe.make_stl .
```

The tests in `test/` fail if a file and the generator disagree, or if the handle no longer fits
the gripper.
