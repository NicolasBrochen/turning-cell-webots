"""Layout of the mixed robotic cell (worlds/mixed_cell.wbt): single source of the positions shared by the world
generator (tools/gen_mixed_cell.py), the cell PLC (mixed_plc.py), the VF-1 controller (controllers/mixed_vf1), the
robot controller (controllers/mixed_robot) and the offline checker (tools/check_mixed_collisions.py).
No Webots import here.

World frame: x along the Rollon CTU rail (drive head at -x), y towards the machines, z up, origin on the floor at the
centre of the rail.
  * Rollon CTU 7th axis at the origin (rail frame = world frame), UR12e on its carriage, turned by pi in the robotSlot
    (base cable towards the energy chain, +y). Arm base at (q0, 0, MOUNT_Z), q0 = rail position in [-2.25, 2.25].
  * +y side: Haas VF-1 (left, -x) and Haas ST-20 (right, +x), fronts towards the rail. The ST-20 is turned by -pi/2:
    its facade faces -y, the spindle axis runs along world x (chuck towards -x, headstock towards the VF-1).
  * -y side: crate table (blanks + finished parts) opposite the VF-1 (same rail stop: the crate visit needs no rail
    move), UR control box and teach pendant near the drive head, operator access to the crate table (laser scanner).
Lathe geometry (chuck, door, turret...) comes from controllers/cell_plc/cell_plc.py and tools/gen_world.py (lathe
frame); VF-1 geometry from controllers/vf1_demo/vf1_layout.py (machine / table frames).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "vf1_demo"))
import vf1_layout as VL  # noqa: E402  (machine constants of the VF-1, no Webots import)

# ---------------------------------------------------------------- 7th axis + robot
RAIL_LIMITS = (-2.25, 2.25)           # rail motor limits (RollonCTU.proto)
RAIL_VMAX, RAIL_AMAX = 1.5, 3.0       # Rollon CTU data (m/s, m/s2)
RAIL_JMAX = 20.0                      # m/s3: jerk limit of the rail profile (S-curve, ramp time AMAX / JMAX = 0.15 s)
V_FREE = 0.8                          # m/s: free-space Cartesian moves in / out of a machine (the robot stretches the
                                      # duration if a joint would exceed its speed limit, see Tending.lin_joint_time)
MOUNT_Z = 0.215                       # robotSlot above the floor
SLOT_YAW = math.pi                    # UR12e turned by pi in the robotSlot (base cable towards the energy chain)

# ---------------------------------------------------------------- machines
LATHE = (1.80, 0.55, -math.pi / 2)    # ST-20 (DEF TOUR_A): x, y of the PROTO origin (facade plane, lathe x = 0), yaw
VF1 = (-1.40, 1.70, 0.0)              # VF-1 (DEF VF1): x, y of the PROTO origin (levelling pads centre), yaw
VF1_LOAD = (0.0, -0.203, 0.0)         # X, Y, Z of the VF-1 axes while the robot works in it (table forward, head up)
DOOR_OPEN = 0.4                       # VF-1 door stroke (each door)

# vice on the VF-1 table (table frame = HaasVF1.tableSlot, see vf1_layout.py): SCHUNK KSP3-F 100 with horizontal V
# top jaws (SchunkKSP3 jawType "hvee"), jaw stroke along table x, the part lies along table y (the jaw width, = axis of
# the V), turned end towards the door (-y); the Ø50 is centred by the two V (part axis = V axis)
VISE = dict(name="vise", prefix="vise ", x=0.0, y=-0.08, size="100", yaw=0.0)
VISE_PLATE = 0.120                    # riser base plate (plateThickness): part axis 1.08 m high, wrist clear of the door sill
VISE_JAW_TYPE = "hvee"
VISE_VEE_DEPTH = 0.020                # V depth (>= R / sqrt 2 = 17.7 mm: the Ø50 touches the flanks, not the mouth edges)
VISE_JAW_H = 0.050                    # top jaw height: V axis at JAW_H - VEE_DEPTH = 30 mm above the seat, part bottom
                                      # 5 mm above the seat (6 mm above the vice body), part top 5 mm above the jaws
VISE_JAW_T = 0.032                    # top jaw thickness (jawThickness): 12 mm of jaw behind the V apex
VISE_CLAMP_AT = 0.0035                # jaw position at contact (of 4 mm); open: flanks 2.5 mm (radially) off the part
VISE_CLAMP_W = 2 ** 0.5 * 0.05 - 2 * VISE_VEE_DEPTH   # jaw faces at contact: D sqrt 2 - 2 x V depth (SchunkKSP3)
OTS = dict(x=0.225, y=0.170)          # Renishaw OTS on the table (y moved back from 0.125: the head casting reaches 0.184 m in front of the spindle axis and hit the vice when setting short tools)

# ---------------------------------------------------------------- part (as in the turning cell: blank Ø50 x 90)
PART_L, PART_R = 0.09, 0.025
GRIP_FROM_BACK = 0.01                 # TCP 10 mm inside the gripped end
TURNED_R = 0.015                      # collision radius of the turned half (cell_plc: PBO radius after turning)


def ksp3():
    return VL.ksp3(VISE["size"])["key_positions"]


def vise_seat_z():
    """Top jaw seat above the table top (base plate + KSP3 seat)."""
    return VISE_PLATE + ksp3()["top_jaw_seat_z"]


def part_axis_z_in_vise():
    """Height of the part axis above the table top = axis of the horizontal V (SchunkKSP3 "hvee": upper edge of the V
    mouth flush with the jaw top)."""
    return vise_seat_z() + VISE_JAW_H - VISE_VEE_DEPTH


# part frame (as in the turning cell): z = part axis, raw Ø50 half z in [-0.045, 0], turned half z in [0, 0.045]
# (free end at +0.045). In the vice: part z -> table -y (turned end towards the door), part x -> up (flat face on top).
# The raw half is clamped over 28 mm only (the jaws are 54 mm wide): the turned end sticks out 62 mm in front of the
# jaws, so that the fingers of gripper 3 (inner pads, finger tips 52 mm from the part end) stay 10 mm clear of them.
JAW_W = 0.054
PART_IN_VISE = (0.0, -JAW_W / 2 - 0.062 + PART_L / 2, None)   # part origin (raw / turned junction) - vice centre


def part_in_table():
    """Part origin in the table frame (x, y, z)."""
    return (VISE["x"] + PART_IN_VISE[0], VISE["y"] + PART_IN_VISE[1], part_axis_z_in_vise())


PART_R_IN_TABLE = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]  # columns: part x = table +z, part y = table -x, part z = table -y


def table_top_world(X, Y):
    """World position of the table frame origin for machine X, Y (VF-1 yaw 0)."""
    return (VF1[0] + VL.TABLE_TOP_XY0[0] + X, VF1[1] + VL.TABLE_TOP_XY0[1] + Y, VL.TABLE_TOP)


def vise_world(X=VF1_LOAD[0], Y=VF1_LOAD[1]):
    t = table_top_world(X, Y)
    return (t[0] + VISE["x"], t[1] + VISE["y"], t[2])


# ---------------------------------------------------------------- crate table (opposite the VF-1, next to the rail)
# Low table close to the rail (the arm base is only 0.215 m above the floor: vertical picks need the flange 0.25 m
# above the TCP); KLT crates 600 x 400 with their long side along the rail, 12 cells (4 along x, 3 along y).
TABLE = (-1.25, -0.52, 0.50)          # centre (x, y), height of the top
TABLE_SIZE = (1.36, 0.46)
CRATES = {"BRUTS": (-1.56, -0.52), "FINIES": (-0.94, -0.52)}
CELL_X = (-0.18, -0.06, 0.06, 0.18)    # pitch 120 x 110 mm: >= 82 mm from the crate walls
CELL_Y = (-0.095, 0.0, 0.095)           # cell pitch tightened from 0.11 for the 220 mm Euro box (bracket vs long walls)
PART_Z = TABLE[2] + 0.0033 + PART_L / 2    # part centre in a crate cell (Euro box: inner floor 3 mm above the table)


def cell_xyz(crate, i):
    """Centre of the part in cell i (0..11) of a crate: i % 4 along x, i // 4 along y."""
    cx, cy = CRATES[crate]
    return [cx + CELL_X[i % 4], cy + CELL_Y[i // 4], PART_Z]


CONTROL_BOX = (-2.75, -0.75, math.pi)  # UR control box (front towards +y, the rail), near the drive head

# ---------------------------------------------------------------- rail stops (set by tools/optimize_mixed_motion.py)
Q_VF1 = -1.25                         # VF-1 + crates
Q_LATHE = 1.70                        # ST-20

# ---------------------------------------------------------------- robot programs (postures, approach frames)
# Gripper approach frames as in the turning cell (cell_plc.tool_x): the bent bracket puts the flange on the -m side of
# the approach a, the idle gripper points along m. Joint seeds / postures are in the arm base frame (UR12e turned by
# SLOT_YAW in the robotSlot); found by tools/optimize_mixed_motion.py and checked by tools/check_mixed_collisions.py.
LATHE_M_ANGLE = math.radians(120)     # idle gripper in the lathe (lathe x-z plane, from lathe +x): back of the machine, up
LATHE_OUT = (0.36, 0.25)              # retreat point: lathe x (in front of the facade), height above the spindle axis
LATHE_PRE = 0.08                      # pre-insertion / extraction distance along the spindle axis
VF1_M_ANGLE = math.radians(90)        # idle gripper in the VF-1 (world x-z plane, from world +x): up
VF1_PRE = 0.08                        # insertion / extraction along the part axis (raw end 30 mm clear of the jaws)
VF1_OUT = (0.42, 0.20)                # retreat point: back from the pre point (world -y), up; outside the door sweep
CRATE_UP = 0.26                       # clearance above the crate cells for the vertical moves
CRATE_M_ANGLE = math.radians(-90)     # idle gripper at the crates (Euro box 220 mm high: -90 deg keeps the bracket clear of the
                                      # rims; -60 deg collided on the edge cells)
Q_TRANSPORT = [-1.037, -1.234, -1.442, 0.115, -0.595, -2.030]   # folded arm while the carriage moves
SEEDS = {("L", 1): [1.407, -1.158, -1.542, 0.765, 2.427, -2.925],
         ("L", 2): [1.407, -1.158, -1.542, 0.765, 2.427, 0.217],
         ("V", 2): [-1.684, -2.181, 1.535, -0.142, 1.491, 1.651],
         ("V", 3): [-1.684, -2.181, 1.535, -0.142, 1.491, -1.490]}
CRATE_SEEDS = {1: [-1.104, -1.320, -1.681, -0.927, 1.611, -1.611],
               3: [-1.104, -1.320, -1.681, -0.927, 1.611, 1.530]}

# ---------------------------------------------------------------- guarding, operator access, laser scanner
GUARD_Y = -1.45                       # guard line on the operator side
GUARD_X = (-3.35, 4.35)               # side guards
ACCESS_X = (-1.85, -0.65)               # operator access to the crate table (no panel), watched by the laser scanner
SCAN_POS = (TABLE[0], TABLE[1] - TABLE_SIZE[1] / 2 - 0.06, 0.18)   # floor scanner under the table edge, facing -y
SCAN_PROT = (ACCESS_X[0] - 0.3, ACCESS_X[1] + 0.3, GUARD_Y - 0.35, SCAN_POS[1])   # x0, x1, y0, y1
SCAN_WARN = (ACCESS_X[0] - 0.6, ACCESS_X[1] + 0.6, GUARD_Y - 1.15, GUARD_Y - 0.35)
CABINET = (-3.75, -0.55, -math.pi / 2)         # control cabinet (Rittal TS 8): x, y of its footprint centre, yaw (door towards -x, outside the guard)
TOWER = (-3.0, -1.30, 2.20)               # signal tower (Werma KombiSIGN 71): x, y of its mast, z of its foot (outside the scanner fields)
OPERATOR_HOME = (3.0, -3.2)
OPERATOR_TABLE = (TABLE[0], TABLE[1] - TABLE_SIZE[1] / 2 - 0.42)
