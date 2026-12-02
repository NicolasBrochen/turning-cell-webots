"""Dual gripper of the mixed cell (UR12e on the Rollon CTU): the bent dual SCHUNK EGK 40 of the turning cell
(controllers/ur_tending/dual_gripper.py, imported: same bracket, housings, base jaws, TCPs) with stepped fingers on
gripper 1.

Why stepped fingers: at the lathe gripper 1 loads the Ø50 blank while gripper 2 unloads the turned part (Ø25 end,
collision radius 0.015); at the VF-1 gripper 2 loads that turned part while gripper 1 (empty since the lathe) must
unload the milled part, which is gripped by the same turned end. The EGK 40 stroke (6 mm per jaw) cannot cover both
Ø50 and Ø30, so each finger of gripper 1 carries two pad pairs:
  - outer pads at the finger tip (TCP 1, as in the turning cell): Ø50 blanks, the part end 10 mm inside the pads;
  - inner pads INNER_DX deeper (TCP 3 = "gripper 3" in the robot jobs, same fingers and devices as gripper 1):
    Ø30 turned ends (GRIP_R3); the outer pads then stay 6.5 mm clear of the Ø37 step of the part.
While gripping a blank with the outer pads, the inner pads are 10 mm behind the blank end face.
Gripper 2 is unchanged (Ø30, turned parts).

toolSlot frame: +y = flange normal (out of the flange), see dual_gripper.py.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ur_tending"))
import dual_gripper as _DG  # noqa: E402
from dual_gripper import (APEX_Y, BEND_LEN, BODY_L, FACE, FINGER_END, FINGER_T, FINGER_X0, GRIP_R, HOUSING,  # noqa: E402,F401
                          JAW_STROKE, JAW_Z0, PAD_GAP, PLATE_TOP, S, TCP_X, THETA, direction, finger_plate_z,
                          local_to_slot)

INNER_DX = 0.030                   # inner pads of gripper 1: this much deeper (towards the housing) than the outer pads
GRIP_R3 = 0.015                    # radius gripped by the inner pads (turned end of the part, collision radius)
PHYS = {1: 1, 2: 2, 3: 1}          # job gripper -> physical gripper (fingers, devices)


def finger_geometry(g, side):
    """Custom finger on a base jaw, open position (gripper local frame): adapter block, plate, pad(s).
    Gripper 1 gets a second (inner) pad pair for the Ø30 turned end."""
    geo = _DG.finger_geometry(g, side)
    if g == 1:
        z_in = GRIP_R3 + PAD_GAP                                # inner pad face (open)
        z_plate = finger_plate_z(1) - FINGER_T / 2              # inner face of the finger plate
        geo.append(("box", (0.02, 0.026, z_plate - z_in), (TCP_X - INNER_DX, 0, side * (z_in + z_plate) / 2), "pad"))
    return geo


def tcp_matrix(g):
    """4x4 pose of TCP g (1, 2 or 3 = inner pads of gripper 1) in the toolSlot frame (z = approach, x = finger axis)."""
    if g != 3:
        return _DG.tcp_matrix(g)
    T = _DG.tcp_matrix(1)
    return [[T[i][0], T[i][1], T[i][2], T[i][3] - INNER_DX * T[i][2]] for i in range(3)] + [[0, 0, 0, 1]]
