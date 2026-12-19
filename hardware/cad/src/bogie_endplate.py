"""
ARC — Clean-Sheet Bogie 3.0 (desert-hardened unibody PA-CF endplates)
=================================================================================
One 5.0 mm PA-CF plate per side, outline = convex hull of the four functional
hard-points (front/rear top wheels, bottom teardrop lobe, axle hub, crossbeam
keyway). Authored for the RIGHT (+X) side and mirrored about YZ for the left.

Desert revisions (v3):
  * DRIVE-WHEEL FIX — the v2 hub ran through the wheel's own bearings, so the
    wheel free-wheeled and the N20 shaft carried the rail load. Now a 688-2RS
    in the plate carries the hub; the hub is pressed + Ø2 pinned into a lip-less
    Delrin wheel; the N20 transmits torque only.
  * Sealing — 684-2RS / 688-2RS / MR105-2RS everywhere, NBR TC 8x12x3 lip seal
    on the drive hub, TPU grommets on every motor wire exit, fully enclosed 25GA
    with an EPDM-gasketed rear cap.
  * Rail wipers — nylon brush packs ahead of / behind the top wheels sweep sand
    off the rail before the V-wheels reach it.
  * Detail — real bearings (2RS seal recesses), V-wheels with 2x MR105 + lip,
    stepped N20 / 25GA bodies with D-flat shafts, socket-head ISO screws,
    chamfered nuts, engraved plate identity.
"""

from __future__ import annotations

import math

from build123d import (
    Align,
    Axis,
    BuildSketch,
    Circle,
    Cone,
    Locations,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    RegularPolygon,
    Rot,
    Text,
    extrude,
    fillet,
    make_hull,
)

from . import datums as D
from .primitives import (Part, ball_bearing_x, box, cyl_x, cyl_z, hex_nut_x, mirror_x,
                         screw_x, screw_z_down, single_solid)

C_PACF = (0.13, 0.13, 0.15)
C_DELRIN = (0.04, 0.04, 0.04)
C_STEEL = (0.78, 0.78, 0.80)
C_BRG = (0.62, 0.64, 0.68)
C_MOTOR = (0.70, 0.70, 0.72)
C_GEAR = (0.85, 0.75, 0.40)
C_TPU = (0.85, 0.40, 0.10)
C_NBR = (0.08, 0.08, 0.08)
C_BRISTLE = (0.95, 0.85, 0.20)
C_ASA = (0.93, 0.93, 0.90)
C_SWITCH = (0.10, 0.10, 0.12)

XI, XO = D.PLATE_X_IN, D.PLATE_X_OUT
WTY, WTZ = D.WHEEL_TOP_Y, D.WHEEL_TOP_Z
WBY, WBZ = D.WHEEL_BOT_Y, D.WHEEL_BOT_Z
AY, AZ = D.AXLE_Y, D.AXLE_Z
BY, BZ = D.BEAM_Y, D.BEAM_Z
ECC_Y = WBY + D.ECC_THROW          # eccentric boss axis (neutral cam)
WXC = (D.WHEEL_X_IN + D.WHEEL_X_OUT) / 2

LIGHTENING = [(24.0, 0.0, 6.0), (-24.0, 0.0, 6.0), (0.0, -18.0, 7.0)]
GA25_SCREW_R, GA25_SCREW_ANG = 17.5, (90.0, 210.0, 330.0)
CAP_SCREW_R, CAP_SCREW_ANG = 9.5, (90.0, 270.0)
N20_SCREW_DY = 10.5                # N20 cap screws sit fore/aft of the hub axis
N20_CAP_D = 27.0
WIPER_PIN = (66.0, -11.0)          # |Y|, Z of the wiper anti-rotation pin (inside the arm, above the rail)
PIN_DRIVE_X = D.PIN_DRIVE_X        # Ø2 dowel through drive wheel + hub

GA25_BOSS_HOLE = 7.5
GA25_FLANGE_D = 2 * D.PLATE_R_AXLE
GA25_FLANGE_T = 3.0
GA25_TUBE_OD = 28.0
GA25_CAVITY_D = 23.6
GA25_BULK_X0 = 203.0
GA25_FACE_SCREW_DY = 8.5
GA25_CB_DEPTH = 2.0
GA25_COLLAR_X0, GA25_SLEEVE_END = 252.0, 262.0
GA25_CAP_X0 = GA25_SLEEVE_END + 0.8          # EPDM gasket 0.8 mm under the cap
GA25_CAP_T = 8.0             # v4: was 4; deeper terminal chamber, screws in 4 mm counterbores
GA25_CAP_SEAT = 4.0          # cap-screw seat depth from the cap's inner face (screws unchanged)
GA25_CAP_RECESS = 6.0        # terminal / wire chamber depth (was 2: 1.8 mm behind the tabs)
GA25_CAP_SCREW_R = 15.5
CAP_FLANGE_D = 26.0
N20_END_BELL = D.N20_FACE_X + D.N20_GEAR_L + D.N20_MOTOR_L + D.N20_CAP_L       # 208.5 back of the motor
N20_BODY_END = N20_END_BELL          # v5: open rear flush with the end bell (the encoder board sits behind it)
N20_GASKET_T = 0.8
N20_CS_END = 212.8                   # cap-screw seat (two M3x45, both tapped into the plate)
# v5 encoder cap: the Hall board (19 x 12, Robu drawing) overhangs the motor toward +Z, so the cap and the
# clamshell's rear flange are a "tombstone": the Ø27 barrel plus a lobe over the board.
N20_ENC_X0 = N20_END_BELL + D.N20_ENC_GAP                                        # 209.5 board front
N20_ENC_X1 = N20_ENC_X0 + D.N20_ENC_PCB_T                                        # 210.5 board back
N20_CONN_X1 = N20_ENC_X1 + D.N20_ENC_CONN[2]                                     # 214.8 header back
N20_PLUG_X1 = N20_CONN_X1 + D.N20_ENC_PLUG_L                                     # 216.8 mated plug
N20_MAG_X1 = N20_ENC_X1 + D.N20_ENC_MAG_L                                        # 213.5 back of the magnet disc
N20_ENC_CLR, N20_HOOD_WALL = 1.1, 1.3
_n20_board_top = -D.N20_H / 2 + D.N20_ENC_H                                     # 14.0 (Robu drawing: 19 tall)
_n20_plug_z = (D.N20_ENC_CONN_Z - D.N20_ENC_CONN[1] / 2, D.N20_ENC_CONN_Z + D.N20_ENC_CONN[1] / 2)
# board section: |dY| <= 7.1, dZ -6.1 .. 1.1 mm above the board (15.1)
N20_CHAMBER = (D.N20_ENC_W / 2 + N20_ENC_CLR, -D.N20_H / 2 - N20_ENC_CLR, _n20_board_top + N20_ENC_CLR)
# plug section (behind the board): 1.1 mm round the 6-pin plug
N20_CHAMBER_B = (D.N20_ENC_CONN[0] / 2 + N20_ENC_CLR, _n20_plug_z[0] - N20_ENC_CLR, _n20_plug_z[1] + N20_ENC_CLR)
# lobe: |dY| <= 8.4, 1.3 mm walls round the chamber
N20_HOOD = (N20_CHAMBER[0] + N20_HOOD_WALL, max(N20_CHAMBER[2], N20_CHAMBER_B[2]) + N20_HOOD_WALL)
N20_CAP_X0 = N20_BODY_END + N20_GASKET_T                                         # 209.3
N20_CHAMBER_X1 = N20_PLUG_X1 + 0.5                                               # 217.3
N20_CAP_WALL = 2.5
N20_CAP_END = N20_CHAMBER_X1 + N20_CAP_WALL                                      # 219.8 outer face
N20_MAG_POCKET_X1 = N20_CAP_X0 + D.N20_CAP_MAG_POCKET_DEPTH                        # 217.3: 2.5 mm back wall left (flush with the plug chamber)
N20_LEAD_Z = D.N20_ENC_CONN_Z        # the lead leaves the plug straight back, through the grommet
N20_GROMMET_HOLE = D.N20_ENC_LEAD_D + 2.3                                        # 6.6
N20_FLANGE_L = 3.0                   # clamshell's tombstone rear flange
N20_HUB_GRUB_X = D.N20_FACE_X - 0.5 - 2.0       # 180.0: hub grub, reached through the port
GA25_PORT_X = (D.COUPLER_X0 + 5.0, D.COUPLER_X1 - 3.5)   # over the two coupler grubs
PORT_D, PLUG_D = 4.0, 3.9                         # M4 access port (thread major) + sealing set screw


def _hood_prism(x0, x1, y, z):
    """Tombstone section along X: Ø27 barrel round the motor axis + a lobe over the encoder board."""
    hw, top = N20_HOOD
    with BuildSketch(Plane.YZ.offset(x0)) as sk:
        with Locations((y, z)):
            Circle(N20_CAP_D / 2)
        with Locations((y, z + top / 2)):
            RectangleRounded(2 * hw, top, 2.0)
        make_hull()
    return extrude(sk.sketch, x1 - x0)


def _chamber_prism(x0, x1, y, z, section=None):
    hw, z0, z1 = section or N20_CHAMBER
    with BuildSketch(Plane.YZ.offset(x0)) as sk:
        with Locations((y, z + (z0 + z1) / 2)):
            RectangleRounded(2 * hw, z1 - z0, 0.5)
    return extrude(sk.sketch, x1 - x0)


def _pts(r, angs):
    return [(AY + r * math.cos(math.radians(a)), AZ + r * math.sin(math.radians(a))) for a in angs]


# --------------------------------------------------------------------------
# Endplate
# --------------------------------------------------------------------------
def endplate(side: int, proto_slot: bool = False, eggs: bool = True):
    with BuildSketch(Plane.YZ.offset(XI)) as sk:
        with Locations((-WTY, WTZ), (WTY, WTZ)):
            Circle(D.PLATE_R_WHEEL)
        with Locations((WBY, WBZ)):
            Circle(D.PLATE_R_LOBE)
        with Locations((AY, AZ)):
            Circle(D.PLATE_R_AXLE)
        with Locations((BY, BZ)):
            Circle(D.PLATE_R_BEAM)
        make_hull()
    plate = extrude(sk.sketch, D.PLATE_T)
    rims = plate.edges().group_by(Axis.X)
    plate = fillet(rims[0] + rims[-1], 0.8)
    for sy in (-1, 1):                                                            # ears for the wiper screws
        r, yf = D.WIPER_EAR_R, sy * D.WIPER_FIX_Y                                 # (added before any hole is cut)
        plate += box(XI, XO, sy * (D.WIPER_ARM_Y_IN - 1.0), yf, WTZ - r, WTZ + r) + cyl_x(2 * r, XI, XO, yf, WTZ)

    boss = cyl_x(2 * D.PLATE_R_BEAM - 1.0, XO, XO + D.KEY_BOSS_T, BY, BZ)
    plate += fillet(boss.edges().group_by(Axis.X)[-1], 1.0)
    k = D.KEY_POCKET_W / 2
    plate -= box(XI - D.EPS, XO, BY - k, BY + k, BZ - k, BZ + k)
    plate -= cyl_x(5.5, XO - D.EPS, XO + D.KEY_BOSS_T + D.EPS, BY, BZ)

    plate -= cyl_x(D.BRG_OD + D.PRESS, XI - D.EPS, XI + D.BRG_W, AY, AZ)          # 684-2RS seat
    plate -= cyl_x(6.0, XI, XO + D.EPS, AY, AZ)

    plate -= cyl_x(D.BRG688_OD + D.PRESS, XI - D.EPS, XO + D.EPS, -WTY, WTZ)    # 688-2RS seat
    plate -= cyl_x(5.3, XI - D.EPS, XO + D.EPS, WTY, WTZ)
    if proto_slot:      # proto: vertical slot for the M5 screw instead of the eccentric boss hole
        z_hi = WBZ + D.PROTO_BOT_SLOT_ABOVE
        z_lo = z_hi - D.PROTO_BOT_SLOT_TRAVEL
        r = D.PROTO_BOT_SLOT_W / 2
        plate -= box(XI - D.EPS, XO + D.EPS, WBY - r, WBY + r, z_lo, z_hi)
        for zc in (z_lo, z_hi):
            plate -= cyl_x(D.PROTO_BOT_SLOT_W, XI - D.EPS, XO + D.EPS, WBY, zc)
        # adjuster: M3 grub from the bottom edge up into the slot pushes the screw to the top (10 Dec 2026)
        plate -= cyl_z(D.PROTO_BOT_ADJ_D, WBZ - D.PLATE_R_LOBE - 1.0, z_lo, (XI + XO) / 2, WBY)
    else:
        plate -= cyl_x(7.3, XI - D.EPS, XO + D.EPS, ECC_Y, WBZ)

    for y, z, r in LIGHTENING:
        plate -= cyl_x(2 * r, XI - D.EPS, XO + D.EPS, y, z)

    # N20 cap: both screws tapped in the plate (v5.1: the wipers no longer share the front one)
    for dy in (-N20_SCREW_DY, N20_SCREW_DY):
        plate -= cyl_x(3.0, XI - D.EPS, XO + D.EPS, -WTY + dy, WTZ)
    for sy in (-1, 1):
        plate -= cyl_x(3.4, XI - D.EPS, XO + D.EPS, sy * D.WIPER_FIX_Y, WTZ)      # wiper's own screw
        plate -= cyl_x(3.1, XI - D.EPS, XI + 3.0, sy * WIPER_PIN[0], WIPER_PIN[1])  # wiper pin
    r, angs = (GA25_SCREW_R, GA25_SCREW_ANG) if side > 0 else (CAP_SCREW_R, CAP_SCREW_ANG)
    for y, z in _pts(r, angs):
        plate -= cyl_x(3.0, XI + 1.0, XO + D.EPS, y, z)
    if eggs:
        plate -= camel()
    return plate


# Easter egg: camel outline (one hump, 4 legs, head), unit length, nose at +u. 19 points.
CAMEL_PTS = [(-5.0, -4.0), (-4.2, -4.0), (-3.8, -1.8), (-3.4, -4.0), (-2.6, -4.0), (-2.6, 0.0), (1.6, 0.0),
             (1.6, -4.0), (2.4, -4.0), (2.8, -1.8), (3.2, -4.0), (4.0, -4.0), (5.0, 3.0), (6.5, 3.0), (6.5, 4.0),
             (5.0, 4.8), (3.6, 2.2), (-0.8, 5.4), (-5.5, 1.5)]


def camel():
    """0.3 mm deep camel on the INNER face (XI), readable from inside the carriage. Right-hand plate coordinates."""
    k = D.EGG_CAMEL_L / 12.0
    y, z = D.EGG_CAMEL_YZ
    pl = Plane(origin=(XI, y, z), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))
    with BuildSketch(pl) as sk:
        Polygon(*[(u * k, v * k) for u, v in CAMEL_PTS], align=None)
    return extrude(sk.sketch, -D.EGG_DEPTH)


def engrave(plate, side: int):
    """0.4 mm deep identity text on the OUTER face, readable from outside."""
    x = side * XO
    pl = Plane(origin=(x, 0.0, -31.0), x_dir=(0, side, 0), z_dir=(side, 0, 0))
    with BuildSketch(pl) as sk:
        Text("ARC " + ("R" if side > 0 else "L"), 5.0)
    return plate - extrude(sk.sketch, -0.4)


# --------------------------------------------------------------------------
# Wheels & bearings
# --------------------------------------------------------------------------
def vwheel_body(y, z, lip=True, solid=False):
    """Delrin mini V-wheel: Ø15.23 crown (VWHEEL_CROWN_W wide) with 45° flanks down to the faces
    (they seat on the V-slot chamfers), Ø10 bearing pockets with a Ø8 centre lip (idlers) or
    plain Ø10 bore (driven adapter wheel). solid=True (proto drive wheel): no bearing pocket at all."""
    r_peak = D.VWHEEL_OD / 2
    r_hub = r_peak - D.VWHEEL_V_DEPTH
    c = D.VWHEEL_CROWN_W / 2
    w = cyl_x(2 * r_peak, WXC - c, WXC + c, y, z)
    for ry, sx in ((90, 1), (-90, -1)):
        w += Pos(WXC + sx * c, y, z) * Rot(0, ry, 0) * Cone(r_peak, r_hub, D.VWHEEL_V_DEPTH,
                                                             align=(Align.CENTER, Align.CENTER, Align.MIN))
    if not solid:
        w -= cyl_x(D.MR105_OD + D.PRESS, D.WHEEL_X_IN - D.EPS, D.WHEEL_X_OUT + D.EPS, y, z)
    if lip:
        x0 = D.WHEEL_X_IN + D.MR105_W
        w += cyl_x(D.MR105_OD + D.PRESS + 0.2, x0, x0 + 0.8, y, z) - cyl_x(8.0, x0 - 1, x0 + 2, y, z)
    return w


def mr105_pair(y, z):
    a = ball_bearing_x(D.MR105_OD, D.MR105_ID, D.MR105_W, D.WHEEL_X_IN, y, z)
    b = ball_bearing_x(D.MR105_OD, D.MR105_ID, D.MR105_W, D.WHEEL_X_OUT - D.MR105_W, y, z)
    return a, b


def spacer_6mm(y, z):
    return cyl_x(D.VWHEEL_SPACER_OD, D.WHEEL_X_OUT, XI, y, z) - cyl_x(5.2, D.WHEEL_X_OUT - D.EPS, XI + D.EPS, y, z)


ECC_STUB_X0 = D.WHEEL_X_IN + 0.2                 # stub ends 0.2 inside the bearing: the washer clamps the race
ECC_END_X = XO + D.ECC_THREAD_L                  # 180.5 outer end face (hex socket)
ECC_WASHER_T = 0.8


def eccentric_axle():
    """v5 eccentric AXLE (stainless, turned on two centres: drawing ARC-M-01). Wheel side: Ø5 stub through both
    MR105s + Ø7 shoulder on the inner race, on the wheel axis. Plate: Ø9.6 flange on the inner face, Ø7.15 boss
    3 mm into the plate, then a Ø4.4 thread relief to the outer face, on the boss axis (0.79 throw). Outside:
    M6 thread for the lock nut (it always lands on the plate, never on a step), 3 mm hex socket in the end face.
    Turned from outside the plate, with the robot on the rails; the wheel screw inside is never touched."""
    e = cyl_x(D.MR105_ID - 0.01, ECC_STUB_X0, D.WHEEL_X_OUT, WBY, WBZ)
    e += cyl_x(D.ECC_SHOULDER_D, D.WHEEL_X_OUT, D.WHEEL_X_OUT + D.ECC_SHOULDER_T, WBY, WBZ)
    e += cyl_x(D.ECC_FLANGE_D, D.WHEEL_X_OUT + D.ECC_SHOULDER_T, XI, ECC_Y, WBZ)
    e += cyl_x(D.ECC_BOSS_D, XI, XI + D.ECC_BOSS_L, ECC_Y, WBZ)
    e += cyl_x(D.ECC_RELIEF_D, XI + D.ECC_BOSS_L, XO, ECC_Y, WBZ)                    # thread relief, in the plate
    e += cyl_x(D.ECC_THREAD_D, XO, ECC_END_X, ECC_Y, WBZ)
    e -= cyl_x(3.0, ECC_STUB_X0 - D.EPS, ECC_STUB_X0 + 7.0, WBY, WBZ)                 # M3 tap for the wheel screw
    r_hex = D.ECC_SOCKET_AF / 2 / math.cos(math.radians(30))
    e -= Pos(ECC_END_X - D.ECC_SOCKET_DEPTH, ECC_Y, WBZ) * Rot(0, 90, 0) * extrude(
        RegularPolygon(r_hex, 6), D.ECC_SOCKET_DEPTH + D.EPS)                         # 3 mm hex socket
    # Index line on the end face, pointing at the throw (wheel axis): shows the cam position from outside
    e -= box(ECC_END_X - 0.3, ECC_END_X + D.EPS, ECC_Y - 2.9, ECC_Y - 2.0, WBZ - 0.25, WBZ + 0.25)
    return e


def ecc_locknut():
    return hex_nut_x(D.ECC_NUT_AF, D.ECC_NUT_T, D.ECC_THREAD_D, XO, ECC_Y, WBZ)


def ecc_washer():
    x1 = D.WHEEL_X_IN
    return cyl_x(8.0, x1 - ECC_WASHER_T, x1, WBY, WBZ) - cyl_x(3.2, x1 - 1, x1 + 1, WBY, WBZ)


def proto_bottom_stack(side: int = 1):
    """Proto bottom wheel, no eccentric axle: the owned kit's M5 x 25 screw (head inboard of the wheel, on the
    inner bearing race) through the wheel, the 6 mm spacer and the plate's vertical slot, nyloc nut outside.
    Returns (spacer, bolt, nut) on the right side (side=+1) or mirrored (side=-1)."""
    head_seat = D.WHEEL_X_IN - 0.05
    sp = spacer_6mm(WBY, WBZ)
    bolt = screw_x("M5", WBY, WBZ, head_seat, D.PROTO_BOT_BOLT_L, toward=+1)
    nut = hex_nut_x(D.PROTO_NUT_AF, D.PROTO_NUT_T, 5.0, XO, WBY, WBZ)
    if side < 0:
        sp, bolt, nut = mirror_x(sp), mirror_x(bolt), mirror_x(nut)
    return sp, bolt, nut


def proto_endplate(side: int, eggs: bool = True):
    """Same plate as the core endplate (engraving included), the eccentric boss hole replaced by the slot."""
    shp = single_solid(endplate(side, proto_slot=True, eggs=eggs), "proto_endplate")
    if side < 0:
        shp = mirror_x(shp)
    return single_solid(engrave(shp, side), "proto_endplate")


def proto_drive_wheel():
    """Proto one-piece printed drive wheel (PETG), replacing the Delrin wheel, the machined hub and the Ø2 dowel.
    Wheel: the same V profile and position as vwheel_body (same VWHEEL_* datums, so the rolling diameter and the
    firmware's wheel model do not change), solid: no bearing pockets, no lip. Hub, from the wheel's outer face out
    (same as n20_drive_hub_right): Ø11 shoulder to PLATE_X_IN, Ø8 journal through the 688 to x_end.
    Bore: D-shaped, N20_SHAFT_L deep from x_end, a copy of the N20 shaft (Ø3, flat N20_SHAFT_FLAT_Z above the axis,
    round again over the last N20_SHAFT_FLAT_GAP at the gearbox side), zero clearance.
    No grub hole and no insert: there is no room (the Ø8 journal leaves 2.5 mm of wall round the bore, and an M3 x 4
    grub would reach the clamshell's Ø10 bore). Torque goes through the D-flat. The wheel is held along the axle by
    the Ø11 shoulder on the 688's inner race on one side and the N20 gearbox face, 0.5 mm beyond x_end, on the
    other. Rail load goes wheel -> hub -> 688 -> plate, as in the core hub. Right side; mirror for the left."""
    y, z = -WTY, WTZ
    x_end = D.N20_FACE_X - 0.5
    w = vwheel_body(y, z, lip=False, solid=True)
    w += cyl_x(11.0, D.WHEEL_X_OUT, D.PLATE_X_IN, y, z)
    w += cyl_x(D.HUB_JOURNAL_D, D.PLATE_X_IN, x_end, y, z)
    d = D.N20_SHAFT_D + D.PROTO_DWHEEL_BORE_FIT
    x0, x_flat = x_end - D.N20_SHAFT_L, D.N20_FACE_X - D.N20_SHAFT_FLAT_GAP
    w -= cyl_x(d, x_flat, x_end + D.EPS, y, z)                                            # round part, at the gearbox
    w -= cyl_x(d, x0, x_flat + D.EPS, y, z) & box(x0, x_flat + D.EPS, y - 2, y + 2, z - 2, z + D.N20_SHAFT_FLAT_Z)
    return w


def dowel_drive():
    return cyl_z(1.98, WTZ - 5.95, WTZ + 5.95, PIN_DRIVE_X, -WTY)


# --------------------------------------------------------------------------
# Motors
# --------------------------------------------------------------------------
def n20_motor():
    y, z, x0 = -WTY, WTZ, D.N20_FACE_X
    hw, hh = D.N20_W / 2, D.N20_H / 2
    front = box(x0, x0 + 1.0, y - hw, y + hw, z - hh, z + hh)
    gears = box(x0 + 1.0, x0 + D.N20_GEAR_L - 1.0, y - hw + 1, y + hw - 1, z - hh + 1, z + hh - 1)
    rear = box(x0 + D.N20_GEAR_L - 1.0, x0 + D.N20_GEAR_L, y - hw, y + hw, z - hh, z + hh)
    g = front + gears + rear
    for py in (-hw + 0.9, hw - 0.9):
        for pz in (-hh + 0.9, hh - 0.9):
            g += cyl_x(1.2, x0 + 1.0, x0 + D.N20_GEAR_L - 1.0, y + py, z + pz)       # gearbox posts
    x1 = x0 + D.N20_GEAR_L
    can = cyl_x(D.N20_W, x1, x1 + D.N20_MOTOR_L, y, z) & box(x1, x1 + D.N20_MOTOR_L, y - 7, y + 7, z - hh, z + hh)
    x2 = x1 + D.N20_MOTOR_L
    cap = box(x2, x2 + D.N20_CAP_L, y - 5, y + 5, z - 4, z + 4)
    tabs = box(x2 + D.N20_CAP_L, x2 + D.N20_CAP_L + 0.4, y - 3.8, y - 3.0, z - 1.5, z + 1.5)
    tabs += box(x2 + D.N20_CAP_L, x2 + D.N20_CAP_L + 0.4, y + 3.0, y + 3.8, z - 1.5, z + 1.5)
    boss = cyl_x(4.0, x0 - 0.4, x0, y, z)
    shaft = cyl_x(D.N20_SHAFT_D, x0 - D.N20_SHAFT_L, x0 - 0.4, y, z)
    shaft -= box(x0 - D.N20_SHAFT_L - 1, x0 - D.N20_SHAFT_FLAT_GAP, y - 2, y + 2, z + D.N20_SHAFT_FLAT_Z, z + 2)  # D-flat
    # Hall encoder: magnet disc, 18.5 x 12 board overhanging toward +Z, 6-pin header on the overhang
    xm = x2 + D.N20_CAP_L
    enc = cyl_x(2.0, xm - 0.1, N20_ENC_X0 + 0.1, y, z)                                # rear shaft stub through the board
    enc += box(N20_ENC_X0, N20_ENC_X1, y - D.N20_ENC_W / 2, y + D.N20_ENC_W / 2, z - hh, z - hh + D.N20_ENC_H)
    enc += cyl_x(D.N20_ENC_MAG_D, N20_ENC_X1 - 0.01, N20_MAG_X1, y, z)                   # magnet disc, BEHIND the board
    hy, hz, hx = D.N20_ENC_HALL
    for dy, dz in D.N20_ENC_HALL_YZ:                                                  # Hall sensors O1 / O2
        enc += box(N20_ENC_X1 - 0.01, N20_ENC_X1 + hx, y + dy - hy / 2, y + dy + hy / 2, z + dz - hz / 2, z + dz + hz / 2)
    cw, ch, _ = D.N20_ENC_CONN
    enc += box(N20_ENC_X1 - 0.01, N20_CONN_X1, y - cw / 2, y + cw / 2, z + N20_LEAD_Z - ch / 2, z + N20_LEAD_Z + ch / 2)
    return g + can + cap + tabs + boss + shaft + enc


def n20_clamshell():
    """v3.1: OPEN-REAR body — the 12x10 N20 cannot pass the Ø12 seal seat, so it is
    inserted from the rear and retained by a gasketed rear cap. Radial M4 port
    over the hub grub (sealed with a set screw)."""
    y, z, xe = -WTY, WTZ, N20_BODY_END
    body = cyl_x(N20_CAP_D, XO, xe, y, z)
    body += _hood_prism(xe - N20_FLANGE_L, xe, y, z)                                  # v5 rear flange (tombstone)
    body -= cyl_x(D.SEAL_OD + D.PRESS, XO - D.EPS, XO + D.SEAL_W, y, z)               # lip-seal seat
    body -= cyl_x(10.0, XO + D.SEAL_W - D.EPS, D.N20_FACE_X - 0.1, y, z)               # v4: 1 mm round the Ø8 journal
    body -= box(D.N20_FACE_X - 0.1, xe + D.EPS, y - 6.15, y + 6.15, z - 5.15, z + 5.15)  # open pocket
    body -= cyl_z(PORT_D, z + 4.0, z + N20_CAP_D / 2 + D.EPS, N20_HUB_GRUB_X, y)       # grub access port
    for dy in (-N20_SCREW_DY, N20_SCREW_DY):
        body -= cyl_x(3.4, XO - D.EPS, xe + D.EPS, y + dy, z)
    # Grip flutes on the barrel (visual + cooling area)
    for k in range(4):
        a = math.radians(45 + 90 * k)
        body -= cyl_x(3.0, XO + 6.0, xe - N20_FLANGE_L, y + 13.8 * math.cos(a), z + 13.8 * math.sin(a))
    return body


def n20_rear_cap():
    """v5 encoder cap: tombstone section, chamber for the Hall board, its 6-pin header and the mated
    plug; the lead leaves straight back through a grommet in line with the plug. The cap screws sit in
    counterbores so their seat (and length) is unchanged. v7 (9 Dec 2026): a blind board-wide pocket behind the
    board for the magnet disc and the two Hall sensors, which stand proud of its back; the cap stays sealed."""
    y, z = -WTY, WTZ
    x0, x1 = N20_CAP_X0, N20_CAP_END
    c = _hood_prism(x0, x1, y, z)
    c = fillet(c.edges().group_by(Axis.X)[-1], 0.25)
    x_step = N20_CS_END - 0.5                                                        # clear of the counterbores
    c -= _chamber_prism(x0 - D.EPS, x_step, y, z)                                     # board chamber
    c -= _chamber_prism(x_step - D.EPS, N20_CHAMBER_X1, y, z, N20_CHAMBER_B)          # header + plug chamber
    c -= cyl_x(N20_GROMMET_HOLE, N20_CHAMBER_X1 - D.EPS, x1 + D.EPS, y, z + N20_LEAD_Z)   # lead exit (grommet)
    c -= _chamber_prism(x_step - D.EPS, N20_MAG_POCKET_X1, y, z,                      # pocket over magnet + Hall sensors
                        (D.N20_CAP_ENC_POCKET_HW, N20_CHAMBER[1], D.N20_CAP_ENC_POCKET_ZTOP))
    for dy in (-N20_SCREW_DY, N20_SCREW_DY):
        c -= cyl_x(3.4, x0 - D.EPS, x1 + D.EPS, y + dy, z)
        c -= cyl_x(6.2, N20_CS_END, x1 + D.EPS, y + dy, z)                         # head counterbore
    return c


def n20_cap_gasket():
    """EPDM gasket on the clamshell's tombstone flange; its window is the motor pocket (the board sits behind it)."""
    y, z = -WTY, WTZ
    g = _hood_prism(N20_BODY_END, N20_BODY_END + N20_GASKET_T, y, z)
    g -= box(N20_BODY_END - 1, N20_BODY_END + 2, y - 6.15, y + 6.15, z - 5.15, z + 5.15)
    for dy in (-N20_SCREW_DY, N20_SCREW_DY):
        g -= cyl_x(3.4, N20_BODY_END - 1, N20_BODY_END + 2, y + dy, z)
    return g


def lip_seal_8x12():
    y, z = -WTY, WTZ
    s = cyl_x(D.SEAL_OD, XO, XO + D.SEAL_W, y, z) - cyl_x(D.SEAL_ID + 0.05, XO - D.EPS, XO + D.SEAL_W + D.EPS, y, z)
    s -= cyl_x(10.6, XO + D.SEAL_W - 1.2, XO + D.SEAL_W + D.EPS, y, z) - cyl_x(9.0, XO, XO + 4, y, z)  # garter groove
    return s


def wire_grommet_x(y, z, x_wall0, x_wall1, hole_d, bore_d):
    """One-sided TPU grommet: plug through the wall + outer flange (toward +X)."""
    return (cyl_x(hole_d - D.PRESS, x_wall0, x_wall1, y, z) + cyl_x(hole_d + 2.5, x_wall1, x_wall1 + 1.0, y, z)
            - cyl_x(bore_d, x_wall0 - D.EPS, x_wall1 + 1.0 + D.EPS, y, z))


def ga25_housing():
    h = cyl_x(GA25_FLANGE_D, XO, XO + GA25_FLANGE_T, AY, AZ)
    h += cyl_x(GA25_TUBE_OD, XO + GA25_FLANGE_T, GA25_BULK_X0, AY, AZ)
    sleeve = cyl_x(D.GA25_D + 0.3 + 2 * 2.4, GA25_BULK_X0, GA25_COLLAR_X0, AY, AZ)
    h += sleeve
    h += cyl_x(36.0, GA25_COLLAR_X0 + 2.0, GA25_SLEEVE_END, AY, AZ)                 # rear collar (r18 > tap r17)
    h += cyl_x(D.GA25_D + 0.3 + 2 * 2.4, GA25_COLLAR_X0 - 0.1, GA25_COLLAR_X0 + 2.1, AY, AZ)
    h -= cyl_x(GA25_CAVITY_D, XO - D.EPS, GA25_BULK_X0, AY, AZ)
    h -= cyl_x(GA25_BOSS_HOLE, GA25_BULK_X0 - D.EPS, D.GA25_FACE_X + D.EPS, AY, AZ)
    h -= cyl_x(14.0, GA25_BULK_X0 - D.EPS, GA25_BULK_X0 + 1.0, AY, AZ)            # v4: coupler end 1.5 mm clear
    h -= cyl_x(D.GA25_D + 0.3, D.GA25_FACE_X, GA25_SLEEVE_END + D.EPS, AY, AZ)
    for dy in (-GA25_FACE_SCREW_DY, GA25_FACE_SCREW_DY):
        h -= cyl_x(3.4, GA25_BULK_X0 - D.EPS, D.GA25_FACE_X + D.EPS, AY + dy, AZ)
        h -= cyl_x(5.7 + 0.5, GA25_BULK_X0 - D.EPS, GA25_BULK_X0 + GA25_CB_DEPTH, AY + dy, AZ)
    for y, z in _pts(GA25_SCREW_R, GA25_SCREW_ANG):
        h -= cyl_x(3.4, XO - D.EPS, XO + GA25_FLANGE_T + D.EPS, y, z)
    for xp in GA25_PORT_X:                                                          # coupler grub ports
        h -= cyl_z(PORT_D, AZ + GA25_CAVITY_D / 2 - 0.5, AZ + GA25_TUBE_OD / 2 + D.EPS, xp, AY)
    for y, z in _pts(GA25_CAP_SCREW_R, GA25_SCREW_ANG):                             # cap taps
        h -= cyl_x(3.0, GA25_SLEEVE_END - 6.0, GA25_SLEEVE_END + D.EPS, y, z)
    # Stiffening ribs between flange and tube (4x)
    for a in (45, 135, 225, 315):
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        rib = box(XO + GA25_FLANGE_T, XO + GA25_FLANGE_T + 8.0, -0.9, 0.9, GA25_TUBE_OD / 2 - 1, GA25_FLANGE_D / 2 - 1.5)
        rib = rib.rotate(Axis.X, a - 90)
        h += Pos(0, AY, AZ) * rib
    return h


def ga25_rear_cap():
    x0, x1 = GA25_CAP_X0, GA25_CAP_X0 + GA25_CAP_T
    c = cyl_x(36.0, x0, x1, AY, AZ)
    c = fillet(c.edges().group_by(Axis.X)[-1], 1.5)
    c -= cyl_x(22.0, x0 - D.EPS, x0 + GA25_CAP_RECESS, AY, AZ)        # terminal + wire chamber
    c -= cyl_x(5.0, x0 + GA25_CAP_RECESS - D.EPS, x1 + D.EPS, AY, AZ)  # wire exit
    for y, z in _pts(GA25_CAP_SCREW_R, GA25_SCREW_ANG):
        c -= cyl_x(3.4, x0 - D.EPS, x1 + D.EPS, y, z)
        c -= cyl_x(6.2, x0 + GA25_CAP_SEAT, x1 + D.EPS, y, z)           # head counterbore
    return c


def ga25_cap_gasket():
    g = cyl_x(36.0, GA25_SLEEVE_END, GA25_CAP_X0, AY, AZ) - cyl_x(26.0, GA25_SLEEVE_END - 1, GA25_CAP_X0 + 1, AY, AZ)
    for y, z in _pts(GA25_CAP_SCREW_R, GA25_SCREW_ANG):
        g -= cyl_x(3.4, GA25_SLEEVE_END - 1, GA25_CAP_X0 + 1, y, z)
    return g


def ga25_motor():
    x0 = D.GA25_FACE_X
    gear = cyl_x(D.GA25_D, x0, x0 + 22.0, AY, AZ)
    for xg in (x0 + 7.0, x0 + 14.0):                                  # gear-stage seams
        gear -= cyl_x(D.GA25_D + 1, xg, xg + 0.4, AY, AZ) - cyl_x(D.GA25_D - 0.8, xg - 1, xg + 1, AY, AZ)
    for dy in (-GA25_FACE_SCREW_DY, GA25_FACE_SCREW_DY):
        gear -= cyl_x(3.0, x0 - D.EPS, x0 + 6.0, AY + dy, AZ)
    can = cyl_x(24.4, x0 + 22.0, x0 + 49.0, AY, AZ)
    endcap = cyl_x(22.0, x0 + 49.0, x0 + D.GA25_L, AY, AZ)
    tabs = (box(x0 + D.GA25_L, x0 + D.GA25_L + 2.0, AY - 6.4, AY - 5.6, AZ - 1.5, AZ + 1.5)
            + box(x0 + D.GA25_L, x0 + D.GA25_L + 2.0, AY + 5.6, AY + 6.4, AZ - 1.5, AZ + 1.5))
    boss = cyl_x(D.GA25_BOSS_D, x0 - D.GA25_BOSS_L, x0, AY, AZ)
    shaft = cyl_x(D.GA25_SHAFT_D, D.GA25_SHAFT_TIP_X, x0 - D.GA25_BOSS_L, AY, AZ)
    shaft -= box(D.GA25_SHAFT_TIP_X - 1, x0 - D.GA25_BOSS_L - 1.0, AY - 3, AY + 3, AZ + 1.5, AZ + 3)  # D-flat
    return gear + can + endcap + tabs + boss + shaft


def bearing_cap_left_as_right(rod_x: float = D.ROD_X):
    """`rod_x`: how far the rod's end reaches past the axis centre plane on this side (proto: 205 on the left)."""
    fl = cyl_x(CAP_FLANGE_D, XO, XO + 3.0, AY, AZ)
    dome = cyl_x(10.0, XO + 3.0, rod_x + 3.0, AY, AZ)
    dome = fillet(dome.edges().group_by(Axis.X)[-1], 2.5)
    c = fl + dome
    c -= cyl_x(6.0, XO - D.EPS, rod_x + 1.0, AY, AZ)
    for y, z in _pts(CAP_SCREW_R, CAP_SCREW_ANG):
        c -= cyl_x(3.4, XO - D.EPS, XO + 3.0 + D.EPS, y, z)
    return c


# --------------------------------------------------------------------------
# Rail wipers (front authored; rear = Y-mirror)
# --------------------------------------------------------------------------
def rail_wiper_front():
    yi, yo = -D.WIPER_Y_IN, -D.WIPER_Y_OUT
    arm = box(XI - 4.0, XI, yo, -D.WIPER_ARM_Y_IN, D.RAIL_TOP_Z + 1.5, -3.0)   # v4: 1.5 mm above the rail, 1.5 mm clear of the Ø11 hub shoulder
    holder = box(D.RAIL_X - 8.6, XI - 4.0, yo, yi, -11.0, -3.0)
    w = arm + holder
    w = fillet(w.edges().filter_by(Axis.X).group_by(Axis.Y)[0], 1.0)     # v4: 1.0 (arm is 1.1 mm below the holder now)
    w -= cyl_x(3.0, XI - 4.0 - D.EPS, XI + D.EPS, -D.WIPER_FIX_Y, WTZ)                # own tapped M3
    w -= cyl_x(D.N20_TIP_CLR_D, XI - D.N20_TIP_CLR_L, XI + D.EPS, -WTY - N20_SCREW_DY, WTZ)  # front cap screw's tip
    w += cyl_x(2.9, XI, XI + 2.9, -WIPER_PIN[0], WIPER_PIN[1])                        # locating pin
    w -= box(D.RAIL_X - 8.0, D.RAIL_X + 5.4, yo + 0.5, yi - 0.5, -11.0 - D.EPS, -9.0)  # bristle socket
    return w


SW_Y_BACK = -(D.WIPER_Y_OUT + D.SW_GAP)            # switch terminal edge (front wiper, right-hand frame)
SW_Y_LEVER = SW_Y_BACK - D.SW_H                    # lever edge (faces the rail-end stop block)
SW_XC = D.RAIL_X + D.SW_DX
SW_X0, SW_X1 = SW_XC - D.SW_L / 2, SW_XC + D.SW_L / 2
SW_Z0 = D.SW_Z1 - D.SW_T
SW_HOLES_X = (SW_XC - D.SW_HOLE_PITCH / 2, SW_XC + D.SW_HOLE_PITCH / 2)
SW_HOLE_Y = SW_Y_BACK - D.SW_HOLE_FROM_TERM
SW_ROLLER = (SW_XC - 6.5, SW_Y_LEVER - D.SW_FP + D.SW_ROLLER_D / 2, (SW_Z0 + D.SW_Z1) / 2)
SW_SCREW_L = D.SW_SCREW_L
SW_NUT_Z = D.SW_Z1 + D.SW_SHELF_T                  # nut seats on the shelf top


def switch_shelf_front():
    """ASA shelf on top of the wiper holder; the end-stop switch hangs under it on two M2 screws into nuts on top."""
    s = box(SW_X0, SW_X1, SW_Y_LEVER, -D.WIPER_Y_IN, D.SW_Z1, D.SW_Z1 + D.SW_SHELF_T)
    for x in SW_HOLES_X:
        s -= cyl_z(D.SW_SHELF_HOLE_D, D.SW_Z1 - D.EPS, SW_NUT_Z + D.EPS, x, SW_HOLE_Y)      # M2 clearance, through
    return s


def endstop_switch_front():
    """Roller-lever micro-switch (KW10 subminiature, 12.8 mm), lever edge toward the rail-end stop (-Y)."""
    sw = box(SW_X0, SW_X1, SW_Y_LEVER, SW_Y_BACK, SW_Z0, D.SW_Z1)
    zc = (SW_Z0 + D.SW_Z1) / 2
    for dx in (-D.SW_TERM_PITCH, 0.0, D.SW_TERM_PITCH):                               # solder terminals
        sw += box(SW_XC + dx - 0.8, SW_XC + dx + 0.8, SW_Y_BACK - 0.01, SW_Y_BACK + D.SW_TERM_L, zc - 0.25, zc + 0.25)
    for x in SW_HOLES_X:
        sw -= cyl_z(D.SW_HOLE_D, SW_Z0 - D.EPS, D.SW_Z1 + D.EPS, x, SW_HOLE_Y)
    rx, ry, rz = SW_ROLLER
    hinge = (SW_X1 - 2.0, SW_Y_LEVER + 0.2)
    tip = (rx, ry)
    dx, dy = tip[0] - hinge[0], tip[1] - hinge[1]
    n = math.hypot(dx, dy)
    ox, oy = -dy / n * 0.3, dx / n * 0.3
    with BuildSketch(Plane.XY.offset(zc - 1.2)) as sk:
        Polygon((hinge[0] + ox, hinge[1] + oy), (tip[0] + ox, tip[1] + oy), (tip[0] - ox, tip[1] - oy),
                (hinge[0] - ox, hinge[1] - oy), align=None)
    sw += extrude(sk.sketch, 2.4)                                                     # spring-steel lever
    sw += cyl_z(D.SW_ROLLER_D, rz - D.SW_ROLLER_W / 2, rz + D.SW_ROLLER_W / 2, rx, ry)  # roller
    return sw


def bristle_pack_front():
    yi, yo = -D.WIPER_Y_IN, -D.WIPER_Y_OUT
    pack = box(D.RAIL_X - 8.0, D.RAIL_X + 5.4, yo + 0.5, yi - 0.5, D.RAIL_TOP_Z, -9.0)
    return pack - cyl_z(3.0, D.RAIL_TOP_Z - D.EPS, -9.0 + D.EPS, D.BRUSH_SCREW_X, -D.BRUSH_SCREW_Y)  # screw pilot


def wiper_body_front():
    """One wiper design for all four corners: holder, switch shelf and the brush screw's clearance hole."""
    w = rail_wiper_front() + switch_shelf_front()
    top = D.SW_Z1 + D.SW_SHELF_T
    return w - cyl_z(3.4, -9.0 - D.EPS, top + D.EPS, D.BRUSH_SCREW_X, -D.BRUSH_SCREW_Y)


def screw_x_up_m2(x, y):
    """M2 x 14 SHCS from below: head under the switch, through the shelf into a nut on top."""
    from .primitives import _screw_local
    return Pos(x, y, SW_Z0) * Rot(180, 0, 0) * _screw_local("M2", SW_SCREW_L, "shcs")


def m2_nut_on_shelf(x, y):
    """M2 hex nut (ISO 4032) seated on the shelf top."""
    from build123d import RegularPolygon, extrude
    n = Pos(x, y, SW_NUT_Z) * extrude(RegularPolygon(D.SW_NUT_AF / 2 / math.cos(math.radians(30)), 6), D.SW_NUT_T)
    n = n & cyl_z(D.SW_NUT_AF * 1.08, SW_NUT_Z, SW_NUT_Z + D.SW_NUT_T, x, y)
    return n - cyl_z(2.0, SW_NUT_Z - D.EPS, SW_NUT_Z + D.SW_NUT_T + D.EPS, x, y)


def mirror_y(shape):
    return shape.mirror(Plane.XZ)


# --------------------------------------------------------------------------
def build_bogie(side: int) -> list[Part]:
    s = "R" if side > 0 else "L"
    geo = []   # (name, shape, density, mass, color)
    G = geo.append

    G(("endplate", endplate(side), D.RHO_PACF, None, C_PACF))
    G(("brg684_2RS", ball_bearing_x(D.BRG_OD, D.BRG_ID, D.BRG_W, XI, AY, AZ), None, D.MASS_BRG, C_BRG))

    # Front: driven wheel on the 688-supported hub (hub lives in roller_assembly)
    G(("vwheel_body_front_drive", vwheel_body(-WTY, WTZ, lip=False) - cyl_z(2.0, WTZ - 7, WTZ + 7, PIN_DRIVE_X, -WTY),
       None, D.MASS_VWHEEL - 2 * D.MASS_MR105, C_DELRIN))
    G(("dowel_2x12", dowel_drive(), D.RHO_STEEL, None, C_STEEL))
    G(("brg688_2RS", ball_bearing_x(D.BRG688_OD, D.BRG688_ID, D.BRG688_W, XI, -WTY, WTZ), None, D.MASS_BRG688, C_BRG))
    G(("oil_seal_8x12x3", lip_seal_8x12(), None, 0.4, C_NBR))

    # Rear idler + bottom eccentric: V-wheel body + 2x MR105-2RS each
    for tag, (y, z) in (("rear", (WTY, WTZ)), ("bottom", (WBY, WBZ))):
        G((f"vwheel_body_{tag}", vwheel_body(y, z), None, D.MASS_VWHEEL - 2 * D.MASS_MR105, C_DELRIN))
        a, b = mr105_pair(y, z)
        G((f"brg_MR105_2RS_{tag}_0", a, None, D.MASS_MR105, C_BRG))
        G((f"brg_MR105_2RS_{tag}_1", b, None, D.MASS_MR105, C_BRG))
    nut_x0 = D.WHEEL_X_IN - 0.05 - 4.0
    bolt_len = XO - (nut_x0 - 1.0)
    G(("bolt_rear_M5", screw_x("M5", WTY, WTZ, XO, bolt_len), D.RHO_STEEL, None, C_STEEL))
    G(("nut_rear_M5", hex_nut_x(8.0, 4.0, 5.0, nut_x0, WTY, WTZ), D.RHO_STEEL, None, C_STEEL))
    G(("spacer_rear", spacer_6mm(WTY, WTZ), D.RHO_AL6063, None, C_STEEL))
    # Bottom wheel on the v5 eccentric axle: lock nut outside, wheel screw + washer inside
    G(("eccentric", eccentric_axle(), D.RHO_SS303, None, C_STEEL))
    G(("ecc_locknut_M6", ecc_locknut(), D.RHO_STEEL, None, C_STEEL))
    G(("ecc_washer_M3", ecc_washer(), D.RHO_STEEL, None, C_STEEL))
    G(("ecc_wheel_M3x6", screw_x("M3", WBY, WBZ, D.WHEEL_X_IN - ECC_WASHER_T, 6.0, toward=+1), D.RHO_STEEL, None, C_STEEL))
    G(("beam_end_screw_M5", screw_x("M5", BY, BZ, XO + D.KEY_BOSS_T, 12.0), D.RHO_STEEL, None, C_STEEL))

    # N20 drive pod
    G(("n20_clamshell", n20_clamshell(), D.RHO_PACF, None, C_PACF))
    G(("n20_motor", n20_motor(), None, D.MASS_N20, C_MOTOR))
    G(("n20_cap_gasket", n20_cap_gasket(), D.RHO_EPDM, None, C_NBR))
    G(("n20_rear_cap", n20_rear_cap(), D.RHO_PACF, None, C_PACF))
    G(("n20_grommet", wire_grommet_x(-WTY, WTZ + N20_LEAD_Z, N20_CHAMBER_X1, N20_CAP_END, N20_GROMMET_HOLE,
                                     D.N20_ENC_LEAD_D), D.RHO_TPU, None, C_TPU))
    G(("n20_cap_M3x45", screw_x("M3", -WTY + N20_SCREW_DY, WTZ, N20_CS_END, 45.0, head="shcs"),
       D.RHO_STEEL, None, C_STEEL))
    G(("n20_cap_fore_M3x45", screw_x("M3", -WTY - N20_SCREW_DY, WTZ, N20_CS_END, 45.0, head="shcs"),
       D.RHO_STEEL, None, C_STEEL))
    G(("n20_port_plug_M4", cyl_z(PLUG_D, WTZ + 9.0, WTZ + 13.0, N20_HUB_GRUB_X, -WTY), D.RHO_STEEL, None, C_STEEL))

    # Rail wipers + brushes. v5: every wiper carries a switch shelf (one part for all four); the
    # end-stop switches are fitted on the LEFT side only (front + rear stop, PCB J6 / J7).
    wf, bf = wiper_body_front(), bristle_pack_front()
    brush_screw = screw_z_down("M3", D.BRUSH_SCREW_X, -D.BRUSH_SCREW_Y, D.SW_Z1 + D.SW_SHELF_T, D.BRUSH_SCREW_L)
    G(("rail_wiper_front", wf, D.RHO_ASA, None, C_ASA))
    G(("bristles_front", bf, D.RHO_BRISTLE, None, C_BRISTLE))
    G(("rail_wiper_rear", mirror_y(wf), D.RHO_ASA, None, C_ASA))
    G(("bristles_rear", mirror_y(bf), D.RHO_BRISTLE, None, C_BRISTLE))
    G(("brush_front_M3x12", brush_screw, D.RHO_STEEL, None, C_STEEL))
    G(("brush_rear_M3x12", mirror_y(brush_screw), D.RHO_STEEL, None, C_STEEL))
    for end, sy in (("front", -1), ("rear", 1)):
        G((f"wiper_{end}_M3x8", screw_x("M3", sy * D.WIPER_FIX_Y, WTZ, XO, D.WIPER_SCREW_L), D.RHO_STEEL, None, C_STEEL))
    if side < 0:
        swf = endstop_switch_front()
        G(("endstop_switch_front", swf, None, D.MASS_ENDSTOP, C_SWITCH))
        G(("endstop_switch_rear", mirror_y(swf), None, D.MASS_ENDSTOP, C_SWITCH))
        for i, x in enumerate(SW_HOLES_X):
            sc, nut = screw_x_up_m2(x, SW_HOLE_Y), m2_nut_on_shelf(x, SW_HOLE_Y)
            G((f"endstop_front_M2x14_{i}", sc, D.RHO_STEEL, None, C_STEEL))
            G((f"endstop_rear_M2x14_{i}", mirror_y(sc), D.RHO_STEEL, None, C_STEEL))
            G((f"endstop_front_nut_M2_{i}", nut, D.RHO_STEEL, None, C_STEEL))
            G((f"endstop_rear_nut_M2_{i}", mirror_y(nut), D.RHO_STEEL, None, C_STEEL))

    if side > 0:
        G(("ga25_housing", ga25_housing(), D.RHO_PACF, None, C_PACF))
        G(("ga25_motor", ga25_motor(), None, D.MASS_25GA, C_MOTOR))
        G(("ga25_cap_gasket", ga25_cap_gasket(), D.RHO_EPDM, None, C_NBR))
        G(("ga25_rear_cap", ga25_rear_cap(), D.RHO_PACF, None, C_PACF))
        x_cap1 = GA25_CAP_X0 + GA25_CAP_T
        G(("ga25_grommet", wire_grommet_x(AY, AZ, GA25_CAP_X0 + GA25_CAP_RECESS, x_cap1, 5.0, 3.0), D.RHO_TPU, None, C_TPU))
        for i, xp in enumerate(GA25_PORT_X):
            G((f"ga25_port_plug_M4_{i}", cyl_z(PLUG_D, AZ + GA25_TUBE_OD / 2 - 2.0, AZ + GA25_TUBE_OD / 2 - 0.2, xp, AY),
               D.RHO_STEEL, None, C_STEEL))
        for i, (y, z) in enumerate(_pts(GA25_CAP_SCREW_R, GA25_SCREW_ANG)):
            G((f"ga25_cap_M3x8_{i}", screw_x("M3", y, z, GA25_CAP_X0 + GA25_CAP_SEAT, 8.0), D.RHO_STEEL, None, C_STEEL))
        for i, (y, z) in enumerate(_pts(GA25_SCREW_R, GA25_SCREW_ANG)):
            G((f"ga25_flange_M3x6_{i}", screw_x("M3", y, z, XO + GA25_FLANGE_T, 6.5), D.RHO_STEEL, None, C_STEEL))
        for i, dy in enumerate((-GA25_FACE_SCREW_DY, GA25_FACE_SCREW_DY)):
            G((f"ga25_face_M3x6_{i}", screw_x("M3", AY + dy, AZ, GA25_BULK_X0 + GA25_CB_DEPTH, 6.0, toward=+1),
               D.RHO_STEEL, None, C_STEEL))
    else:
        G(("bearing_cap", bearing_cap_left_as_right(), D.RHO_PACF, None, C_PACF))
        for i, (y, z) in enumerate(_pts(CAP_SCREW_R, CAP_SCREW_ANG)):
            G((f"cap_M3x6_{i}", screw_x("M3", y, z, XO + 3.0, 6.5), D.RHO_STEEL, None, C_STEEL))

    parts = []
    for name, shp, rho, m, col in geo:
        full = f"{s}_{name}"
        shp = single_solid(shp, full)
        if side < 0:
            shp = mirror_x(shp)
        if name == "endplate":
            shp = single_solid(engrave(shp, side), full)
        parts.append(Part(full, shp, density=rho, mass_g=m, color=col, group=f"bogie_{s}"))
    return parts


if __name__ == "__main__":
    for side in (+1, -1):
        for p in build_bogie(side):
            bb = p.shape.bounding_box()
            print(f"{p.name:<30} {p.mass:7.2f} g  X[{bb.min.X:7.2f},{bb.max.X:7.2f}]")
