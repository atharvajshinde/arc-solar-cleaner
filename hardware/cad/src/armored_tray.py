"""
ARC — Armored Chassis Tray v3 (desert-sealed, passively cooled)
==========================================================================
Structural PA-CF bathtub sitting on the top face of the 2020 crossbeam
(floor datum Z = 55.0). Desert revisions (v3):

DUST (target IP65 / IP6X)
  * Tongue-and-groove lid seal: Ø2 silicone cord in a 2.4 x 2.6 groove on the
    wall line, compressed 30 % by a 1.6 mm lid tongue; lid lands hard on the
    rim (controlled compression, no creep). Replaces the flat sheet gasket.
  * ePTFE M12 breather in the front wall — equalises the day/night pressure
    swing so the box never "inhales" dust through the seal.
  * Every penetration plugged: TPU grommets (2x wall, 1x floor), gasketed
    heatsink window, blind screw taps in the flange.
HEAT (battery <= 60 °C, electronics <= 85 °C at 50 °C ambient)
  * Ventilated white-ASA sun shield 10 mm above the lid (blocks ~1 kW/m²).
  * White UV-stabilised ASA lid (alpha 0.30 vs 0.90 for smoked PC).
  * Finned Al 6063 heatsink on the shaded rear wall, coupled to the DRV8871 /
    buck hot-zone through a 1 mm 6 W/mK pad and an Al thermal bridge bar.
STRUCTURE
  * 3 mm walls/floor, 8 mm flange, 5 mm shear bulkhead, floor rib grid,
    2x M5 counter-bored clamp pads into crossbeam T-nuts.

Also owns the 2020 crossbeam and all bay payloads (3S1P pack, ARC-MB v1.1).
"""

from __future__ import annotations

import math

from build123d import (Align, Axis, BuildSketch, Circle, Cylinder, Locations, Mode, Plane, Polygon, Pos,
                       RectangleRounded, RegularPolygon, Rot, Text, extrude, fillet)

from . import datums as D
from .carrier_pcb import carrier_pcb, holes_tray, radio_module as lora_radio
from .primitives import Part, box, cyl_x, cyl_z, screw_z_down, single_solid, _screw_local

C_PACF = (0.14, 0.14, 0.16)
C_AL = (0.18, 0.18, 0.20)
C_HS = (0.10, 0.10, 0.11)
C_ASA = (0.94, 0.94, 0.91)
C_SIL = (0.85, 0.20, 0.15)
C_EPDM = (0.05, 0.05, 0.05)
C_STEEL = (0.78, 0.78, 0.80)
C_BATT = (0.10, 0.30, 0.65)
C_PCB = (0.05, 0.40, 0.18)
C_TPU = (0.85, 0.40, 0.10)
C_PAD = (0.55, 0.60, 0.70)
C_VENT = (0.20, 0.20, 0.22)

YC = (D.TRAY_Y0 + D.TRAY_Y1) / 2
OUT_W, OUT_D = 2 * D.TRAY_X, D.TRAY_Y1 - D.TRAY_Y0
IN_W, IN_D = OUT_W - 2 * D.TRAY_WALL, OUT_D - 2 * D.TRAY_WALL
FL_W, FL_D = OUT_W + 2 * D.TRAY_FLANGE_W, OUT_D + 2 * D.TRAY_FLANGE_W
R_OUT, R_IN, R_FL = 8.0, 5.0, 12.0
Z_FLOOR_TOP = D.TRAY_Z0 + D.TRAY_FLOOR
Z_RIM = D.TRAY_RIM_Z
Z_LID_TOP = Z_RIM + D.LID_T
Z_SHIELD0 = Z_LID_TOP + D.SHIELD_GAP
Z_SHIELD1 = Z_SHIELD0 + D.SHIELD_T
Z_GROOVE0 = Z_RIM - D.GROOVE_D
Z_CORD1 = Z_GROOVE0 + D.CORD_H

# Lid screws: 4 corners on the 45° bisector, 5 per long side, 1 per short side
_k = 13.0 / math.sqrt(2)
_CORNERS = [(sx * (D.TRAY_X - R_OUT + _k), y) for sx in (-1, 1)
            for y in (D.TRAY_Y0 + R_OUT - _k, D.TRAY_Y1 - R_OUT + _k)]
_SIDES = [(x, y) for x in (-80.0, -40.0, 0.0, 40.0, 80.0)
          for y in (D.TRAY_Y0 - D.TRAY_FLANGE_W / 2, D.TRAY_Y1 + D.TRAY_FLANGE_W / 2)]
_ENDS = [(sx * (D.TRAY_X + D.TRAY_FLANGE_W / 2), YC) for sx in (-1, 1)]
LID_SCREWS = _CORNERS + _SIDES + _ENDS
SHIELD_SCREWS = _CORNERS + [(0.0, D.TRAY_Y0 - D.TRAY_FLANGE_W / 2), (0.0, D.TRAY_Y1 + D.TRAY_FLANGE_W / 2)]
PLAIN_LID_SCREWS = [p for p in LID_SCREWS if p not in SHIELD_SCREWS]

PCB_HOLES = holes_tray()
HANGER_HOLES = [(-60.0, 53.0), (60.0, 53.0)]

# Heatsink / thermal bridge
HS_Y0 = D.TRAY_Y1 + 1.0                       # 1 mm EPDM frame gasket on the wall
HS_Y1 = HS_Y0 + D.HS_BASE_T
FIN_X = [D.HS_X0 + 7.75 + D.HS_FIN_PITCH * i for i in range(D.HS_N_FINS)]
HS_BOLTS = [(x, z) for x in (D.HS_X0 + 2.5, D.HS_X1 - 3.5) for z in (61.5, 77.5)]   # top row: slot run-out stays inside the base
HS_NUT_DEPTH = 3.0                            # boss / hex pocket depth inside the rear wall (nut 2.4 sits at the wall)
Z_PCB0 = Z_FLOOR_TOP + D.PCB_STANDOFF_H
Z_PCB1 = Z_PCB0 + D.PCB_T
# Under-board thermal path: pad on the board's bottom GND plane along the pin-free band
_PAD_Y0 = D.PCB_OY - 140.0                            # covers the MP1584 vias (KiCad x <= 136)
_PAD_Y1 = D.PCB_OY - D.PCB_KX0 - 1.0                  # board rear edge - 1
PAD = (D.BAR_X0, D.BAR_X1, _PAD_Y0, _PAD_Y1)          # X0, X1, Y0, Y1 (Z: bar top -> board bottom)
BAR = (D.BAR_X0, D.BAR_X1, _PAD_Y0, HS_Y0, D.BAR_Z0, D.BAR_Z1)   # X0, X1, Y0, Y1, Z0, Z1
assert abs(D.BAR_Z1 + D.THERMAL_PAD_T - Z_PCB0) < 1e-9, "pad must fill bar top -> board bottom"
_GAPS = [x + D.HS_FIN_PITCH / 2 for x in FIN_X]       # fin-gap centres (screw heads sit between fins)
BAR_SCREWS_X = tuple(x for x in _GAPS if BAR[0] + 2.5 <= x <= BAR[1] - 2.5)[:2]


def _rr_prism(w, d, r, z0, z1):
    with BuildSketch(Plane.XY.offset(z0)) as sk:
        with Locations((0, YC)):
            RectangleRounded(w, d, r)
    return extrude(sk.sketch, z1 - z0)


def _ring(w, d, r, width, z0, z1):
    """Closed rounded-rectangle ring of given width centred on (w, d, r)."""
    return (_rr_prism(w + width, d + width, r + width / 2, z0, z1)
            - _rr_prism(w - width, d - width, r - width / 2, z0 - 1, z1 + 1))


def _screw_y_out(size, x, z, y_seat, length, head="shcs"):
    """Head on the plane Y = y_seat facing +Y, shank toward -Y."""
    return Pos(x, y_seat, z) * Rot(-90, 0, 0) * _screw_local(size, length, head)


def _hex_nut_y(af, thick, bore, x, y0, z):
    n = Pos(x, y0, z) * Rot(-90, 0, 0) * extrude(RegularPolygon(af / 2 / math.cos(math.radians(30)), 6), thick)
    n &= Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(af * 0.54, thick, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return n - Pos(x, y0 - 1, z) * Rot(-90, 0, 0) * Cylinder(bore / 2, thick + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))


def _cyl_y(d, y0, y1, x, z):
    a, b = min(y0, y1), max(y0, y1)
    return Pos(x, a, z) * Rot(-90, 0, 0) * Cylinder(d / 2, b - a, align=(Align.CENTER, Align.CENTER, Align.MIN))


# --------------------------------------------------------------------------
# 2020 crossbeam (V-slot: lips + trapezoidal cavities + core bore, R1 corners)
# --------------------------------------------------------------------------
def _rot(pts, k):
    c, s = round(math.cos(k * math.pi / 2)), round(math.sin(k * math.pi / 2))
    return [(c * y - s * z, s * y + c * z) for y, z in pts]


def beam_profile_cutters():
    """Per face (section-local, from the profile centre): 45° V-groove, lip opening, cavity."""
    h = D.BEAM_W / 2
    lip_in = h - D.BEAM_LIP_T
    floor = h - D.BEAM_SLOT_DEPTH
    o, wi, wo = D.BEAM_SLOT_OPEN / 2, D.BEAM_CAV_W_INNER / 2, D.BEAM_CAV_W_OUTER / 2
    vf, vd = D.BEAM_V_FACE_W / 2, D.BEAM_V_DEPTH
    groove = [(-o, h - vd), (o, h - vd), (vf + 0.5, h + 0.5), (-vf - 0.5, h + 0.5)]   # 45° chamfers
    opening = [(-o, lip_in - 0.01), (o, lip_in - 0.01), (o, h - vd + 0.01), (-o, h - vd + 0.01)]
    cavity = [(-wo, lip_in), (wo, lip_in), (wi, floor), (-wi, floor)]
    return [tuple(_rot(poly, k) for poly in (groove, opening, cavity)) for k in range(4)]


def vslot_section(plane, cu, cv):
    """2020 V-slot section sketch on `plane`, centred at local (cu, cv)."""
    with BuildSketch(plane) as sk:
        with Locations((cu, cv)):
            RectangleRounded(D.BEAM_W, D.BEAM_W, D.BEAM_CORNER_R)
        for polys in beam_profile_cutters():
            for poly in polys:
                Polygon(*[(cu + u, cv + v) for u, v in poly], align=None, mode=Mode.SUBTRACT)
        with Locations((cu, cv)):
            Circle(D.BEAM_CORE_BORE_D / 2, mode=Mode.SUBTRACT)
    return sk.sketch


def crossbeam():
    x0 = -D.BEAM_LEN / 2
    b = extrude(vslot_section(Plane.YZ.offset(x0), D.BEAM_Y, D.BEAM_Z), D.BEAM_LEN)
    b -= cyl_x(D.BEAM_CORE_BORE_D, x0 - D.EPS, -x0 + D.EPS, D.BEAM_Y, D.BEAM_Z)
    for xa, xb in ((x0 - D.EPS, x0 + D.BEAM_END_TAP_DEPTH), (-x0 - D.BEAM_END_TAP_DEPTH, -x0 + D.EPS)):
        b -= cyl_x(D.BEAM_END_TAP_D, xa, xb, D.BEAM_Y, D.BEAM_Z)
    return b


def tnut_m5(x):
    pts = [(-5.0, 8.0), (5.0, 8.0), (3.2, 5.6), (-3.2, 5.6)]
    with BuildSketch(Plane.YZ.offset(x - 5.0)) as sk:
        Polygon(*[(D.BEAM_Y + y, D.BEAM_Z + z) for y, z in pts], align=None)
    n = extrude(sk.sketch, 10.0)
    return n - cyl_z(5.0, D.BEAM_Z, D.BEAM_TOP_Z, x, D.BEAM_Y)


# --------------------------------------------------------------------------
# Tray
# --------------------------------------------------------------------------
def tray():
    shell = _rr_prism(OUT_W, OUT_D, R_OUT, D.TRAY_Z0, Z_RIM)
    t = fillet(shell.edges().group_by(Axis.Z)[0], 2.0)
    fl = _rr_prism(FL_W, FL_D, R_FL, Z_RIM - D.TRAY_FLANGE_T, Z_RIM)
    t += fillet(fl.edges().group_by(Axis.Z)[0], 1.5)
    t -= _rr_prism(IN_W, IN_D, R_IN, Z_FLOOR_TOP, Z_RIM + D.EPS)

    # O-ring groove on the wall line (centreline = wall outer face)
    t -= _ring(OUT_W, OUT_D, R_OUT, D.GROOVE_W, Z_GROOVE0, Z_RIM + D.EPS)

    # Shear bulkhead + harness pass-through
    y_in0, y_in1 = D.TRAY_Y0 + D.TRAY_WALL, D.TRAY_Y1 - D.TRAY_WALL
    t += box(D.BULKHEAD_X0, D.BULKHEAD_X1, y_in0 - 0.5, y_in1 + 0.5, Z_FLOOR_TOP - 0.5, Z_RIM)
    t -= box(D.BULKHEAD_X0 - D.EPS, D.BULKHEAD_X1 + D.EPS, 8.0, 24.0, Z_FLOOR_TOP, Z_FLOOR_TOP + 10.0)   # v4: 16 x 10

    # Floor rib grid (avionics bay): 1.5 x 4 mm
    for yc in (-10.0, 15.0):
        t += box(D.BULKHEAD_X1 - 0.5, D.TRAY_X - D.TRAY_WALL + 0.5, yc - 0.75, yc + 0.75, Z_FLOOR_TOP - 0.5, Z_FLOOR_TOP + 4.0)
    for xc in (30.0, 90.0):
        t += box(xc - 0.75, xc + 0.75, y_in0 - 0.5, y_in1 + 0.5, Z_FLOOR_TOP - 0.5, Z_FLOOR_TOP + 4.0)
    # ribs stop 1 mm short of the under-board thermal bar
    t -= box(BAR[0] - 1.0, BAR[1] + 1.0, y_in0 - 1.0, y_in1 + D.EPS, Z_FLOOR_TOP, Z_FLOOR_TOP + 4.5)

    # M5 counter-bored clamp pads
    for sx in (-1, 1):
        x = sx * D.CLAMP_PAD_X
        t += cyl_z(D.CLAMP_PAD_D, Z_FLOOR_TOP - 0.5, Z_FLOOR_TOP + D.CLAMP_PAD_H, x, D.BEAM_Y)
        t -= cyl_z(D.CLAMP_CB_D, Z_FLOOR_TOP + 3.0, Z_FLOOR_TOP + D.CLAMP_PAD_H + D.EPS, x, D.BEAM_Y)
        t -= cyl_z(5.5, D.TRAY_Z0 - D.EPS, Z_FLOOR_TOP + 3.0 + D.EPS, x, D.BEAM_Y)

    # Blind lid-screw taps (never through the flange -> no leak path)
    for x, y in LID_SCREWS:
        t -= cyl_z(3.0, Z_RIM - D.TRAY_FLANGE_T + 0.6, Z_RIM + D.EPS, x, y)
    for x, y in HANGER_HOLES:
        t -= cyl_z(3.4, D.TRAY_Z0 - D.EPS, Z_FLOOR_TOP + D.EPS, x, y)
    for sx in (-1, 1):
        s = "R" if sx > 0 else "L"
        t -= cyl_x(D.GLAND_WALL_D[s], sx * (D.TRAY_X + D.EPS), sx * (D.TRAY_X - D.TRAY_WALL - D.EPS),
                   D.GLAND_WALL_Y[s], D.GLAND_WALL_Z)
    t -= cyl_z(8.0, D.TRAY_Z0 - D.EPS, Z_FLOOR_TOP + D.EPS, *D.GLAND_FLOOR_XY)
    t -= cyl_x(D.GLAND_STOP_D, -(D.TRAY_X + D.EPS), -(D.TRAY_X - D.TRAY_WALL - D.EPS), D.GLAND_STOP_Y, D.GLAND_STOP_Z)

    # Front-wall ePTFE breather, rear-wall heatsink window + through-bolts
    vx, vz = D.VENT_POS
    t -= _cyl_y(D.VENT_THREAD_D + 0.2, D.TRAY_Y0 - D.EPS, D.TRAY_Y0 + D.TRAY_WALL + D.EPS, vx, vz)
    jx, jz = D.JACK_POS
    t -= _cyl_y(D.JACK_HOLE_D, D.TRAY_Y0 - D.EPS, D.TRAY_Y0 + D.TRAY_WALL + D.EPS, jx, jz)
    wx0, wx1, wz0, wz1 = D.HS_WINDOW
    t -= box(wx0, wx1, D.TRAY_Y1 - D.TRAY_WALL - D.EPS, D.TRAY_Y1 + D.EPS, wz0, wz1)
    for x, z in HS_BOLTS:                       # v5: captive-nut bosses (no spanner needed inside)
        y_in = D.TRAY_Y1 - D.TRAY_WALL
        t += _cyl_y(D.HS_NUT_BOSS_D, y_in - HS_NUT_DEPTH, y_in + 0.5, x, z)
        t -= _cyl_y(3.4, y_in - HS_NUT_DEPTH - D.EPS, D.TRAY_Y1 + D.EPS, x, z)
        t -= Pos(x, y_in - HS_NUT_DEPTH - D.EPS, z) * Rot(-90, 0, 0) * extrude(
            RegularPolygon((5.5 + 0.15) / 2 / math.cos(math.radians(30)), 6), HS_NUT_DEPTH + D.EPS)

    # Battery bay: locating cleats + hold-down bosses
    bx0, bx1 = D.BATT_X0, D.BATT_X0 + D.BATT_L
    by0, by1 = D.BATT_Y0, D.BATT_Y0 + D.BATT_W
    c, zc0, zc1 = D.BATT_CLR, Z_FLOOR_TOP - 0.5, Z_FLOOR_TOP + D.BATT_CLEAT_H
    t += box(bx0 + 8, bx1 - 8, by0 - c - 1.5, by0 - c, zc0, zc1)
    t += box(bx0 + 8, bx1 - 8, by1 + c, by1 + c + 1.5, zc0, zc1)
    t += box(bx1 + c, bx1 + c + 1.5, by0 + 8, by1 - 8, zc0, zc1)
    t += box(-D.TRAY_X + D.TRAY_WALL - 0.5, bx0 - c, by0 + 8, by1 - 8, zc0, zc1)
    for y in D.RETAINER_BOSS_Y:
        t += cyl_z(8.0, Z_FLOOR_TOP - 0.5, D.RETAINER_BOSS_TOP, D.RETAINER_X, y)
        t -= cyl_z(3.0, Z_FLOOR_TOP + 0.5, D.RETAINER_BOSS_TOP + D.EPS, D.RETAINER_X, y)
    return t


def silicone_cord():
    """Ø2 silicone cord, 30 % compressed (modelled at its squeezed 2.3 x 1.4 section)."""
    return _ring(OUT_W, OUT_D, R_OUT, D.CORD_W, Z_GROOVE0, Z_CORD1)


def lid():
    l = _rr_prism(FL_W, FL_D, R_FL, Z_RIM, Z_LID_TOP)
    l = fillet(l.edges().group_by(Axis.Z)[-1], 1.5)
    l += _ring(OUT_W, OUT_D, R_OUT, D.TONGUE_W, Z_CORD1, Z_RIM + 0.01)          # seal tongue
    # PCB v4 plug rows: top row at tray X 46..53, bottom row at X -2.6..4.2 (PCB_OX - PCB_KY1 + 0.3 ..)
    row2 = D.PCB_OX - D.PCB_KY1                                                # -3.0
    for yc in (-20.0, 30.0):                                                  # stiffening ribs
        # ribs stop either side of both JST plug rows so the wires can bend under the lid
        for xa, xb in ((-D.TRAY_X + 6, D.BULKHEAD_X0 - 2), (D.BULKHEAD_X1 + 2, row2 - 4.0), (row2 + 15.0, 36.0),
                       (60.0, D.TRAY_X - 6)):
            l += box(xa, xb, yc - 0.8, yc + 0.8, Z_RIM - 2.0, Z_RIM + 0.01)
    for x, y in LID_SCREWS:
        l -= cyl_z(3.4, Z_RIM - D.EPS, Z_LID_TOP + D.EPS, x, y)
    return l


def sun_shield():
    """White ASA radiation shield: 10 mm through-ventilated gap, 6 hollow posts."""
    with BuildSketch(Plane.XY.offset(Z_SHIELD0)) as sk:
        with Locations((0, YC)):
            RectangleRounded(D.SHIELD_W, D.SHIELD_D, 14.0)
    s = extrude(sk.sketch, D.SHIELD_T)
    s = fillet(s.edges().group_by(Axis.Z)[-1], 1.2)
    for yc in (-25.0, 35.0):                                                  # underside ribs
        s += box(-D.SHIELD_W / 2 + 10, D.SHIELD_W / 2 - 10, yc - 0.8, yc + 0.8, Z_SHIELD0 - 1.5, Z_SHIELD0 + 0.01)
    for x, y in SHIELD_SCREWS:
        s += cyl_z(9.0, Z_LID_TOP, Z_SHIELD0 + 0.01, x, y)
        s -= cyl_z(3.4, Z_LID_TOP - D.EPS, Z_SHIELD1 + D.EPS, x, y)
        s -= cyl_z(6.4, Z_SHIELD1 - 1.8, Z_SHIELD1 + D.EPS, x, y)             # head counterbore
    with BuildSketch(Plane.XY.offset(Z_SHIELD1)) as tx:
        with Locations((0, YC)):
            Text("ARC", 16.0)
    s -= extrude(tx.sketch, -0.5)                                             # debossed identity
    return s


# --------------------------------------------------------------------------
# Breather, heatsink, thermal path
# --------------------------------------------------------------------------
def eptfe_vent():
    vx, vz = D.VENT_POS
    y_out = D.TRAY_Y0
    cap = _cyl_y(18.0, y_out - 7.0, y_out, vx, vz)
    cap = fillet(cap.edges().group_by(Axis.Y)[0], 3.0)
    for k in range(4):                                                        # side vent slots
        a = math.radians(45 + 90 * k)
        cap -= box(vx + 7.0 * math.cos(a) - 1.5, vx + 7.0 * math.cos(a) + 1.5, y_out - 3.5, y_out - 1.5,
                   vz + 7.0 * math.sin(a) - 1.5, vz + 7.0 * math.sin(a) + 1.5)
    thread = _cyl_y(D.VENT_THREAD_D, y_out, y_out + D.TRAY_WALL + 3.0, vx, vz)
    return cap + thread - _cyl_y(4.0, y_out - 5.0, y_out + D.TRAY_WALL + 3.0 + D.EPS, vx, vz)


def dc_jack():
    """IP67 5.5x2.1 DC charge jack: flange + capped plug face outside, threaded body + lugs inside."""
    jx, jz = D.JACK_POS
    y_out = D.TRAY_Y0
    face = _cyl_y(D.JACK_FLANGE_D, y_out - D.JACK_CAP_L, y_out, jx, jz)
    face = fillet(face.edges().group_by(Axis.Y)[0], 2.0)
    body = _cyl_y(D.JACK_THREAD_D, y_out, y_out + D.JACK_BODY_L, jx, jz)
    return face + body


def jack_nut():
    jx, jz = D.JACK_POS
    return _hex_nut_y(D.JACK_NUT_AF, D.JACK_NUT_T, D.JACK_THREAD_D, jx, D.TRAY_Y0 + D.TRAY_WALL, jz)


def vent_nut():
    vx, vz = D.VENT_POS
    return _hex_nut_y(17.0, 3.0, D.VENT_THREAD_D, vx, D.TRAY_Y0 + D.TRAY_WALL, vz)


def heatsink():
    hs = box(D.HS_X0, D.HS_X1, HS_Y0, HS_Y1, D.HS_Z0, D.HS_Z1)
    for xc in FIN_X:
        hs += box(xc - D.HS_FIN_T / 2, xc + D.HS_FIN_T / 2, HS_Y1 - 0.01, HS_Y1 + D.HS_FIN_H, D.HS_Z0, D.HS_Z1)
    for x, z in HS_BOLTS:                                     # vertical slots: drop-to-compress assembly
        hs -= _cyl_y(3.4, HS_Y0 - D.EPS, HS_Y1 + D.EPS, x, z)
        hs -= _cyl_y(3.4, HS_Y0 - D.EPS, HS_Y1 + D.EPS, x, z + D.HS_DROP)
        hs -= _cyl_y(3.4, HS_Y0 - D.EPS, HS_Y1 + D.EPS, x, z - 0.3)
        hs -= box(x - 1.7, x + 1.7, HS_Y0 - D.EPS, HS_Y1 + D.EPS, z - 0.3, z + D.HS_DROP)
    for x in BAR_SCREWS_X:
        hs -= _cyl_y(3.4, HS_Y0 - D.EPS, HS_Y1 + D.EPS, x, (BAR[4] + BAR[5]) / 2)
    return hs


def heatsink_gasket():
    g = box(D.HS_X0, D.HS_X1, D.TRAY_Y1, HS_Y0, D.HS_Z0, D.HS_Z1)
    wx0, wx1, wz0, wz1 = D.HS_WINDOW
    g -= box(wx0 - 2, wx1 + 2, D.TRAY_Y1 - 1, HS_Y0 + 1, wz0 - 1, wz1 + 1)
    for x, z in HS_BOLTS:
        g -= _cyl_y(3.4, D.TRAY_Y1 - 1, HS_Y0 + 1, x, z)
    return g


def thermal_bridge():
    """Al 6063 bar under the carrier: pad on top, rear end through the wall window onto the heatsink."""
    x0, x1, y0, y1, z0, z1 = BAR
    b = box(x0, x1, y0, y1, z0, z1)
    b = fillet(b.edges().filter_by(Axis.X).group_by(Axis.Y)[0], 1.0)
    for x in BAR_SCREWS_X:
        b -= _cyl_y(3.0, y1 - 8.0, y1 + D.EPS, x, (z0 + z1) / 2)                # M3 tap (thread major)
    b -= box(x0 + 4, x1 - 4, y0 + 4, D.PCB_OY - 100.0, z0 - D.EPS, z0 + D.BAR_T - 3.0)  # under-side weight pocket (cool end)
    return b


def thermal_pad():
    x0, x1, y0, y1 = PAD
    return box(x0, x1, y0, y1, D.BAR_Z1, Z_PCB0)


# --------------------------------------------------------------------------
# Payloads
# --------------------------------------------------------------------------
def battery():
    """3S1P 18650 pack: three cells side by side under heat-shrink (stadium section)."""
    yc, zc = D.BATT_Y0 + D.BATT_W / 2, Z_FLOOR_TOP + D.BATT_H / 2
    with BuildSketch(Plane.YZ.offset(D.BATT_X0)) as sk:
        with Locations((yc, zc)):
            RectangleRounded(D.BATT_W, D.BATT_H, D.BATT_H / 2 - 0.01)
    p = extrude(sk.sketch, D.BATT_L)
    for dy in (-18.0, 18.0):                                                  # shrink-wrap valleys
        p -= cyl_x(1.2, D.BATT_X0 - D.EPS, D.BATT_X0 + D.BATT_L + D.EPS, yc + dy / 2, zc + D.BATT_H / 2 + 0.25)
    p += box(D.BATT_X0 + 2.0, D.BATT_X0 + 7.0, D.BATT_Y0 - 1.2, D.BATT_Y0 + 2.0, zc - 5.0, zc + 6.0)  # 10 A BMS bulge
    return p


def pcb():
    """Real ARC carrier PCB v5 (with the LoRaWAN radio tab) + ESP32-DevKitC stack (see carrier_pcb.py).
    The radio module itself is its own part."""
    return carrier_pcb(Z_PCB0)


def lora_antenna():
    """868 MHz FPC antenna (radio kit) on its adhesive, under the lid over the radio tab."""
    return box(D.ANT_X0, D.ANT_X0 + D.ANT_L, D.ANT_Y0, D.ANT_Y0 + D.ANT_W, Z_RIM - D.ANT_T, Z_RIM)


def tpu_isolator(x, y):
    z0 = Z_FLOOR_TOP
    iso = cyl_z(6.0, z0, z0 + D.PCB_STANDOFF_H, x, y)
    iso -= cyl_z(6.5, z0 + 3.5, z0 + 6.5, x, y) - cyl_z(4.2, z0, z0 + 10, x, y)   # damping waist
    return iso - cyl_z(3.0, z0 - D.EPS, z0 + D.PCB_STANDOFF_H + D.EPS, x, y)   # M3 thread-forming


def battery_retainer():
    x0, x1 = D.RETAINER_X - D.RETAINER_W / 2, D.RETAINER_X + D.RETAINER_W / 2
    z_bar = Z_FLOOR_TOP + D.BATT_H
    ya, yb = D.RETAINER_BOSS_Y
    r = box(x0, x1, ya - 2.5, yb + 2.5, z_bar, z_bar + D.RETAINER_T)
    for y in (ya, yb):
        r += box(x0, x1, y - 2.5, y + 2.5, D.RETAINER_BOSS_TOP, z_bar)
        r -= cyl_z(3.4, D.RETAINER_BOSS_TOP - D.EPS, z_bar + D.RETAINER_T + D.EPS, D.RETAINER_X, y)
    r -= box(x0 + 4, x1 - 4, ya + 6, yb - 6, z_bar + 1.2, z_bar + D.RETAINER_T + D.EPS)
    return r


def grommet(axis, c0, c1, wall0, wall1, hole=8.0, bore=4.0):
    a, b = min(wall0, wall1), max(wall0, wall1)
    if axis == "x":
        g = cyl_x(hole - D.PRESS, a, b, c0, c1) + cyl_x(hole + 3.0, a - 1.0, a, c0, c1) + cyl_x(hole + 3.0, b, b + 1.0, c0, c1)
        return g - cyl_x(bore, a - 1.0 - D.EPS, b + 1.0 + D.EPS, c0, c1)
    g = cyl_z(8.0 - D.PRESS, a, b, c0, c1) + cyl_z(11.0, a - 1.0, a, c0, c1) + cyl_z(11.0, b, b + 1.0, c0, c1)
    return g - cyl_z(4.0, a - 1.0 - D.EPS, b + 1.0 + D.EPS, c0, c1)


CLAMP_SEAT_Z = Z_FLOOR_TOP + 3.0                       # counterbore floor


def m5_clamp(x, seat_z=CLAMP_SEAT_Z):
    """M5 x 12 SHCS on its washer (head seat = washer top)."""
    return screw_z_down("M5", x, D.BEAM_Y, seat_z + D.CLAMP_WASHER_T, D.CLAMP_SCREW_L, head="shcs")


def clamp_washer(x, seat_z=CLAMP_SEAT_Z):
    """DIN 125-A M5 washer on the counterbore floor (spreads the 1 N·m clamp over the printed pad)."""
    return (cyl_z(D.CLAMP_WASHER_OD, seat_z, seat_z + D.CLAMP_WASHER_T, x, D.BEAM_Y)
            - cyl_z(D.CLAMP_WASHER_ID, seat_z - D.EPS, seat_z + D.CLAMP_WASHER_T + D.EPS, x, D.BEAM_Y))


# Sealed-penetration registry: every opening in the enclosure -> the part that closes it
PENETRATIONS = [
    ("lid perimeter", "silicone_cord"),
    ("L wall Ø8 harness", "L_wall_grommet"),
    ("L wall Ø8 end-stop leads", "L_stop_grommet"),
    ("R wall Ø8 harness", "R_wall_grommet"),
    ("floor Ø8 blower harness", "floor_grommet"),
    ("front wall Ø12.2 breather", "eptfe_vent_M12"),
    ("front wall Ø11 charge jack", "dc_jack_5521"),
    ("rear wall low bar window", "heatsink_gasket"),
    ("4x rear wall Ø3.4 bolts", "heatsink_gasket"),
    ("2x floor Ø3.4 hanger holes", "L_hanger_M3x8"),
    ("2x floor Ø5.5 clamp holes", "L_clamp_washer_M5"),
    ("16x lid screw taps", "tray"),          # blind taps: closed by the tray itself
]


# --------------------------------------------------------------------------
def build_tray() -> list[Part]:
    geo = [
        ("crossbeam_2020", crossbeam(), D.RHO_AL6063, None, C_AL, "spine"),
        ("tray", tray(), D.RHO_PACF, None, C_PACF, "pod"),
        ("silicone_cord", silicone_cord(), D.RHO_SILICONE, None, C_SIL, "pod"),
        ("lid_ASA", lid(), D.RHO_ASA, None, C_ASA, "pod"),
        ("sun_shield_ASA", sun_shield(), D.RHO_ASA, None, C_ASA, "pod"),
        ("battery_3S1P", battery(), None, D.MASS_BATTERY, C_BATT, "pod"),
        ("pcb_ARC_carrier_v5", pcb(), None, D.MASS_PCB, C_PCB, "pod"),
        ("lora_radio_RAK3172", lora_radio(Z_PCB0), None, D.MASS_RADIO, C_STEEL, "pod"),
        ("lora_antenna_fpc", lora_antenna(), None, D.MASS_ANTENNA, (0.75, 0.55, 0.15), "pod"),
        ("thermal_pad", thermal_pad(), D.RHO_THERMAL_PAD, None, C_PAD, "pod"),
        ("thermal_bridge_Al", thermal_bridge(), D.RHO_AL6063, None, C_AL, "pod"),
        ("heatsink_Al", heatsink(), D.RHO_AL6063, None, C_HS, "pod"),
        ("heatsink_gasket", heatsink_gasket(), D.RHO_EPDM, None, C_EPDM, "pod"),
        ("eptfe_vent_M12", eptfe_vent(), None, 4.0, C_VENT, "pod"),
        ("vent_nut_M12", vent_nut(), None, 1.5, C_VENT, "pod"),
        ("dc_jack_5521", dc_jack(), None, D.MASS_DC_JACK, C_VENT, "pod"),
        ("jack_nut_M8", jack_nut(), D.RHO_BRASS, None, C_VENT, "pod"),
        ("battery_retainer", battery_retainer(), D.RHO_ASA, None, C_ASA, "pod"),
    ]
    for sx, tag in ((-1, "L"), (1, "R")):
        geo.append((f"{tag}_tnut_M5", tnut_m5(sx * D.CLAMP_PAD_X), D.RHO_STEEL, None, C_STEEL, "spine"))
        geo.append((f"{tag}_clamp_M5_SHCS", m5_clamp(sx * D.CLAMP_PAD_X), D.RHO_STEEL, None, C_STEEL, "spine"))
        geo.append((f"{tag}_clamp_washer_M5", clamp_washer(sx * D.CLAMP_PAD_X), D.RHO_STEEL, None, C_STEEL, "spine"))
    for i, (x, y) in enumerate(PCB_HOLES):
        geo.append((f"tpu_isolator_{i}", tpu_isolator(x, y), D.RHO_TPU, None, C_TPU, "pod"))
        geo.append((f"pcb_M3x8_{i}", screw_z_down("M3", x, y, Z_PCB1, 8.0, head="shcs"), D.RHO_STEEL, None, C_STEEL, "pod"))  # Ø5.5 head: 1.0 mm clear of every courtyard (v5)
    for x, y in HANGER_HOLES:
        tag = "L" if x < 0 else "R"
        geo.append((f"{tag}_hanger_M3x8", screw_z_down("M3", x, y, Z_FLOOR_TOP, 7.0), D.RHO_STEEL, None, C_STEEL, "pod"))
    z_ret_top = Z_FLOOR_TOP + D.BATT_H + D.RETAINER_T
    for i, y in enumerate(D.RETAINER_BOSS_Y):
        geo.append((f"retainer_M3x20_{i}", screw_z_down("M3", D.RETAINER_X, y, z_ret_top, 20.0),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
    for sx, tag in ((-1, "L"), (1, "R")):
        w0 = sx * (D.TRAY_X - D.TRAY_WALL)
        geo.append((f"{tag}_wall_grommet", grommet("x", D.GLAND_WALL_Y[tag], D.GLAND_WALL_Z, w0, sx * D.TRAY_X,
                                                   D.GLAND_WALL_D[tag], D.GLAND_WALL_BORE[tag]),
                    D.RHO_TPU, None, C_TPU, "pod"))
    geo.append(("floor_grommet", grommet("z", *D.GLAND_FLOOR_XY, D.TRAY_Z0, Z_FLOOR_TOP), D.RHO_TPU, None, C_TPU, "pod"))
    geo.append(("L_stop_grommet", grommet("x", D.GLAND_STOP_Y, D.GLAND_STOP_Z, -(D.TRAY_X - D.TRAY_WALL), -D.TRAY_X,
                                          D.GLAND_STOP_D, D.GLAND_STOP_BORE), D.RHO_TPU, None, C_TPU, "pod"))
    for i, (x, z) in enumerate(HS_BOLTS):
        geo.append((f"hs_bolt_M3x10_{i}", _screw_y_out("M3", x, z, HS_Y1, 10.5, head="button"),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
        geo.append((f"hs_captive_nut_M3_{i}", _hex_nut_y(5.5, 2.4, 3.0, x, D.TRAY_Y1 - D.TRAY_WALL - 2.4, z),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
    for i, x in enumerate(BAR_SCREWS_X):
        geo.append((f"bar_M3x10_{i}", _screw_y_out("M3", x, (BAR[4] + BAR[5]) / 2, HS_Y1, 10.0),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
    for i, (x, y) in enumerate(PLAIN_LID_SCREWS):
        geo.append((f"lid_M3x6_{i:02d}", screw_z_down("M3", x, y, Z_LID_TOP, 6.0), D.RHO_STEEL, None, C_STEEL, "pod"))
    for i, (x, y) in enumerate(SHIELD_SCREWS):        # base only (kits.BASE_ONLY): short screws when no sun shield
        geo.append((f"lid_M3x6_{len(PLAIN_LID_SCREWS) + i}", screw_z_down("M3", x, y, Z_LID_TOP, 6.0),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
    z_seat = Z_SHIELD1 - 1.8
    for i, (x, y) in enumerate(SHIELD_SCREWS):
        geo.append((f"shield_M3x16_{i}", screw_z_down("M3", x, y, z_seat, z_seat - (Z_RIM - 3.0)),
                    D.RHO_STEEL, None, C_STEEL, "pod"))
    return [Part(n, single_solid(s, n), density=r, mass_g=m, color=c, group=g) for n, s, r, m, c, g in geo]


if __name__ == "__main__":
    for p in build_tray():
        bb = p.shape.bounding_box()
        print(f"{p.name:<22} {p.mass:7.2f} g  X[{bb.min.X:7.1f},{bb.max.X:6.1f}] Y[{bb.min.Y:6.1f},{bb.max.Y:6.1f}] "
              f"Z[{bb.min.Z:6.2f},{bb.max.Z:6.2f}]")
