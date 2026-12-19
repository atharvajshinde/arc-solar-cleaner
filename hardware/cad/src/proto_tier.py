"""
ARC — Proto tier parts (the first robot, under ₹13,000)
=================================================================
Core parts swapped for bought (COTS) modules and plain PETG prints (kits.PROTO_REPLACEMENTS says which).
Every size comes from datums.py section 8, where each COTS number is labelled PUBLISHED or ASSUMED.

  * PETG box + flat cover in place of the PA-CF tray and ASA lid: same two M5 clamp pads onto the beam
    (the core washer + M5 x 12 clamp stack is unchanged), off-centre X -150..+90 so the battery balances
    the 25GA. No groove, heatsink window, captive nuts or glands: three cable holes with a 0.5 mm chamfer, each with a
    printed TPU grommet (10 Dec 2026).
  * Owned 2S 18650 holder + 2 cells, held by cleats and a printed strap, charged through a panel DC socket in the
    front wall (cover on).
  * Perfboard with the owned ESP32 dev board (on female headers), two DRV8833 modules, the owned INA219
    and a Mini360 buck, on four printed bosses. No carrier PCB, no radio.
  * Roller: plain 40 mm uPVC pipe cut square, printed PETG end plugs and the product's two TPU chevron flail
    collars bored to the pipe (10 Dec 2026; the 3 Dec cut had a foam wrap instead). Microfibre strips are stuck on
    the crest tops (a household cloth; the product's slide-in pile strips are not bought). The TPU parts: the collars,
    the three box grommets here, and the motor grommets and cap gaskets (kits.PROTO_MATERIALS).

Authored in the global frame (datums.py), like every other module.
"""

from __future__ import annotations

import math

from build123d import Align, Axis, BuildSketch, Cone, Locations, Plane, Pos, RectangleRounded, Rot, Text, extrude, fillet

from . import datums as D
from .armored_tray import _cyl_y, _hex_nut_y, grommet
from .primitives import Part, box, cyl_x, cyl_z, mirror_x, screw_z_down, single_solid

C_PETG = (0.20, 0.45, 0.70)
C_PETG_COVER = (0.85, 0.87, 0.90)
C_FR4 = (0.10, 0.45, 0.20)
C_MOD = (0.55, 0.10, 0.45)
C_ESP = (0.10, 0.10, 0.12)
C_CELL = (0.15, 0.35, 0.75)
C_HOLDER = (0.08, 0.08, 0.08)
C_STEEL = (0.78, 0.78, 0.80)
C_UPVC = (0.90, 0.90, 0.86)
C_FOAM = (0.20, 0.20, 0.22)
C_TPU = (0.85, 0.40, 0.10)

X0, X1, Y0, Y1 = D.PROTO_BOX_X0, D.PROTO_BOX_X1, D.PROTO_BOX_Y0, D.PROTO_BOX_Y1
W = D.PROTO_WALL
XC, YC = (X0 + X1) / 2, (Y0 + Y1) / 2
Z0 = D.TRAY_Z0                                  # box underside on the beam top (55.0)
Z_FLOOR = Z0 + D.PROTO_FLOOR                    # 58.0
Z_RIM = D.PROTO_RIM_Z
Z_COVER1 = Z_RIM + D.PROTO_COVER_T
CLAMP_SEAT_Z = Z_FLOOR + 3.0                    # same seat as the tray: the core clamp stack fits unchanged

# Cover screws: 4 corners + middle of each long side (bosses inside the wall)
_ci = D.PROTO_COVER_BOSS_D / 2 + W - 1.0
COVER_MID_X = -63.5                             # beside the holder end, outboard of its side cleats (and the clamp pad)
COVER_SCREWS = [(X0 + _ci, Y0 + _ci), (X1 - _ci, Y0 + _ci), (X0 + _ci, Y1 - _ci), (X1 - _ci, Y1 - _ci),
                (COVER_MID_X, Y0 + _ci), (COVER_MID_X, Y1 - _ci)]
COVER_SCREW_L = 8.0

# Battery: holder corner, cells along X
BX0, BY0 = D.PROTO_BATT_X0, D.PROTO_BATT_Y0
BX1, BY1 = BX0 + D.PROTO_HOLDER_L, BY0 + D.PROTO_HOLDER_W
CELL_YS = (BY0 + D.PROTO_HOLDER_W / 2 - D.PROTO_CELL_PITCH / 2, BY0 + D.PROTO_HOLDER_W / 2 + D.PROTO_CELL_PITCH / 2)
CELL_Z = Z_FLOOR + D.PROTO_HOLDER_BASE_T + D.PROTO_CELL_D / 2
CELL_TOP = CELL_Z + D.PROTO_CELL_D / 2
CELL_X0 = (BX0 + BX1) / 2 - D.PROTO_CELL_L / 2
STRAP_X = (BX0 + BX1) / 2
STRAP_BOSS_Y = (BY0 - 4.5, BY1 + 4.5)
STRAP_BOSS_D = 8.0
STRAP_SCREW_L = 10.0
CLEAT_H, CLEAT_CLR = 4.0, 0.3

# Perfboard and modules
PX0, PY0 = D.PROTO_PERF_X0, D.PROTO_PERF_Y0
PX1, PY1 = PX0 + D.PROTO_PERF_L, PY0 + D.PROTO_PERF_W
Z_PERF0 = Z_FLOOR + D.PROTO_STANDOFF_H
Z_PERF1 = Z_PERF0 + D.PROTO_PERF_T
_h = D.PROTO_PERF_HOLE_IN
PERF_HOLES = [(PX0 + _h, PY0 + _h), (PX1 - _h, PY0 + _h), (PX0 + _h, PY1 - _h), (PX1 - _h, PY1 - _h)]
PERF_SCREW_L = 8.0
# module corners on the board (X0, Y0); the ESP32's USB end faces -X
ESP32_XY = (PX0 + 8.0, PY1 - D.PROTO_ESP32_W - 3.0)
DRV_DRIVE_XY = (PX1 - D.PROTO_DRV_L - 5.0, PY0 + 6.0)
DRV_ROLLER_XY = (PX1 - D.PROTO_DRV_L - 5.0, PY0 + 6.0 + D.PROTO_DRV_W + 4.0)
INA_XY = (PX0 + 6.0, PY0 + 6.0)
BUCK_XY = (PX0 + 6.0 + D.PROTO_INA_L + 5.0, PY0 + 6.0)

# Cable exits (Z, Y), each hole chamfered 0.5 mm with a TPU grommet: left = left N20 lead / end-stop leads, right = right N20 + 25GA
GROMMET_Z = 78.0
GROMMETS = {"L_wall": (-1, -20.0, 8.0, D.GLAND_WALL_BORE["L"]),
            "L_stop": (-1, -33.0, D.GLAND_STOP_D, D.GLAND_STOP_BORE),
            "R_wall": (+1, 0.0, 10.0, D.GLAND_WALL_BORE["R"])}


def _rr(x0, x1, y0, y1, r, z0, z1):
    with BuildSketch(Plane.XY.offset(z0)) as sk:
        with Locations(((x0 + x1) / 2, (y0 + y1) / 2)):
            RectangleRounded(x1 - x0, y1 - y0, r)
    return extrude(sk.sketch, z1 - z0)


# --------------------------------------------------------------------------
# Box and cover
# --------------------------------------------------------------------------
def proto_box(eggs: bool = True):
    r = D.PROTO_CORNER_R
    b = _rr(X0, X1, Y0, Y1, r, Z0, Z_RIM)
    b = fillet(b.edges().group_by(Axis.Z)[0], 1.5)
    b -= _rr(X0 + W, X1 - W, Y0 + W, Y1 - W, r - W, Z_FLOOR, Z_RIM + D.EPS)
    # M5 clamp pads onto the beam: same counterbore as the tray (Ø9.5 from 3 mm above the floor)
    for sx in (-1, 1):
        x = sx * D.CLAMP_PAD_X
        b += cyl_z(D.CLAMP_PAD_D, Z_FLOOR - 0.5, Z_FLOOR + D.CLAMP_PAD_H, x, D.BEAM_Y)
        b -= cyl_z(D.CLAMP_CB_D, CLAMP_SEAT_Z, Z_FLOOR + D.CLAMP_PAD_H + D.EPS, x, D.BEAM_Y)
        b -= cyl_z(5.5, Z0 - D.EPS, CLAMP_SEAT_Z + D.EPS, x, D.BEAM_Y)
    # cover-screw bosses (blind M3 pilot from the rim)
    for x, y in COVER_SCREWS:
        b += cyl_z(D.PROTO_COVER_BOSS_D, Z_FLOOR - 0.5, Z_RIM, x, y)
        b -= cyl_z(3.0, Z_RIM - COVER_SCREW_L - 1.0, Z_RIM + D.EPS, x, y)
    # perfboard bosses
    for x, y in PERF_HOLES:
        b += cyl_z(6.0, Z_FLOOR - 0.5, Z_PERF0, x, y)
        b -= cyl_z(3.0, Z_PERF0 - PERF_SCREW_L + D.PROTO_PERF_T - 0.5, Z_PERF0 + D.EPS, x, y)
    # battery cleats (holder ends and sides) and the strap bosses
    c, z1 = CLEAT_CLR, Z_FLOOR + CLEAT_H
    b += box(BX1 + c, BX1 + c + 1.5, BY0 + 6, BY1 - 6, Z_FLOOR - 0.5, z1)
    b += box(BX0 + 10, BX1 - 10, BY0 - c - 1.5, BY0 - c, Z_FLOOR - 0.5, z1)
    b += box(BX0 + 10, BX1 - 10, BY1 + c, BY1 + c + 1.5, Z_FLOOR - 0.5, z1)
    for y in STRAP_BOSS_Y:
        b += cyl_z(STRAP_BOSS_D, Z_FLOOR - 0.5, CELL_TOP, STRAP_X, y)
        b -= cyl_z(3.0, CELL_TOP - STRAP_SCREW_L + D.PROTO_STRAP_T - 0.5, CELL_TOP + D.EPS, STRAP_X, y)
    # power switch cut-out in the front wall
    sx_, sz_ = D.PROTO_SWITCH_XZ
    cw, ch = D.PROTO_SWITCH_CUT
    b -= box(sx_ - cw / 2, sx_ + cw / 2, Y0 - D.EPS, Y0 + W + D.EPS, sz_ - ch / 2, sz_ + ch / 2)
    pk = D.PROTO_SWITCH_POCKET                                     # snap clips grip at most 1.5: thin the wall from inside
    b -= box(sx_ - cw / 2 - pk, sx_ + cw / 2 + pk, Y0 + D.PROTO_SWITCH_PANEL_T, Y0 + W + D.EPS,
             sz_ - ch / 2 - pk, sz_ + ch / 2 + pk)
    # charge socket hole in the front wall
    jx, jz = D.PROTO_JACK_XZ
    b -= _cyl_y(D.JACK_HOLE_D, Y0 - D.EPS, Y0 + W + D.EPS, jx, jz)
    # cable exits
    for tag, (sx, y, hole, _bore) in GROMMETS.items():
        xw = X1 if sx > 0 else X0
        b -= cyl_x(hole, xw - W - D.EPS if sx > 0 else xw - D.EPS, xw + D.EPS if sx > 0 else xw + W + D.EPS, y, GROMMET_Z)
        for x_face, out in ((xw, sx), (xw - sx * W, -sx)):         # 45 degree chamfer on both faces: no sharp edge on a wire
            b -= Pos(x_face - out * D.PROTO_HOLE_CHAMFER, y, GROMMET_Z) * Rot(0, 90 * out, 0) * Cone(
                hole / 2, hole / 2 + 2 * D.PROTO_HOLE_CHAMFER, 2 * D.PROTO_HOLE_CHAMFER, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if eggs:                                                      # easter egg: home coordinates on the floor
        with BuildSketch(Plane(origin=(*D.EGG_BOX_XY, Z_FLOOR))) as sk:
            Text(D.EGG_BOX_TEXT, D.EGG_FONT)
        b -= extrude(sk.sketch, -D.EGG_DEPTH)
    return b


def proto_cover(eggs: bool = True):
    c = _rr(X0, X1, Y0, Y1, D.PROTO_CORNER_R, Z_RIM, Z_COVER1)
    c = fillet(c.edges().group_by(Axis.Z)[-1], 1.0)
    # locating lip inside the walls (1.5 deep), stops short of the bosses
    lip = _rr(X0 + W + 0.3, X1 - W - 0.3, Y0 + W + 0.3, Y1 - W - 0.3, D.PROTO_CORNER_R - W, Z_RIM - 1.5, Z_RIM + 0.01)
    lip -= _rr(X0 + W + 1.5, X1 - W - 1.5, Y0 + W + 1.5, Y1 - W - 1.5, D.PROTO_CORNER_R - W - 1, Z_RIM - 2, Z_RIM + 1)
    for x, y in COVER_SCREWS:
        lip -= cyl_z(D.PROTO_COVER_BOSS_D + 1.0, Z_RIM - 2, Z_RIM + 1, x, y)
    c += lip
    for x, y in COVER_SCREWS:
        c -= cyl_z(3.4, Z_RIM - 2, Z_COVER1 + D.EPS, x, y)
    if eggs:                                                      # easter egg: birth certificate on the underside,
        pl = Plane(origin=(*D.EGG_COVER_XY, Z_RIM), x_dir=(-1, 0, 0), z_dir=(0, 0, -1))   # reads with the cover flipped
        with BuildSketch(pl) as sk:
            Text(D.EGG_COVER_TEXT, D.EGG_FONT)
        c -= extrude(sk.sketch, -D.EGG_DEPTH)
    return c


def cover_screw(x, y):
    return screw_z_down("M3", x, y, Z_COVER1, COVER_SCREW_L)


# --------------------------------------------------------------------------
# Battery
# --------------------------------------------------------------------------
def holder_2s():
    """2 x 18650 holder: base, low side rails and the two spring/contact end walls (cells cut out)."""
    zb = Z_FLOOR + D.PROTO_HOLDER_BASE_T
    h = box(BX0, BX1, BY0, BY1, Z_FLOOR, zb)
    h += box(BX0, BX1, BY0, BY0 + 1.2, zb - 0.01, CELL_Z)                       # side rails up to the cell axis
    h += box(BX0, BX1, BY1 - 1.2, BY1, zb - 0.01, CELL_Z)
    h += box(BX0, BX0 + (D.PROTO_HOLDER_L - D.PROTO_CELL_L) / 2, BY0, BY1, zb - 0.01, Z_FLOOR + D.PROTO_HOLDER_H)
    h += box(BX1 - (D.PROTO_HOLDER_L - D.PROTO_CELL_L) / 2, BX1, BY0, BY1, zb - 0.01, Z_FLOOR + D.PROTO_HOLDER_H)
    for y in CELL_YS:
        h -= cyl_x(D.PROTO_CELL_D + 0.2, CELL_X0, CELL_X0 + D.PROTO_CELL_L, y, CELL_Z)
    return h


def cell_18650(y):
    return cyl_x(D.PROTO_CELL_D, CELL_X0 + 0.1, CELL_X0 + D.PROTO_CELL_L - 0.1, y, CELL_Z)


def strap():
    """Printed bar across both cells, screwed into the two bosses (it presses the cells into the holder)."""
    x0, x1 = STRAP_X - D.PROTO_STRAP_W / 2, STRAP_X + D.PROTO_STRAP_W / 2
    ya, yb = STRAP_BOSS_Y
    s = box(x0, x1, ya - STRAP_BOSS_D / 2, yb + STRAP_BOSS_D / 2, CELL_TOP, CELL_TOP + D.PROTO_STRAP_T)
    s = fillet(s.edges().filter_by(Axis.X).group_by(Axis.Z)[-1], 1.0)
    for y in (ya, yb):
        s -= cyl_z(3.4, CELL_TOP - D.EPS, CELL_TOP + D.PROTO_STRAP_T + D.EPS, STRAP_X, y)
    return s


def strap_screw(y):
    return screw_z_down("M3", STRAP_X, y, CELL_TOP + D.PROTO_STRAP_T, STRAP_SCREW_L)


# --------------------------------------------------------------------------
# Electronics
# --------------------------------------------------------------------------
def perfboard():
    p = box(PX0, PX1, PY0, PY1, Z_PERF0, Z_PERF1)
    for x, y in PERF_HOLES:
        p -= cyl_z(3.2, Z_PERF0 - D.EPS, Z_PERF1 + D.EPS, x, y)
    return p


def perf_screw(x, y):
    return screw_z_down("M3", x, y, Z_PERF1, PERF_SCREW_L)


def esp32_devkit():
    """Dev board on two female header rows (the rows are part of this envelope), WROOM can at the +X end."""
    x0, y0 = ESP32_XY
    L, Wd = D.PROTO_ESP32_L, D.PROTO_ESP32_W
    yc = y0 + Wd / 2
    rows = D.PROTO_ESP32_ROWS / 2
    zs = Z_PERF1 + D.PROTO_SOCKET_H
    e = None
    for sy in (-1, 1):
        r = box(x0 + 2.0, x0 + L - 2.0, yc + sy * rows - 1.27, yc + sy * rows + 1.27, Z_PERF1, zs + 0.01)
        e = r if e is None else e + r
    e += box(x0, x0 + L, y0, y0 + Wd, zs, zs + D.PROTO_ESP32_T)
    ml, mw, mh = D.PROTO_WROOM
    e += box(x0 + L - ml, x0 + L, yc - mw / 2 + 0.01, yc + mw / 2 - 0.01, zs + D.PROTO_ESP32_T - 0.01,
             zs + D.PROTO_ESP32_T + mh)
    e += box(x0 - 1.0, x0 + 5.0, yc - 4.0, yc + 4.0, zs + D.PROTO_ESP32_T - 0.01, zs + D.PROTO_ESP32_T + 2.9)  # micro-USB
    return e


def module(xy, l, w, h, hdr=D.PROTO_MOD_HDR_H):
    """A small bought board on the perfboard: header strip (soldered male header, or the female socket the
    module plugs into) + board + parts (h = board + parts)."""
    x0, y0 = xy
    zb = Z_PERF1 + hdr
    m = box(x0, x0 + l, y0, y0 + w, zb, zb + 1.6) + box(x0 + 2.0, x0 + l - 2.0, y0 + 2.0, y0 + w - 2.0, zb + 1.59, zb + h)
    m += box(x0 + 1.0, x0 + l - 1.0, y0 + 0.5, y0 + 3.0, Z_PERF1, zb + 0.01)
    return m


def power_switch():
    """Snap-in DPST rocker: bezel outside the front wall, body behind it."""
    x, z = D.PROTO_SWITCH_XZ
    bw, bh, bt = D.PROTO_SWITCH_BEZEL
    cw, ch = D.PROTO_SWITCH_CUT
    s = box(x - bw / 2, x + bw / 2, Y0 - bt, Y0, z - bh / 2, z + bh / 2)
    s += box(x - cw / 2 + 0.05, x + cw / 2 - 0.05, Y0 - 0.01, Y0 + D.PROTO_SWITCH_DEPTH, z - ch / 2 + 0.05, z + ch / 2 - 0.05)
    return s


def charge_socket():
    """Panel DC socket for the 2S charger: flange + plug face outside the front wall, threaded body + lugs inside."""
    jx, jz = D.PROTO_JACK_XZ
    face = _cyl_y(D.PROTO_JACK_FLANGE_D, Y0 - D.PROTO_JACK_FLANGE_T, Y0, jx, jz)
    face = fillet(face.edges().group_by(Axis.Y)[0], 0.5)
    return face + _cyl_y(D.JACK_THREAD_D, Y0, Y0 + D.PROTO_JACK_BODY_L, jx, jz)


def charge_socket_nut():
    jx, jz = D.PROTO_JACK_XZ
    return _hex_nut_y(D.JACK_NUT_AF, D.JACK_NUT_T, D.JACK_THREAD_D, jx, Y0 + W, jz)


# --------------------------------------------------------------------------
# Roller
# --------------------------------------------------------------------------
def drum_pipe():
    h = D.DRUM_LEN / 2
    return cyl_x(D.PROTO_PIPE_OD, -h, h, D.AXLE_Y, D.AXLE_Z) - cyl_x(D.PROTO_PIPE_ID, -h - D.EPS, h + D.EPS, D.AXLE_Y, D.AXLE_Z)


# --------------------------------------------------------------------------
def build_proto() -> list[Part]:
    """Every proto-tier part. kits.assign_kits tags them kit 'proto'; only the proto config fits them."""
    from .bogie_endplate import bearing_cap_left_as_right, proto_bottom_stack, proto_drive_wheel, proto_endplate
    from build123d import Axis as _Ax
    from .roller_assembly import CHEVRON_MATERIAL, chevron_collar_right, end_plug_right, proto_coupler, proto_rod
    geo = [
        ("proto_box", proto_box(), D.RHO_PETG, None, C_PETG, "pod"),
        ("proto_cover", proto_cover(), D.RHO_PETG, None, C_PETG_COVER, "pod"),
        ("proto_2s_holder", holder_2s(), None, D.MASS_2S_HOLDER, C_HOLDER, "pod"),
        ("proto_batt_strap", strap(), D.RHO_PETG, None, C_PETG, "pod"),
        ("proto_perfboard", perfboard(), None, 15.0, C_FR4, "pod"),
        ("proto_esp32_devkit", esp32_devkit(), None, D.MASS_ESP32_DEVKIT, C_ESP, "pod"),
        ("proto_drv8833_drive", module(DRV_DRIVE_XY, D.PROTO_DRV_L, D.PROTO_DRV_W, D.PROTO_DRV_H, D.PROTO_SOCKET_H),
         None, D.MASS_DRV8833, C_MOD, "pod"),
        ("proto_drv8833_roller", module(DRV_ROLLER_XY, D.PROTO_DRV_L, D.PROTO_DRV_W, D.PROTO_DRV_H, D.PROTO_SOCKET_H),
         None, D.MASS_DRV8833, C_MOD, "pod"),
        ("proto_power_switch", power_switch(), None, D.MASS_SWITCH, C_HOLDER, "pod"),
        ("proto_charge_socket", charge_socket(), None, D.MASS_PROTO_JACK, C_HOLDER, "pod"),
        ("proto_charge_socket_nut", charge_socket_nut(), D.RHO_STEEL, None, C_STEEL, "pod"),
        ("proto_ina219", module(INA_XY, D.PROTO_INA_L, D.PROTO_INA_W, D.PROTO_INA_H), None, D.MASS_INA219, C_MOD, "pod"),
        ("proto_buck_mini360", module(BUCK_XY, D.PROTO_BUCK_L, D.PROTO_BUCK_W, D.PROTO_BUCK_H), None, D.MASS_BUCK,
         C_MOD, "pod"),
        ("proto_drum_pipe", drum_pipe(), D.RHO_UPVC, None, C_UPVC, "roller"),
        ("R_proto_end_plug", end_plug_right(D.PROTO_PIPE_OD, D.PROTO_PIPE_ID), D.RHO_PETG, None, C_PETG, "roller"),
        ("L_proto_end_plug", mirror_x(end_plug_right(D.PROTO_PIPE_OD, D.PROTO_PIPE_ID)), D.RHO_PETG, None, C_PETG, "roller"),
    ]
    for i, (x, y) in enumerate(COVER_SCREWS):
        geo.append((f"proto_cover_M3x8_{i}", cover_screw(x, y), D.RHO_STEEL, None, C_STEEL, "pod"))
    for i, (x, y) in enumerate(PERF_HOLES):
        geo.append((f"proto_perf_M3x8_{i}", perf_screw(x, y), D.RHO_STEEL, None, C_STEEL, "pod"))
    for i, y in enumerate(CELL_YS):
        geo.append((f"proto_18650_{i}", cell_18650(y), None, D.MASS_18650, C_CELL, "pod"))
    for i, y in enumerate(STRAP_BOSS_Y):
        geo.append((f"proto_strap_M3x10_{i}", strap_screw(y), D.RHO_STEEL, None, C_STEEL, "pod"))
    for tag, (sx, y, hole, bore) in GROMMETS.items():                                 # TPU grommets in the cable holes
        xw = X1 if sx > 0 else X0
        geo.append((f"{tag[0]}_proto_{tag[2:]}_grommet", grommet("x", y, GROMMET_Z, xw - sx * W, xw, hole, bore),
                    D.RHO_TPU, None, C_TPU, "pod"))
    # Roller: the product's chevron flail collars, bored to the 40 mm pipe (TPU, the proto's cleaning surface)
    right = chevron_collar_right(D.PROTO_PIPE_OD + D.PRESS)
    axle = _Ax((0.0, D.AXLE_Y, D.AXLE_Z), (1.0, 0.0, 0.0))
    geo += [("R_proto_flail_collar", right, D.RHO_TPU, None, (0.08, 0.62, 0.86), "roller"),
            ("L_proto_flail_collar", mirror_x(right).rotate(axle, 180.0), D.RHO_TPU, None, (0.10, 0.50, 0.80), "roller")]
    # Bottom wheel without the eccentric axle: slotted plate + the owned kit's screw stack (see bogie_endplate)
    for side, t in ((1, "R"), (-1, "L")):
        sp, bolt, nut = proto_bottom_stack(side)
        geo += [(f"{t}_proto_endplate", proto_endplate(side), D.RHO_PETG, None, C_PETG, f"bogie_{t}"),
                (f"{t}_proto_spacer_bottom", sp, D.RHO_AL6063, None, C_STEEL, f"bogie_{t}"),
                (f"{t}_proto_bolt_bottom_M5", bolt, D.RHO_STEEL, None, C_STEEL, f"bogie_{t}"),
                (f"{t}_proto_nut_bottom_M5", nut, D.RHO_STEEL, None, C_STEEL, f"bogie_{t}")]
    # Front drive wheel: one printed piece (wheel + hub + D-bore), no dowel
    for side, t in ((1, "R"), (-1, "L")):
        dw = proto_drive_wheel()
        geo.append((f"{t}_proto_drive_wheel", dw if side > 0 else mirror_x(dw), D.RHO_PETG, None, C_PETG, f"bogie_{t}"))
    # Roller: printed coupler, bought 400 mm rod used uncut (10 mm out through the left cap)
    geo += [("R_proto_coupler", proto_coupler(), D.RHO_PETG, None, C_PETG, "roller"),
            ("proto_rod_4mm", proto_rod(), D.RHO_STEEL, None, C_STEEL, "roller"),
            ("L_proto_bearing_cap", mirror_x(bearing_cap_left_as_right(D.PROTO_ROD_X_LEFT)), D.RHO_PETG, None, C_PETG,
             "bogie_L")]
    parts = [Part(n, single_solid(s, n), density=r, mass_g=m, color=c, group=g) for n, s, r, m, c, g in geo]
    for p in parts:
        if p.name.endswith("end_plug"):
            p.meta["stands_for"] = p.name.replace("proto_", "")
        if p.name in ("R_proto_endplate", "L_proto_endplate", "R_proto_coupler", "L_proto_bearing_cap"):
            p.meta["stands_for"] = p.name.replace("proto_", "").replace("coupler", "ga25_coupler")
        if p.name.endswith("_proto_drive_wheel"):
            p.meta["stands_for"] = p.name.replace("proto_drive_wheel", "n20_drive_hub")
            p.meta["also_stands_for"] = p.name.replace("proto_drive_wheel", "vwheel_body_front_drive")
        if p.name.endswith("proto_flail_collar"):
            p.meta["material"] = CHEVRON_MATERIAL
            p.meta["stands_for"] = p.name.replace("proto_flail", "chevron_flail")
        if p.name == "proto_rod_4mm":
            p.meta["stands_for"] = "axle_rod_EN31"
            p.meta["material"] = ("EN31 steel rod Ø4 x 400, bought, used uncut", "COTS")
    for p in parts:
        if p.name == "proto_drum_pipe":
            p.meta["stands_for"] = "drum_UPVC"
    return parts


if __name__ == "__main__":
    for p in build_proto():
        bb = p.shape.bounding_box()
        print(f"{p.name:<24} {p.mass:7.2f} g  X[{bb.min.X:7.1f},{bb.max.X:6.1f}] Y[{bb.min.Y:6.1f},{bb.max.Y:6.1f}] "
              f"Z[{bb.min.Z:6.2f},{bb.max.Z:6.2f}]")
