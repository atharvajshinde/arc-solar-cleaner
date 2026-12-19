"""
ARC — Clean-Sheet Coanda Air-Knife Cowl
===================================================
Fan-diffuser plenum fed by a 5015 turbo blower, discharging through a
0.65 mm convergent slit at (Y = +31.14, Z = +12.0) aimed 35° below horizontal
back toward the roller, impinging the glass at Y = +14.00 mm.

Authored in the jet frame (see primitives.jet_plane):
    u : along the jet axis, pointing UPSTREAM (u = 0 at the slit exit)
    v : perpendicular, toward the roller side
    w : global X
Cross-section (u, v), extruded along X:
    land (u 0..3, gap 0.65) -> convergent cone (u 3..20) -> plenum (gap 15.2)
    -> back wall with 20 x 15 blower socket + blower cradle.

4 splitter vanes fan the 20 mm blower mouth out over the 260 mm slit.
Two hanger ribs carry the cowl from the tray floor (M3 heat-set inserts).

Automated assertion: min B-Rep distance from the cowl to the FREE-LOFT
sleeve (Ø52.6) must be >= 6.0 mm.
"""

from __future__ import annotations

import math

from build123d import Align, Box, BuildSketch, Circle, Cylinder, Location, Locations, Plane, Polygon, Pos, Rectangle, Rot, extrude

from . import datums as D
from .primitives import Part, box, cyl_x, cyl_z, jet_plane, single_solid

C_COWL = (0.93, 0.93, 0.90)          # white UV-stabilised ASA
C_BLOWER = (0.10, 0.10, 0.10)
C_IMPELLER = (0.25, 0.25, 0.28)
C_FILTER = (0.90, 0.88, 0.80)

L = D.KNIFE_L
T = D.KNIFE_WALL
G0 = D.SLIT_GAP / 2
G1 = D.PLENUM_GAP / 2
XS = D.SLIT_HALF_LEN
U_BACK = L + T                     # outer face of the plenum back wall
U_COLLAR = U_BACK + 5.0            # end of blower socket collar
U_MOUTH = L + 2.0                  # blower mouth face (inside socket)
U_BODY = U_COLLAR + 0.5            # blower scroll body start
KEEP_OUT_R = D.SLEEVE_FREE_D / 2 + D.CLEARANCE_MIN_AIRKNIFE + 0.2
HANGER_X = 60.0
HANGER_Y = (48.0, 58.0)
HANGER_Z0 = 20.0
HANGER_T = 7.0                     # rib thickness (M3 heat-set insert Ø4.0 bore)
MX = D.BLOWER_MOUTH_X


def _jet_box(u0, u1, v0, v1, x0, x1):
    pl = jet_plane()
    return Location(pl) * Pos(u0, v0, x0) * Box(u1 - u0, v1 - v0, x1 - x0, align=(Align.MIN,) * 3)


def _section(pts, half_x):
    with BuildSketch(jet_plane()) as sk:
        Polygon(*pts, align=None)
    return extrude(sk.sketch, half_x, both=True)


def _outer():
    pts = [(0, G0 + 0.8), (D.KNIFE_LAND, G0 + T), (D.KNIFE_CONV_END, G1 + T), (U_BACK, G1 + T),
           (U_BACK, -G1 - T), (D.KNIFE_CONV_END, -G1 - T), (D.KNIFE_LAND, -G0 - T), (0, -G0 - 0.8)]
    return _section(pts, XS + T)


def _cavity():
    pts = [(-1, G0), (D.KNIFE_LAND, G0), (D.KNIFE_CONV_END, G1), (L, G1),
           (L, -G1), (D.KNIFE_CONV_END, -G1), (D.KNIFE_LAND, -G0), (-1, -G0)]
    return _section(pts, XS)


def _vanes(cavity):
    """4 fan vanes from the mouth (u=30) to the convergent zone (u=6)."""
    n = D.N_VANES
    back = [MX + (i - (n - 1) / 2) * 4.0 for i in range(n)]            # -6,-2,2,6
    front = [(i - (n - 1) / 2) * (2 * XS / (n + 1)) for i in range(n)]  # -78,-26,26,78
    # Plane spanned by u (x_dir) and -X (y_dir); extrude along v.
    a = math.radians(D.JET_ANGLE)
    pl = Plane(origin=(0, D.SLIT_Y, D.SLIT_Z), x_dir=(0, math.cos(a), math.sin(a)),
               z_dir=(0, -math.sin(a), math.cos(a)))
    vanes = None
    for xb, xf in zip(back, front):
        pts = [(30.0, -(xb - 0.6)), (30.0, -(xb + 0.6)), (6.0, -(xf + 0.6)), (6.0, -(xf - 0.6))]
        with BuildSketch(pl) as sk:
            Polygon(*pts, align=None)
        slab = extrude(sk.sketch, G1 + 1.0, both=True)
        vanes = slab if vanes is None else vanes + slab
    return vanes & cavity


def build_cowl_shape():
    outer = _outer()
    cavity = _cavity()
    # Blower socket collar + cradle
    collar = _jet_box(U_BACK - 0.01, U_COLLAR, -G1 - 2.0 - 0.4, G1 + 2.0 + 0.4, MX - 12.1, MX + 12.1)
    cradle = _jet_box(U_BACK - 0.01, U_BODY + 32.0, -D.BLOWER_T / 2 - 2.3, -D.BLOWER_T / 2 - 0.3,
                      D.BLOWER_BODY_X0 - 0.5, D.BLOWER_BODY_X0 + D.BLOWER_W + 0.5)
    body = outer + collar + cradle
    # Hanger ribs (merged before the cavity is cut so the plenum stays clear)
    for sx in (-1, 1):
        body += box(sx * (HANGER_X - HANGER_T / 2), sx * (HANGER_X + HANGER_T / 2), *HANGER_Y, HANGER_Z0, D.TRAY_Z0)
    body -= cavity
    body -= _jet_box(L - 1.0, U_COLLAR + D.EPS, -G1, G1, MX - 10.1, MX + 10.1)  # socket
    body += _vanes(cavity)
    from .de_duster_comb import rib_detent_holes_right
    holes = rib_detent_holes_right()
    for sx in (-1, 1):   # M3 heat-set bores in hanger tops + comb-rake detent holes in the rib sides
        body -= cyl_z(4.0, D.TRAY_Z0 - 6.0, D.TRAY_Z0 + D.EPS, sx * HANGER_X, sum(HANGER_Y) / 2)
        body -= holes if sx > 0 else holes.mirror(Plane.YZ)
    # Roller keep-out envelope (guarantees >= 6 mm to the free-loft sleeve)
    body -= cyl_x(2 * KEEP_OUT_R, -XS - 10, XS + 10, D.AXLE_Y, D.AXLE_Z)
    return body


# --------------------------------------------------------------------------
# 5015 blower (detailed): volute housing + 30-blade impeller + intake pre-filter
# Blower frame: local x = global X, local y = u (jet axis upstream), local z = v
# --------------------------------------------------------------------------
BLOWER_XC = D.BLOWER_BODY_X0 + D.BLOWER_W / 2          # impeller axis (local x)
BLOWER_YC = U_BODY + D.BLOWER_W / 2                     # impeller axis (local y)
HT = D.BLOWER_T / 2
WALL_B = 1.2


def blower_plane():
    a = math.radians(D.JET_ANGLE)
    return Plane(origin=(0, D.SLIT_Y, D.SLIT_Z), x_dir=(1, 0, 0), z_dir=(0, -math.sin(a), math.cos(a)))


def _bloc():
    return Location(blower_plane())


def _volute(inset, y_start, z_half):
    r = D.BLOWER_W / 2 - inset
    hw = D.BLOWER_MOUTH_W / 2 - inset
    with BuildSketch(blower_plane()) as sk:
        with Locations((BLOWER_XC, BLOWER_YC)):
            Circle(r)
        with Locations((MX, (y_start + BLOWER_YC) / 2)):
            Rectangle(2 * hw, BLOWER_YC - y_start)
    return extrude(sk.sketch, z_half, both=True)


def blower_housing():
    """5015 volute: Ø50 scroll + tangential 20 x 15 outlet, 1.2 mm shell,
    Ø26 intake, central motor boss, two Ø4.3 mounting ears."""
    h = _volute(0.0, U_MOUTH, HT)
    h -= _volute(WALL_B, U_MOUTH - 1.0, HT - WALL_B)
    h -= _bloc() * Pos(BLOWER_XC, BLOWER_YC, HT - WALL_B - D.EPS) * Cylinder(13.0, WALL_B + 2 * D.EPS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    h += _bloc() * Pos(BLOWER_XC, BLOWER_YC, -HT + WALL_B - 0.01) * Cylinder(6.0, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for ang in (135.0, 315.0):
        a = math.radians(ang)
        ex, ey = BLOWER_XC + 26.5 * math.cos(a), BLOWER_YC + 26.5 * math.sin(a)
        ear = _bloc() * Pos(ex, ey, -HT) * Cylinder(4.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        ear -= _bloc() * Pos(ex, ey, -HT - 1) * Cylinder(2.15, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        h += ear
    return h


def blower_impeller():
    z0, z1 = -HT + WALL_B + 0.1, HT - WALL_B - 0.4
    L_ = _bloc() * Pos(BLOWER_XC, BLOWER_YC, 0)
    base = Pos(0, 0, z0) * (Cylinder(20.0, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
                            - Cylinder(6.2, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    hub = Pos(0, 0, z0) * (Cylinder(7.0, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                           - Cylinder(6.2, z1 - z0 - 0.7, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    imp = base + hub
    for i in range(30):                                     # forward-curved blades (30° lean)
        blade = Rot(0, 0, i * 12.0) * Pos(16.5, 0, z0 + 0.8) * Rot(0, 0, 30.0) * Box(
            6.0, 0.8, z1 - z0 - 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
        imp += blade
    return L_ * imp


# v5 filter DRAWER: the intake faces up into the tray's back corner, where a snap cap could not be pulled
# off. Now a sleeve on the intake holds a drawer that slides out sideways (-X, away from the heatsink)
# by its tab: no tools, 2 parts (drawer + pad).
FIL_HALF = 22.0            # sleeve half-size (x and y, blower frame)
FIL_FLOOR, FIL_SLOT, FIL_ROOF = 1.2, 5.2, 1.2
FIL_BAR = 1.0              # pad support bars: the pad floats 1 mm off the sleeve floor
FIL_PAD_T = 3.0            # G4 pad
FIL_TAB = 16.0             # tab past the sleeve's open end: its outer 9 mm clears the blower, so it can be pinched
FIL_PULL = 50.0            # drawer travel to come clear


def _bx(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def intake_filter_parts():
    """(sleeve, pad, drawer) in the blower frame: the sleeve clips over the intake face (floor with the
    Ø26 intake hole, slotted roof); the drawer (open frame + 2 bars) carries the G4 pad and slides out
    of the sleeve's open -x end."""
    L_ = _bloc() * Pos(BLOWER_XC, BLOWER_YC, HT)
    h, z1, z2, z3 = FIL_HALF, FIL_FLOOR, FIL_FLOOR + FIL_SLOT, FIL_FLOOR + FIL_SLOT + FIL_ROOF
    sleeve = _bx(-h, h, -h, h, 0, z3)
    sleeve -= _bx(-h - 1, h - 1.5, -h + 2.0, h - 2.0, z1, z2)                       # drawer slot, open at -x
    sleeve -= Cylinder(13.0, z1 + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)) # intake opening
    for i in range(-3, 4):                                                          # roof grille
        sleeve -= _bx(-16.0, 16.0, i * 4.5 - 1.25, i * 4.5 + 1.25, z2 - 0.1, z3 + 0.1)
    c = 0.05
    dz0, dz1 = z1 + c, z2 - c
    dx0, dx1, dy = -h + 0.0, h - 1.5 - c, h - 2.0 - c
    drawer = _bx(dx0, dx1, -dy, dy, dz0, dz1) - _bx(dx0 + 2.0, dx1 - 2.0, -dy + 2.0, dy - 2.0, dz0 - 1, dz1 + 1)
    for yb in (-6.0, 6.0):                                                          # pad support bars
        drawer += _bx(dx0 + 1.9, dx1 - 1.9, yb - 0.75, yb + 0.75, dz0, dz0 + FIL_BAR)
    tab = _bx(dx0 - FIL_TAB, dx0 + 0.1, -8.0, 8.0, dz0, dz1)
    tab -= Pos(dx0 - FIL_TAB + 4.5, 0, dz0 - 1) * Cylinder(2.5, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    drawer += tab                                                                   # pull tab (grip hole near its end)
    pad = _bx(dx0 + 2.0 + c, dx1 - 2.0 - c, -dy + 2.0 + c, dy - 2.0 - c, dz0 + FIL_BAR, dz0 + FIL_BAR + FIL_PAD_T)
    return L_ * sleeve, L_ * pad, L_ * drawer


HANGER_YC = sum(HANGER_Y) / 2
INSERT_L = 5.7               # M3 x 5.7 brass heat-set insert


def heatset_insert(sx):
    x = sx * HANGER_X
    z1 = D.TRAY_Z0
    return cyl_z(4.0 - D.PRESS, z1 - INSERT_L, z1, x, HANGER_YC) - cyl_z(3.0, z1 - INSERT_L - D.EPS, z1 + D.EPS, x, HANGER_YC)


def free_loft_sleeve():
    return cyl_x(D.SLEEVE_FREE_D, -D.DRUM_LEN / 2, D.DRUM_LEN / 2, D.AXLE_Y, D.AXLE_Z)


def verify_air_knife(cowl) -> dict:
    """Hard assertions on the aerodynamic datums and roller clearance."""
    clr = cowl.distance_to(free_loft_sleeve())
    impact = D.SLIT_Y - D.SLIT_Z / math.tan(math.radians(D.JET_ANGLE))
    slit_r = math.hypot(D.SLIT_Y - D.AXLE_Y, D.SLIT_Z - D.AXLE_Z) - D.SLEEVE_FREE_D / 2
    slit_area = D.SLIT_GAP * 2 * XS
    mouth_area = D.BLOWER_MOUTH_W * D.BLOWER_T
    rep = {"cowl_to_freeloft_mm": clr, "jet_impact_y_mm": impact, "slit_to_freeloft_mm": slit_r,
           "slit_area_mm2": slit_area, "mouth_area_mm2": mouth_area,
           "contraction_ratio": mouth_area / slit_area}
    assert clr >= D.CLEARANCE_MIN_AIRKNIFE, f"Air-knife radial clearance {clr:.3f} < {D.CLEARANCE_MIN_AIRKNIFE}"
    assert slit_area < mouth_area, "slit must be the flow-controlling (accelerating) restriction"
    assert abs(impact - 14.0) < 0.01, f"Jet impact Y = {impact:.3f} (target 14.00)"
    return rep


def build_air_knife() -> list[Part]:
    cowl = single_solid(build_cowl_shape(), "air_knife_cowl")
    rep = verify_air_knife(cowl)
    return [
        Part("air_knife_cowl", cowl, density=D.RHO_ASA, color=C_COWL, group="air_knife", meta=rep),
        Part("blower_5015_housing", single_solid(blower_housing(), "blower_5015_housing"),
             mass_g=D.MASS_BLOWER - 6.0, color=C_BLOWER, group="air_knife"),
        Part("blower_5015_impeller", single_solid(blower_impeller(), "blower_5015_impeller"),
             mass_g=6.0, color=C_IMPELLER, group="air_knife"),
    ] + [
        Part(n, single_solid(sh, n), density=rho, mass_g=m, color=c, group="air_knife", meta=meta)
        for n, sh, rho, m, c, meta in zip(
            ("filter_sleeve", "filter_media", "filter_drawer"), intake_filter_parts(),
            (D.RHO_ASA, None, D.RHO_ASA), (None, 0.4, None), (C_COWL, C_FILTER, C_COWL),
            ({}, {"material": ("Polyester G4 filter pad, 36 x 40 x 3 (cut from sheet)", "COTS (replaceable)")}, {}))
    ] + [
        Part(f"{t}_hanger_insert_M3", single_solid(heatset_insert(sx), f"{t}_hanger_insert_M3"),
             density=D.RHO_BRASS, color=(0.80, 0.65, 0.25), group="air_knife")
        for sx, t in ((-1, "L"), (1, "R"))
    ]


if __name__ == "__main__":
    parts = build_air_knife()
    for p in parts:
        bb = p.shape.bounding_box()
        print(f"{p.name:<16} {p.mass:7.2f} g  bbox {bb}")
    for k, v in parts[0].meta.items():
        print(f"  {k:<22} = {v:8.3f}")
