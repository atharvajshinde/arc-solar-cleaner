"""
ARC — Verification coupons + assembly jigs (not part of the robot)
==============================================================================
Phase-1 coupons are generated from the SAME datums as the real parts, so a
coupon that fits proves the production hole/seat/groove will fit. Print each
in the material + slicer profile of the real part, then follow docs/test-plan.md.

Exports STL to exports/tooling/.
"""

from __future__ import annotations

from pathlib import Path

from build123d import Align, Box, BuildSketch, Cylinder, Plane, Polygon, Pos, Rot, Text, export_stl, extrude

from . import datums as D

OUT = Path(__file__).resolve().parents[1] / "exports" / "tooling"


def _blk(x, y, z):
    return Box(x, y, z, align=(Align.MIN, Align.MIN, Align.MIN))


def _hole(d, x, y, z0, depth):
    return Pos(x, y, z0) * Cylinder(d / 2, depth, align=(Align.CENTER, Align.CENTER, Align.MIN))


def _label(part, txt, x, y, z_top, size=3.0):
    with BuildSketch(Plane.XY.offset(z_top)) as sk:
        with __import__("build123d").Locations((x, y)):
            Text(txt, size)
    return part - extrude(sk.sketch, -0.4)


def hole_coupon(tag):
    """Every clearance/tap/boss hole used on the PA-CF and ASA parts."""
    holes = [(3.0, "T3"), (3.4, "3.4"), (5.3, "5.3"), (5.5, "5.5"), (7.3, "7.3"), (8.6, "8.6")]
    c = _blk(12 * len(holes) + 4, 20, 5)
    for i, (d, lab) in enumerate(holes):
        x = 8 + 12 * i
        c -= _hole(d, x, 13, -0.1, 5.2)
        c = _label(c, lab, x, 4.5, 5.0, 2.6)
    return c


def bearing_seat_coupon():
    """684 seat (blind, as in the endplate), 688 seat (through), TC 8x12 seal seat."""
    c = _blk(64, 24, D.PLATE_T)
    c -= _hole(D.BRG_OD + D.PRESS, 10, 12, D.PLATE_T - D.BRG_W, D.BRG_W + 0.1)
    c -= _hole(6.0, 10, 12, -0.1, D.PLATE_T)
    c -= _hole(D.BRG688_OD + D.PRESS, 32, 12, -0.1, D.PLATE_T + 0.2)
    c -= _hole(D.SEAL_OD + D.PRESS, 54, 12, D.PLATE_T - D.SEAL_W, D.SEAL_W + 0.1)
    c -= _hole(9.0, 54, 12, -0.1, D.PLATE_T)
    return c


def insert_coupon():
    c = _blk(40, 12, 8)
    for i in range(3):
        c -= _hole(4.0, 8 + 12 * i, 6, 8 - 6.0, 6.1)
    return c


def seal_coupons():
    """100 mm straight section of the tray rim (wall + flange + groove) and the lid edge (tongue)."""
    L, W = 100.0, D.TRAY_WALL + D.TRAY_FLANGE_W
    rim = _blk(L, W, 8.0)
    gy = D.TRAY_WALL                                     # groove centreline on the wall outer face
    rim -= Pos(-1, gy - D.GROOVE_W / 2, 8.0 - D.GROOVE_D) * _blk(L + 2, D.GROOVE_W, D.GROOVE_D + 0.1)
    sy = D.TRAY_WALL + D.TRAY_FLANGE_W / 2
    for x in (20.0, 80.0):
        rim -= _hole(3.0, x, sy, 8.0 - D.TRAY_FLANGE_T + 0.6, D.TRAY_FLANGE_T)
    lid = _blk(L, W, D.LID_T)
    lid += Pos(0, gy - D.TONGUE_W / 2, -(D.GROOVE_D - D.CORD_H)) * _blk(L, D.TONGUE_W, D.GROOVE_D - D.CORD_H + 0.01)
    for x in (20.0, 80.0):
        lid -= _hole(3.4, x, sy, -2.0, D.LID_T + 2.1)
    return rim, lid


def beam_pocket_coupon():
    c = _blk(36, 36, D.PLATE_T)
    k = D.KEY_POCKET_W
    return c - Pos(18 - k / 2, 18 - k / 2, -0.1) * _blk(k, k, D.PLATE_T + 0.2)


def motor_fit_coupons():
    ring = Cylinder((D.GA25_D + 0.3) / 2 + 2.4, 8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ring -= Pos(0, 0, -0.1) * Cylinder((D.GA25_D + 0.3) / 2, 8.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = _blk(20, 18, 8) - Pos(10 - 6.15, 9 - 5.15, -0.1) * _blk(12.3, 10.3, 8.2)
    return ring, frame


def dowel_drill_jig():
    """Drive hub + pressed V-wheel stand on the wheel's inner face (floor; the hub end is HUB_RECESS
    inside it and never touches); the Ø12.03 wheel shoulder locates in a Ø12.3 bore, the V-edge clears
    in a Ø15.6 counterbore. A horizontal Ø2.05 guide (use a Ø2 drill / a 2 mm steel tube as bushing)
    sits at the dowel axis, PIN_DRIVE_X - WHEEL_X_IN above the floor."""
    floor = 2.5                                           # = wheel inner face height
    shoulder = 2.8                                        # Ø12.03 shoulder length of the mini V-wheel
    top = floor + D.VWHEEL_W - 1.0                        # leave 1 mm of wheel proud for removal
    j = _blk(30, 30, top)
    j -= _hole(12.3, 15, 15, floor, shoulder)
    j -= _hole(D.VWHEEL_OD + 0.4, 15, 15, floor + shoulder, top - (floor + shoulder) + 0.1)
    guide_z = floor + (D.PIN_DRIVE_X - D.WHEEL_X_IN)      # = dowel axis
    j -= Pos(-1, 15, guide_z) * Rot(0, 90, 0) * Cylinder(1.025, 32, align=(Align.CENTER, Align.CENTER, Align.MIN))
    j -= _hole(3.0, 15, 15, -0.1, floor + 0.2)            # push-out hole (pushes on the hub end)
    return j


def endstop_block():
    """Rail-end stop for the left rail (print 2 in TPU 95A). A key on the underside sits in the rail's top
    V-groove; an M5 x 10 into a T-nut in that slot holds it. The thin flag faces the robot: the end-stop
    roller touches it (click), then it bends, so a few mm of coasting can't harm the switch. The flag
    reaches from the rail top past the roller (switch mid-height + half the roller width + 1.5 mm)."""
    base_t, w, l, flag_t = 4.0, D.RAIL_W, 28.0, 1.6
    roller_top = (D.SW_Z1 - D.SW_T / 2) + D.SW_ROLLER_W / 2 - D.RAIL_TOP_Z      # above the rail top
    flag_h = roller_top + 1.5
    b = _blk(w, l, base_t)
    b += Pos(w / 2 - 3.0, 0, -1.2) * _blk(6.0, l, 1.2)                          # V-groove key (underside)
    b += _blk(w, flag_t, flag_h)                                                 # flag (faces the robot)
    b -= _hole(5.5, w / 2, l - 9.0, -1.3, base_t + 1.4)
    b -= _hole(9.5, w / 2, l - 9.0, base_t - 2.0, 2.1)                            # M5 button-head counterbore
    return _label(b, "STOP", w / 2, l - 20.0, base_t, 3.0)


def proto_rail_stop():
    """Proto rail-end stop for the left rail (print 2 in PETG, no supports; exported lying on its side, which is
    how it prints). Same job as endstop_block, but PETG is too stiff to bend, so: a stiff flag faces the robot at
    the switch-roller height, and a soft pad (any 3-5 mm foam or rubber scrap,
    20 x 10 mm) is taped on its face. The roller
    presses the foam (click), then the switch's 3.5 mm overtravel plus 2-3 mm of foam squash take any coasting.
    A key on the underside sits in the rail's top V-groove; an owned M5 x 8 button head goes into an M5 drop-in
    T-nut in that slot. The profile is the same across the rail width, with a 45 degree back behind the
    flag, so it prints on its side without supports."""
    w, l, base_t, t = D.RAIL_W, D.PROTO_STOP_L, 4.0, D.PROTO_STOP_FLAG_T
    roller_top = (D.SW_Z1 - D.SW_T / 2) + D.SW_ROLLER_W / 2 - D.RAIL_TOP_Z      # above the rail top
    h = roller_top + 1.5                                                         # flag top, = TPU block's flag
    assert h < D.SW_Z1 - D.RAIL_TOP_Z + 0.01, "flag must stay below the switch shelf"
    prof = [(0, 0), (0, h), (t, h), (t + h - base_t, base_t), (l, base_t), (l, 0)]   # (Y, Z): flag at Y = 0
    with BuildSketch(Plane.YZ) as sk:
        Polygon(*prof, align=None)
    b = extrude(sk.sketch, w)                                                     # X 0..w (rail width)
    b += Pos(w / 2 - 3.0, 0, -1.2) * _blk(6.0, l, 1.2)                            # V-groove key (underside)
    ys = l - 8.0                                                                  # screw axis along the rail
    head_z = D.PROTO_STOP_SCREW_L - D.PROTO_STOP_TIP                              # 2.7: head seat above the rail face
    b -= _hole(5.5, w / 2, ys, -1.3, base_t + 1.4)
    b -= _hole(D.PROTO_STOP_HEAD_D + 0.6, w / 2, ys, head_z, base_t)              # button-head counterbore
    return Pos(1.2, 0, w) * Rot(0, 90, 0) * b                                     # on its side: X face on the bed


def all_tooling():
    rim, lid = seal_coupons()
    ring, frame = motor_fit_coupons()
    return {
        "coupon_holes_PACF": hole_coupon("PA-CF"),
        "coupon_holes_ASA": hole_coupon("ASA"),
        "coupon_bearing_seats_PACF": bearing_seat_coupon(),
        "coupon_heatset_inserts": insert_coupon(),
        "coupon_seal_rim_PACF": rim,
        "coupon_seal_lid_ASA": lid,
        "coupon_beam_pocket_PACF": beam_pocket_coupon(),
        "coupon_25GA_sleeve_PACF": ring,
        "coupon_N20_pocket_PACF": frame,
        "jig_dowel_drill": dowel_drill_jig(),
        "endstop_block": endstop_block(),
        "proto_rail_stop_x2": proto_rail_stop(),
    }


def export_tooling():
    OUT.mkdir(parents=True, exist_ok=True)
    for stale in OUT.glob("*.stl"):
        stale.unlink()
    out = {}
    for name, shp in all_tooling().items():
        assert len(shp.solids()) == 1 and shp.is_valid, name
        export_stl(shp, str(OUT / f"{name}.stl"), tolerance=0.01, angular_tolerance=0.1)
        out[name] = shp
    return out


if __name__ == "__main__":
    for n, s in export_tooling().items():
        bb = s.bounding_box()
        print(f"{n:<28} {bb.size.X:6.1f} x {bb.size.Y:6.1f} x {bb.size.Z:5.1f} mm  {s.volume / 1000:5.2f} cm³")
