"""
ARC — Clean-Sheet Roller Assembly
=============================================
Driven-axle architecture: the uncut Ø4 EN31 rod (X ∈ [-195, +195]) spins in
the two 684ZZ bearings seated in the endplates. The UPVC drum is locked to the
rod by two UPVC end plugs with M3 set-screw hubs, and the 25GA-370 drives the
rod DIRECTLY through a coaxial rigid coupler on the right 20 mm overhang.

Cleaning medium (v4): a BI-DIRECTIONAL CHEVRON (herringbone) flail sleeve
printed as two 160 mm TPU split collars that slide over the drum and meet at
X = 0. 6-start blades, crest Ø50.0 (rigid) carrying a bonded microfiber pile
strip that lofts to the Ø52.6 free-loft envelope. Left half +30°, right half
-30° (datums.py sign convention): the axial blade reactions cancel and both
halves sweep grit inward to the X = 0 plane under the air-knife jet line.

Also hosts the two N20 → V-wheel drive hubs (rigid D-bore couplers that
replace the M5 bolt + 6 mm spacer at the front driven wheel stations).
"""

from __future__ import annotations

import math

from build123d import Axis, Pos, Rot, Solid, Vector, Wire

from . import datums as D
from . import gate_cache
from .primitives import Part, box, cyl_x, cyl_z, mirror_x, single_solid

C_STEEL = (0.80, 0.80, 0.82)
C_UPVC = (0.93, 0.93, 0.90)
C_SLEEVE = (0.08, 0.62, 0.86)
C_SLEEVE_L = (0.10, 0.50, 0.80)
C_AL = (0.55, 0.55, 0.60)

AY, AZ = D.AXLE_Y, D.AXLE_Z
HALF = D.DRUM_LEN / 2


def axle_rod():
    return cyl_x(D.ROD_D, -D.ROD_X, D.ROD_X, AY, AZ)


def drum():
    return cyl_x(D.DRUM_OD, -HALF, HALF, AY, AZ) - cyl_x(D.DRUM_ID, -HALF - D.EPS, HALF + D.EPS, AY, AZ)


# --------------------------------------------------------------------------
# Bi-directional chevron (herringbone) flail sleeve
# --------------------------------------------------------------------------
AXLE = Axis((0.0, AY, AZ), (1.0, 0.0, 0.0))
TWIST_K = math.tan(math.radians(D.CHEVRON_HELIX_DEG)) / (D.CHEVRON_TIP_D / 2)   # rad / mm at the crest


def _radial_box(phi_deg, x0, x1, r0, r1, w):
    """Box spanning radius [r0, r1] and tangential width w, centred on polar angle
    phi (measured in the YZ plane from +Y toward +Z about the axle)."""
    b = box(x0, x1, -w / 2, w / 2, r0, r1)                  # radial direction = +Z at phi = 90°
    return Pos(0, AY, AZ) * Rot(phi_deg - 90.0, 0, 0) * b


def _twisted(profile, phi_deg, x0, length):
    """Sweep a (r, w) section (r radial, w tangential, centred on polar angle phi at X = 0) along +X from
    x0 for `length` with the collar's uniform twist (right-hand lead, CHEVRON_LEAD at the crest)."""
    phi = phi_deg + D.CHEVRON_TWIST_DEG * x0 / D.CHEVRON_HALF_L
    c, s = math.cos(math.radians(phi)), math.sin(math.radians(phi))
    pts = [Vector(x0, AY + r * c - w * s, AZ + r * s + w * c) for r, w in profile]
    wire = Wire.make_polygon(pts, close=True)
    return Solid.extrude_linear_with_rotation(wire, (x0, AY, AZ), (length, 0.0, 0.0),
                                              D.CHEVRON_TWIST_DEG * length / D.CHEVRON_HALF_L)


R_HUB = D.CHEVRON_HUB_D / 2
R_TIP = D.CHEVRON_TIP_D / 2


def _twisted_blade(phi_deg):
    """v5 blade: a 6.6 mm head from inside the hub to past the crest (the Ø trim then gives a true
    cylindrical land) carrying a T-slot for the slide-in pile strip."""
    r_root, r_over, hw = R_HUB - 0.3, R_TIP + 0.4, D.CHEVRON_HEAD_W / 2
    return _twisted([(r_root, -hw), (r_over, -hw), (r_over, hw), (r_root, hw)], phi_deg, 0.0, D.CHEVRON_HALF_L)


def _strip_slot(phi_deg):
    """T-slot along one crest: backing cavity on the hub + the opening the pile comes out of. Open at the
    collar's outer end (the strip slides in and out there), closed SLOT_STOP from the centre end."""
    r0, r1, r2 = R_HUB - 0.05, R_HUB + D.SLOT_H, R_TIP + 0.6
    cw, ow = D.SLOT_W / 2, D.SLOT_OPEN_W / 2
    prof = [(r0, -cw), (r1, -cw), (r1, -ow), (r2, -ow), (r2, ow), (r1, ow), (r1, cw), (r0, cw)]
    return _twisted(prof, phi_deg, D.SLOT_STOP, D.CHEVRON_HALF_L - D.SLOT_STOP + 1.0)


def chevron_collar_right(bore: float = D.SLEEVE_ID):
    """Right (+X) 160 mm split collar, X ∈ [0, 160]. Crest angle seen from above = -30°.
    Key: tab under blade 0 protrudes 4 mm into -X; pocket under blade 3 (180° away).
    The left collar is this part mirrored AND clocked 180°, so its tab lands in this
    pocket and vice-versa — the two halves can only assemble blade-synchronised."""
    L = D.CHEVRON_HALF_L
    c = cyl_x(D.CHEVRON_HUB_D, 0.0, L, AY, AZ)
    phis = [D.CHEVRON_PHASE_DEG + i * 360.0 / D.CHEVRON_STARTS for i in range(D.CHEVRON_STARTS)]
    for phi in phis:
        c += _twisted_blade(phi)
    c &= cyl_x(D.CHEVRON_TIP_D, -D.CHEVRON_KEY_L - 1.0, L + 1.0, AY, AZ)          # exact crest land
    for phi in phis:
        c -= _strip_slot(phi)                                                       # v5 slide-in strip slots
    c -= cyl_x(bore, -D.EPS, L + D.EPS, AY, AZ)                                     # slip bore on the drum
    phi_tab, phi_pocket = D.CHEVRON_PHASE_DEG, D.CHEVRON_PHASE_DEG + 180.0
    c += _radial_box(phi_tab, -D.CHEVRON_KEY_L, 0.5, D.CHEVRON_KEY_R0, D.CHEVRON_KEY_R1, D.CHEVRON_KEY_W)
    c -= _radial_box(phi_pocket, -D.EPS, D.CHEVRON_KEY_L + D.FIT, D.CHEVRON_KEY_R0 - 0.5,
                     D.CHEVRON_KEY_R1 + D.FIT / 2, D.CHEVRON_KEY_W + D.FIT)
    return c


def chevron_collar_left():
    return mirror_x(chevron_collar_right()).rotate(AXLE, 180.0)


def build_chevron_flail_drum():
    """(left, right) chevron collars. Each is one closed solid, 164 x 50 x 50 mm."""
    return chevron_collar_left(), chevron_collar_right()


def _crest_angles(collar, x):
    """Polar angles (deg) of the blade crests in a 0.2 mm slab at X = x. A slotted crest shows as two lips
    either side of the strip opening: lips closer than 15° are one crest (mass-weighted mean angle)."""
    ring = cyl_x(D.CHEVRON_TIP_D + 1.0, x - 0.1, x + 0.1, AY, AZ) - cyl_x(D.CHEVRON_TIP_D - 1.0, x - 0.2, x + 0.2, AY, AZ)
    lips = []
    for p in (collar & ring).solids():
        cc = p.center()
        lips.append((math.degrees(math.atan2(cc.Z - AZ, cc.Y - AY)), p.volume))
    lips.sort()
    groups: list[list[tuple[float, float]]] = []
    for a, v in lips:
        if groups and abs(((a - groups[-1][-1][0]) + 180.0) % 360.0 - 180.0) < 15.0:
            groups[-1].append((a, v))
        else:
            groups.append([(a, v)])
    if len(groups) > 1 and abs(((groups[0][0][0] - groups[-1][-1][0]) + 180.0) % 360.0 - 180.0) < 15.0:
        groups[0] = groups.pop() + groups[0]                                       # wrap-around at ±180°
    out = []
    for g in groups:
        a0 = g[0][0]
        w = sum(v for _, v in g)
        out.append(a0 + sum(((a - a0 + 180.0) % 360.0 - 180.0) * v for a, v in g) / w)
    return out


def signed_helix_deg(collar, x_a, x_b):
    """Crest angle seen from above (+Z), CCW from +X — the datums.py sign convention."""
    a, b = _crest_angles(collar, x_a), _crest_angles(collar, x_b)
    dphi = min((((pb - a[0]) + 180.0) % 360.0 - 180.0 for pb in b), key=abs)   # same blade (|Δφ| < 30°)
    return -math.degrees(math.atan(math.radians(dphi) * D.CHEVRON_TIP_D / 2 / (x_b - x_a)))


def verify_chevron(left, right, beam=None) -> dict:
    """Hard assertions: crest Ø, free-loft containment, opposite hands, zero net thrust, key engagement."""
    from .air_knife_cowl import free_loft_sleeve
    loft = free_loft_sleeve()
    tol = D.COLLISION_TOL_MM3
    rep = {}
    for tag, cl in (("L", left), ("R", right)):
        bb = cl.bounding_box()
        rep[f"{tag}_tip_d_mm"] = max(bb.size.Y, bb.size.Z)
        outside = cl - cyl_x(D.SLEEVE_FREE_D, -D.ROD_X, D.ROD_X, AY, AZ)
        rep[f"{tag}_vol_outside_freeloft"] = sum(s.volume for s in outside.solids())
        assert rep[f"{tag}_vol_outside_freeloft"] <= tol, f"{tag} chevron pokes outside Ø{D.SLEEVE_FREE_D}"
        assert abs(rep[f"{tag}_tip_d_mm"] - D.CHEVRON_TIP_D) < 1e-3, f"{tag} crest Ø {rep[f'{tag}_tip_d_mm']:.4f}"
        assert len(_crest_angles(cl, (bb.min.X + bb.max.X) / 2)) == D.CHEVRON_STARTS
    rep["L_helix_deg"] = signed_helix_deg(left, -60.0, -50.0)
    rep["R_helix_deg"] = signed_helix_deg(right, 50.0, 60.0)
    lens = {t: cl.bounding_box().size.X - D.CHEVRON_KEY_L for t, cl in (("L", left), ("R", right))}
    thrust = sum(lens[t] * math.tan(math.radians(rep[f"{t}_helix_deg"])) for t in "LR")
    rep["net_axial_thrust_coeff"] = thrust / sum(lens[t] * math.tan(math.radians(D.CHEVRON_HELIX_DEG)) for t in "LR")
    assert abs(rep["L_helix_deg"] - D.CHEVRON_HELIX_DEG) < 0.5 and abs(rep["R_helix_deg"] + D.CHEVRON_HELIX_DEG) < 0.5
    assert abs(rep["net_axial_thrust_coeff"]) < 1e-3, "herringbone halves must cancel axially"
    key = left & right
    rep["key_interference_mm3"] = sum(s.volume for s in key.solids()) if key is not None else 0.0
    rep["key_engagement_mm"] = D.CHEVRON_KEY_L
    rep["collar_to_collar_mm"] = gate_cache.distance(left, right)
    assert rep["key_interference_mm3"] <= tol and rep["collar_to_collar_mm"] <= 0.05
    rep["crest_to_glass_mm"] = min(left.bounding_box().min.Z, right.bounding_box().min.Z)
    if beam is not None:
        rep["crest_to_beam_mm"] = min(gate_cache.distance(left, beam), gate_cache.distance(right, beam))
        rep["freeloft_to_beam_mm"] = gate_cache.distance(loft, beam)
    return rep


def end_plug_right(od: float = D.DRUM_OD, idd: float = D.DRUM_ID):
    x_in = HALF - D.PLUG_INSERT
    x_fl = HALF + D.PLUG_FLANGE_T
    x_hub = x_fl + D.PLUG_HUB_L
    p = cyl_x(idd - D.PRESS, x_in, HALF, AY, AZ)
    p += cyl_x(od, HALF, x_fl, AY, AZ)
    p += cyl_x(D.PLUG_HUB_D, x_fl, x_hub, AY, AZ)
    p -= cyl_x(D.ROD_D_NOM + D.FIT, x_in - D.EPS, x_hub + D.EPS, AY, AZ)
    p -= cyl_z(2.5, AZ, AZ + D.PLUG_HUB_D / 2 + D.EPS, (x_fl + x_hub) / 2, AY)   # M3 set screw
    # Weight-relief annulus inside the insert
    p -= cyl_x(28.0, x_in - D.EPS, HALF - 3.0, AY, AZ) - cyl_x(10.0, x_in - 1, HALF, AY, AZ)
    return p


def proto_rod():
    """Bought Ø4 x 400 EN31 steel rod, uncut: right end at the 25GA shaft tip as in the core, extra 10 mm on the left."""
    return cyl_x(D.ROD_D, -D.PROTO_ROD_X_LEFT, D.ROD_X, AY, AZ)


def proto_coupler():
    """Printed PETG coupler: same Ø12 x 18.5 and Ø4 bore, an M3 x 4 heat-set insert pocket (Ø4, floor 0.1 above the bore)
    over each grub position instead of the radial Ø2.5 holes."""
    c = cyl_x(D.COUPLER_D, D.COUPLER_X0, D.COUPLER_X1, AY, AZ)
    r_bore = (D.ROD_D_NOM + D.FIT) / 2
    c -= cyl_x(2 * r_bore, D.COUPLER_X0 - D.EPS, D.COUPLER_X1 + D.EPS, AY, AZ)
    for x in (D.COUPLER_X0 + 5.0, D.COUPLER_X1 - 3.5):
        c -= cyl_z(D.PROTO_INSERT_D, AZ + r_bore + 0.1, AZ + D.COUPLER_D / 2 + D.EPS, x, AY)   # insert pocket
        c -= cyl_z(3.0, AZ, AZ + r_bore + 0.2, x, AY)                                       # grub path through the insert
    return c


def ga25_coupler():
    c = cyl_x(D.COUPLER_D, D.COUPLER_X0, D.COUPLER_X1, AY, AZ)
    c -= cyl_x(D.ROD_D_NOM + D.FIT, D.COUPLER_X0 - D.EPS, D.COUPLER_X1 + D.EPS, AY, AZ)
    for x in (D.COUPLER_X0 + 5.0, D.COUPLER_X1 - 3.5):
        c -= cyl_z(2.5, AZ, AZ + D.COUPLER_D / 2 + D.EPS, x, AY)
    return c


def n20_drive_hub_right():
    """Drive hub (drawing ARC-M-02): Ø10 press section in the lip-less Delrin wheel (Ø2 cross-dowel transmits
    torque) | Ø11 shoulder on the 688-2RS inner race | Ø8 h6 journal through the 688 + NBR lip seal | Ø3 bore +
    M2.5 grub on the N20 shaft flat. The wheel presses on from the plain inner end up to the shoulder (the v3
    Ø12 collar trapped it: the wheel could pass neither); the hub end stays 0.2 inside the wheel face so a flat
    press plate seats the wheel and the drill jig stands on the wheel face.
    Rail load path: wheel -> hub -> 688 in the endplate (N20 sees torque only)."""
    y, z = -D.WHEEL_TOP_Y, D.WHEEL_TOP_Z
    x_end = D.N20_FACE_X - 0.5
    h = cyl_x(D.MR105_OD - D.PRESS, D.WHEEL_X_IN + D.HUB_RECESS, D.WHEEL_X_OUT, y, z)
    h += cyl_x(11.0, D.WHEEL_X_OUT, D.PLATE_X_IN, y, z)
    h += cyl_x(D.HUB_JOURNAL_D, D.PLATE_X_IN, x_end, y, z)
    h -= cyl_x(D.N20_SHAFT_D + D.FIT, x_end - D.N20_SHAFT_L, x_end + D.EPS, y, z)
    h -= cyl_z(2.0, z, z + D.HUB_JOURNAL_D / 2 + D.EPS, x_end - 2.0, y)         # M2.5 grub, under the cap port
    h -= cyl_z(2.0, z - 7.0, z + 7.0, D.PIN_DRIVE_X, y)                         # dowel cross-hole
    return h


CHEVRON_MATERIAL = ("TPU 95A chevron flail collar; slide-in microfiber strip in each crest slot", "FDM")


def build_roller() -> list[Part]:
    collar_l, collar_r = build_chevron_flail_drum()
    geo = [
        ("axle_rod_EN31", axle_rod(), D.RHO_STEEL, C_STEEL),
        ("drum_UPVC", drum(), D.RHO_UPVC, C_UPVC),
        ("L_chevron_flail_collar", collar_l, D.RHO_TPU, C_SLEEVE_L),
        ("R_chevron_flail_collar", collar_r, D.RHO_TPU, C_SLEEVE),
        ("R_end_plug", end_plug_right(), D.RHO_UPVC, C_UPVC),
        ("L_end_plug", mirror_x(end_plug_right()), D.RHO_UPVC, C_UPVC),
        ("R_ga25_coupler", ga25_coupler(), D.RHO_AL6061, C_AL),
        ("R_n20_drive_hub", n20_drive_hub_right(), D.RHO_AL6061, C_AL),
        ("L_n20_drive_hub", mirror_x(n20_drive_hub_right()), D.RHO_AL6061, C_AL),
    ]
    parts = [Part(n, single_solid(s, n), density=r, color=c, group="roller") for n, s, r, c in geo]
    parts[0].meta["material"] = ("EN31 silver steel, Ø4 h6 ground, 60 HRC", "COTS (do not cut)")
    for p in parts:
        if "chevron" in p.name:
            p.meta["material"] = CHEVRON_MATERIAL
    return parts


if __name__ == "__main__":
    for p in build_roller():
        bb = p.shape.bounding_box()
        print(f"{p.name:<20} {p.mass:7.2f} g  X[{bb.min.X:7.2f},{bb.max.X:7.2f}]")
