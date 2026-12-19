"""
ARC — Stationary De-Duster Comb Rake
================================================
Two mirrored TPU 95A comb halves hang in the rear-upper quadrant of the roller
(teeth tips at Y ≈ 10.5..15.5, Z ≈ 45.7..48.6). With the roller turning +ω
about +X the rear side is the UP-stroke, so each microfiber-faced chevron crest
is combed on its way up. The pile flexes through the 1.0 mm tooth engagement
and snaps back, which flicks loose silica down the rear face into the air-knife
draft. The blade crests then pass over the top and come down onto the glass
already cleaned.

The teeth are sized to comb ONLY the soft pile (r 24.2 .. 26.3). The tip radius
(COMB_TIP_R = 25.3) keeps 1.1 mm clear of the rigid TPU crest (r 24.2, v5), so the
comb never meets a blade edge-on: no impact torque ripple and no blade wear.

Mounting (no fasteners, no new tray penetrations):
    * Each half has a fork that straddles one existing cowl hanger rib
      (X = ±60). Two Ø2.0 detent nubs snap into Ø2.1 blind holes in the rib
      sides.
    * The spine and fork top faces land flat on the tray-floor underside
      (Z = TRAY_Z0). Once the cowl is screwed up, the comb is trapped in Z.
    * Fit: clip the combs onto the hanger ribs, then fit the cowl as before.
"""

from __future__ import annotations

from . import datums as D
from .air_knife_cowl import HANGER_T, HANGER_X, HANGER_Y
from .primitives import Part, box, cyl_x, mirror_x, single_solid

C_COMB = (0.15, 0.15, 0.17)

C_FIT = D.FIT / 2                    # radial/side clearance on every slip face
TINE_T = 2.0
TINE_Z0 = 45.5
YOKE_T = 2.5
ARM_W = 8.0
DETENT_D = 2.0                       # nub on the tine
DETENT_HOLE_D = 2.1                  # blind hole in the rib side (cowl)
DETENT_L = 1.1
DETENT_HOLE_L = 1.2
DETENT_Y = sum(HANGER_Y) / 2         # 53.0
DETENT_Z = 47.5                      # below the M3 heat-set bore (Z >= TRAY_Z0 - 6 = 49)

RIB_X0 = HANGER_X - HANGER_T / 2     # 56.5
RIB_X1 = HANGER_X + HANGER_T / 2     # 63.5


def rib_detent_holes_right():
    """Blind detent holes cut into both side faces of the RIGHT hanger rib (used by the cowl)."""
    h = cyl_x(DETENT_HOLE_D, RIB_X0 - D.EPS, RIB_X0 + DETENT_HOLE_L, DETENT_Y, DETENT_Z)
    h += cyl_x(DETENT_HOLE_D, RIB_X1 - DETENT_HOLE_L, RIB_X1 + D.EPS, DETENT_Y, DETENT_Z)
    return h


def comb_rake_right():
    z_top = D.TRAY_Z0
    x0, x1 = D.COMB_X_IN, D.COMB_X_OUT
    c = box(x0, x1, *D.COMB_SPINE_Y, D.COMB_SPINE_Z0, z_top)                       # spine
    n = int((x1 - x0 - D.COMB_TOOTH_T) / D.COMB_PITCH) + 1
    off = (x1 - x0 - (n - 1) * D.COMB_PITCH) / 2
    for i in range(n):                                                             # teeth
        xc = x0 + off + i * D.COMB_PITCH
        c += box(xc - D.COMB_TOOTH_T / 2, xc + D.COMB_TOOTH_T / 2, *D.COMB_TOOTH_Y,
                 D.AXLE_Z + 15.0, D.COMB_SPINE_Z0 + 0.01)
    c -= cyl_x(2 * D.COMB_TIP_R, -D.ROD_X, D.ROD_X, D.AXLE_Y, D.AXLE_Z)           # tip arc r = 25.6
    # Arm -> yoke -> fork straddling the hanger rib
    y_rib0, y_rib1 = HANGER_Y
    xi, xo = RIB_X0 - C_FIT, RIB_X1 + C_FIT
    c += box(HANGER_X - ARM_W / 2, HANGER_X + ARM_W / 2, D.COMB_SPINE_Y[1] - 0.1, y_rib0 - C_FIT - YOKE_T + 0.1,
             D.COMB_SPINE_Z0, z_top)
    c += box(xi - TINE_T, xo + TINE_T, y_rib0 - C_FIT - YOKE_T, y_rib0 - C_FIT, TINE_Z0, z_top)
    c += box(xi - TINE_T, xi, y_rib0 - C_FIT - 0.01, y_rib1, TINE_Z0, z_top)
    c += box(xo, xo + TINE_T, y_rib0 - C_FIT - 0.01, y_rib1, TINE_Z0, z_top)
    c += cyl_x(DETENT_D, xi - 0.01, RIB_X0 + DETENT_L, DETENT_Y, DETENT_Z)
    c += cyl_x(DETENT_D, RIB_X1 - DETENT_L, xo + 0.01, DETENT_Y, DETENT_Z)
    return c


def verify_comb(comb, crest_cyl) -> dict:
    """Teeth must miss the rigid crest and engage the pile no deeper than its loft."""
    clr = comb.distance_to(crest_cyl)
    engage = D.SLEEVE_FREE_D / 2 - (D.CHEVRON_TIP_D / 2 + clr)
    rep = {"comb_to_rigid_crest_mm": clr, "comb_pile_engagement_mm": engage}
    assert clr >= 0.5, f"comb teeth {clr:.3f} mm from the rigid chevron crest (< 0.5)"
    assert 0.0 < engage <= D.SLEEVE_FREE_D / 2 - D.CHEVRON_TIP_D / 2, f"pile engagement {engage:.3f} mm"
    return rep


def build_comb() -> list[Part]:
    r = single_solid(comb_rake_right(), "R_comb_rake")
    l = single_solid(mirror_x(r), "L_comb_rake")
    crest = cyl_x(D.CHEVRON_TIP_D, -D.DRUM_LEN / 2, D.DRUM_LEN / 2, D.AXLE_Y, D.AXLE_Z)
    rep = verify_comb(r, crest)
    mat = ("TPU 95A de-duster comb rake", "FDM")
    return [Part(f"{t}_comb_rake", s, density=D.RHO_TPU, color=C_COMB, group="air_knife",
                 meta={"material": mat, **rep}) for t, s in (("L", l), ("R", r))]


if __name__ == "__main__":
    for p in build_comb():
        bb = p.shape.bounding_box()
        print(f"{p.name:<14} {p.mass:6.2f} g  {bb.size.X:6.1f} x {bb.size.Y:5.1f} x {bb.size.Z:5.1f}  {p.meta}")
