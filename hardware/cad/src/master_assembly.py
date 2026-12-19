"""
ARC — Clean-Sheet MASTER ASSEMBLY & AUDIT
=====================================================
1. Builds every subsystem in the single global datum frame.
2. Topology gate   : every part must be ONE valid, closed B-Rep solid.
3. Datum gate      : immutable constraints re-measured from the geometry.
4. Collision matrix: full pairwise OpenCASCADE boolean COMMON (AABB
                     pre-filter, then exact volume) incl. rails + glass.
5. Mass / CoG      : composite moving-carriage mass and 3D CoG.
   + Connectivity  : no floating hardware (single contact graph).
   + Kinematics    : eccentric cam swept 0..360° without interference.
   + Manufacturing : every FDM part fits the print bed.
   + Modularity    : every part in one kit; every kit screws onto the core (kits.py).
6. Export          : coloured unified + exploded STEP, per-part STEP/STL,
                     BOM (CSV + Markdown), optional f3d renders.

Run from the repo root:
    python -m hardware.cad.src.master_assembly [--render] [--no-export] [--config product|base|base+<kit>]
Tiers other than product run the gates only: the exports always describe the product.
Exit code 0 = every gate PASSED.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import math
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from build123d import Axis, Color, Compound, Pos, export_step, export_stl

from . import datums as D
from .air_knife_cowl import build_air_knife
from .armored_tray import PENETRATIONS, build_tray
from .desert_thermal import evaluate as thermal_evaluate, evaluate_lab as thermal_evaluate_lab
from . import assembly_sequence, gate_cache, kits
from .tooling import export_tooling
from .bogie_endplate import ECC_Y, build_bogie
from .primitives import Part, box
from .de_duster_comb import build_comb
from .roller_assembly import build_roller, verify_chevron
from .proto_tier import build_proto

ROOT = Path(__file__).resolve().parents[1]
EXPORTS = ROOT / "exports"
STEP_OUT = EXPORTS / "arc_master_assembly.step"
STEP_EXPLODED = EXPORTS / "arc_exploded.step"
BOM_CSV = EXPORTS / "arc_bom.csv"
BOM_MD = EXPORTS / "arc_bom.md"
RENDERS = EXPORTS / "renders"


# --------------------------------------------------------------------------
def build_environment() -> list[Part]:
    """Static test-bed: 2020 guide rails (along Y) and the glass panel."""
    from build123d import Plane, extrude
    from .armored_tray import vslot_section
    rails = []
    for sx, tag in ((-1, "L"), (1, "R")):
        # Plane.XZ: local (u, v) = global (X, Z), normal -Y -> extrude from +L/2 toward -L/2
        sec = vslot_section(Plane.XZ.offset(-D.RAIL_LEN / 2), sx * D.RAIL_X, D.RAIL_Z)
        rails.append(Part(f"ENV_{tag}_rail_2020", extrude(sec, D.RAIL_LEN),
                          density=D.RHO_AL6063, color=(0.72, 0.73, 0.75), moving=False, group="environment"))
    glass = Part("ENV_glass_panel", box(-148.0, 148.0, -300, 300, -3.2, 0.0), density=2.5e-3,
                 color=(0.05, 0.08, 0.14), moving=False, group="environment")
    return rails + [glass]


def build_all(config: str = "product") -> list[Part]:
    """The parts of one tier: 'product' (default), 'base', 'base+<kit>' or 'proto'."""
    return tier_parts(build_registered(), kits.parse_config(config))


PROTO_RHO = {"PETG": D.RHO_PETG, "ASA": D.RHO_ASA, "TPU": D.RHO_TPU}


def tier_parts(all_parts: list[Part], cfg) -> list[Part]:
    """The parts `cfg` fits. In proto, parts that only change material are copies with the proto density
    (the shapes are shared, so the gate cache still knows them)."""
    import dataclasses
    out = []
    for p in all_parts:
        if not cfg.includes(p):
            continue
        mat = kits.proto_material(p.name) if cfg.is_proto else None
        if mat:
            meta = {k: v for k, v in p.meta.items() if k != "material"}
            meta["proto_material"] = mat
            p = dataclasses.replace(p, density=PROTO_RHO[mat], mass_g=None, meta=meta)
        out.append(p)
    return out


def by_name(parts) -> dict:
    """Name -> part, plus each proto stand-in under the core name it replaces (gates that look parts up by
    their core name then measure the proto part)."""
    P = {p.name: p for p in parts}
    for p in parts:
        for key in ("stands_for", "also_stands_for"):
            if key in p.meta:
                P.setdefault(p.meta[key], p)
    return P


def build_registered() -> list[Part]:
    """Every part of every tier (kit field set), before a config picks its own."""
    parts: list[Part] = []
    parts += build_tray()
    parts += build_bogie(+1)
    parts += build_bogie(-1)
    parts += build_roller()
    parts += build_air_knife()
    parts += build_comb()
    parts += build_proto()
    parts += build_environment()
    names = [p.name for p in parts]
    assert len(names) == len(set(names)), "duplicate part names"
    return kits.assign_kits(parts)


# --------------------------------------------------------------------------
def topology_gate(parts) -> bool:
    ok = True
    for p in parts:
        n = len(p.shape.solids())
        valid = p.shape.is_valid
        closed = all(s.is_manifold for s in p.shape.solids()) if hasattr(p.shape, "solids") else True
        if n != 1 or not valid or not closed or p.volume <= 0:
            print(f"   [FAIL] {p.name}: solids={n} valid={valid} manifold={closed} vol={p.volume:.3f}")
            ok = False
    return ok


def datum_gate(parts, fitted=frozenset(kits.KITS)) -> list[tuple[str, float, float, bool]]:
    """`fitted`: the kits this tier carries. Rows about a kit that is not fitted are left out."""
    P = by_name(parts)
    rows = []

    def chk(label, measured, target, tol=1e-3):
        rows.append((label, measured, target, abs(measured - target) <= tol))

    rb = P["axle_rod_EN31"].shape.bounding_box()
    proto_rod = P["axle_rod_EN31"].name == "proto_rod_4mm"      # bought 400 mm rod used uncut: 10 mm longer, to the left
    x_lo = -D.PROTO_ROD_X_LEFT if proto_rod else -195.0
    chk("Rod X min", rb.min.X, x_lo)
    chk("Rod X max", rb.max.X, +195.0)
    chk("Rod length", rb.size.X, D.PROTO_ROD_LEN if proto_rod else 390.0)
    chk("Rod symmetry (Xmin+Xmax)", rb.min.X + rb.max.X, x_lo + 195.0)
    rp = P["R_endplate"].shape.bounding_box()
    lp = P["L_endplate"].shape.bounding_box()
    chk("R overhang past plate", rb.max.X - D.PLATE_X_OUT, 20.0)
    chk("L overhang past plate", -D.PLATE_X_OUT - rb.min.X, 20.0 - x_lo - 195.0)
    chk("R plate inner face X", rp.min.X, 170.0)
    chk("L plate inner face X", lp.max.X, -170.0)
    bb = P["crossbeam_2020"].shape.bounding_box()
    chk("Beam length", bb.size.X, 350.0)
    chk("Beam centre Y", bb.center().Y, -35.0)
    chk("Beam centre Z", bb.center().Z, 45.0)
    chk("Axle Z (free-loft - 1.0)", (rb.min.Z + rb.max.Z) / 2, 25.3)
    if "L_chevron_flail_collar" in P:      # proto has no collars: strips are taped on the pipe (nothing to measure)
        cl, cr = P["L_chevron_flail_collar"].shape, P["R_chevron_flail_collar"].shape
        chk("Chevron flail span", cr.bounding_box().max.X - cl.bounding_box().min.X, D.DRUM_LEN)
        cv = verify_chevron(cl, cr, P["crossbeam_2020"].shape)
        chk("Chevron crest Ø (L)", cv["L_tip_d_mm"], D.CHEVRON_TIP_D)
        chk("Chevron crest Ø (R)", cv["R_tip_d_mm"], D.CHEVRON_TIP_D)
        chk("Chevron helix L (+30°)", cv["L_helix_deg"], +D.CHEVRON_HELIX_DEG, tol=0.05)
        chk("Chevron helix R (-30°)", cv["R_helix_deg"], -D.CHEVRON_HELIX_DEG, tol=0.05)
        chk("Net axial thrust coeff", cv["net_axial_thrust_coeff"], 0.0)
        chk("Chevron vol outside Ø52.6", cv["L_vol_outside_freeloft"] + cv["R_vol_outside_freeloft"], 0.0,
            tol=D.COLLISION_TOL_MM3)
        rows.append(("Crest -> crossbeam clr", cv["crest_to_beam_mm"], 0.0, cv["crest_to_beam_mm"] > 0.0))
        rows.append(("Free-loft -> crossbeam clr", cv["freeloft_to_beam_mm"], 0.0, cv["freeloft_to_beam_mm"] > 0.0))
    for t in "LR" if "air_knife" in fitted else "":
        cm = P[f"{t}_comb_rake"].meta
        rows.append((f"{t} comb -> rigid crest >= 0.5", cm["comb_to_rigid_crest_mm"], 0.5,
                     cm["comb_to_rigid_crest_mm"] >= 0.5))
        lim = D.SLEEVE_FREE_D / 2 - D.CHEVRON_TIP_D / 2
        rows.append((f"{t} comb pile engage <= {lim:.1f}", cm["comb_pile_engagement_mm"], lim,
                     0.0 < cm["comb_pile_engagement_mm"] <= lim))
    gm = P["R_ga25_motor"].shape.bounding_box()
    chk("25GA coaxial (Y)", gm.center().Y, D.AXLE_Y)
    chk("25GA coaxial (Z)", gm.center().Z, D.AXLE_Z)
    for tag in ("front_drive", "rear", "bottom"):
        w = P[f"R_vwheel_body_{tag}"].shape.bounding_box()
        chk(f"R wheel {tag} centre Y", w.center().Y,
            {"front_drive": -D.WHEEL_TOP_Y, "rear": D.WHEEL_TOP_Y, "bottom": D.WHEEL_BOT_Y}[tag])
        chk(f"R wheel {tag} centre Z", w.center().Z,
            D.WHEEL_BOT_Z if tag == "bottom" else D.WHEEL_TOP_Z)
    # V-wheel seating: 45° flanks sit on the rail's V-groove chamfers at the nominal flank gap
    # (the eccentric closes it as preload). A flat-tangent or mis-spaced wheel shows up here.
    for s in ("L", "R"):
        rail = P[f"ENV_{s}_rail_2020"].shape
        for tag in ("front_drive", "rear", "bottom"):
            gap = gate_cache.distance(P[f"{s}_vwheel_body_{tag}"].shape, rail)
            chk(f"{s} {tag} wheel->V flank gap", gap, D.VWHEEL_SEAT_CLR, tol=0.005)
    # Free-loft (Ø52.6) pile envelope vs every non-rotating carriage part
    from .air_knife_cowl import free_loft_sleeve
    loft = free_loft_sleeve()
    lb = loft.bounding_box()
    rotating = {"axle_rod_EN31", "drum_UPVC", "L_chevron_flail_collar", "R_chevron_flail_collar",
                "R_end_plug", "L_end_plug", "R_ga25_coupler", "L_proto_flail_collar", "R_proto_flail_collar"}
    rotating |= {P[n].name for n in list(rotating) if n in P}        # proto stand-ins rotate too
    pile_combs = {"L_comb_rake", "R_comb_rake"}     # intentionally comb the pile; gated separately above
    worst = []
    for p in parts:
        if p.name in rotating or p.name in pile_combs or not p.moving:
            continue
        b = gate_cache.bbox(p.shape)
        if b.min.X > lb.max.X or b.max.X < lb.min.X or b.min.Z > lb.max.Z + 10:
            continue
        worst.append((gate_cache.distance(p.shape, loft), p.name))
    worst.sort()
    for d, n in worst[:3]:
        rows.append((f"Free-loft clr: {n}"[:30], d, 0.0, d > 0.0))
    # End-stops: in the lane of the rail-end stop block (over the rail, rail top up to the shelf), each
    # switch roller must reach the block first, with room left for the lever's travel and the braking.
    for end, sy in (("front", -1), ("rear", 1)):
        sw = P.get(f"L_endstop_switch_{end}")
        if sw is None:
            rows.append((f"End-stop {end} fitted", 0.0, 1.0, False))
            continue
        lead = endstop_lead(parts, sw, sy)
        rows.append((f"End-stop {end} leads by >= {ENDSTOP_LEAD_MIN:.0f}", lead, ENDSTOP_LEAD_MIN, lead >= ENDSTOP_LEAD_MIN))
    if "air_knife" in fitted:
        m = P["air_knife_cowl"].meta
        chk("Jet impact Y", m["jet_impact_y_mm"], 14.0, tol=0.01)
        rows.append(("Air-knife clearance >= 6.0", m["cowl_to_freeloft_mm"], 6.0, m["cowl_to_freeloft_mm"] >= 6.0))
        rows.append(("Knife contraction (mouth/slit)", m["contraction_ratio"], 1.0, m["contraction_ratio"] > 1.0))
    return rows


ENDSTOP_LEAD_MIN = 6.0     # roller ahead of every other part in the block's lane: lever travel + braking


def endstop_lead(parts, sw, sy) -> float:
    """How far the switch's roller leads every other carriage part (other than the switch itself) into
    the lane the rail-end block occupies (left rail width, rail top up to the shelf underside)."""
    from .primitives import box as _box
    x0, x1 = -D.RAIL_X - D.RAIL_W / 2, -D.RAIL_X + D.RAIL_W / 2
    lane = _box(x0, x1, -400, 400, D.RAIL_TOP_Z + 0.05, D.SW_Z1 - 0.05)
    def reach(shape):                     # furthest point toward the block (tight bounding box of the lane part)
        c = shape & lane
        if c is None or not c.solids():
            return None
        b = c.bounding_box()
        return b.max.Y if sy > 0 else b.min.Y

    lead_y = reach(sw.shape)
    worst = None
    for p in parts:
        if not p.moving or p.name == sw.name:
            continue
        bb = gate_cache.bbox(p.shape)
        if bb.max.X < x0 or bb.min.X > x1 or bb.max.Z < D.RAIL_TOP_Z or bb.min.Z > D.SW_Z1:
            continue
        y = reach(p.shape)
        if y is not None and (worst is None or sy * y > sy * worst):
            worst = y
    return sy * (lead_y - worst) if worst is not None else 99.0


def material_of(p: Part) -> tuple[str, str]:
    if "material" in p.meta:
        return p.meta["material"]
    if p.mass_g is not None:
        return ("Purchased assembly", "COTS")
    return D.MATERIALS.get(p.density, ("?", "?"))


def manufacturability_gate(parts):
    """Every FDM part must fit the print bed in some axis-aligned orientation."""
    bed = sorted(D.PRINT_BED)
    rows = []
    for p in parts:
        if not p.moving or material_of(p)[1] != "FDM":
            continue
        sz = gate_cache.bbox(p.shape).size
        dims = sorted((sz.X, sz.Y, sz.Z))
        rows.append((p.name, dims, all(d <= b for d, b in zip(dims, bed))))
    return rows


def sealing_gate(parts, fitted=frozenset(kits.KITS)):
    """Every registered enclosure penetration must be closed by a part in contact with the tray.
    Rows are (opening, closer, ok); ok is None for a hole left open because its closer's kit is not
    fitted ("lab only": allowed, but listed)."""
    P = {p.name: p for p in parts}
    if "tray" not in P:                     # proto: plain PETG box, not sealed by design (lab only)
        return [("proto box: cover, cable exits, clamp holes", "-", None)]
    tray = P["tray"].shape
    rows = []
    for desc, closer in PENETRATIONS:
        ok = closer in P and (closer == "tray" or gate_cache.distance(P[closer].shape, tray) <= 0.05)
        if closer not in P and kits.kit_of(closer) not in fitted:
            ok = None
        rows.append((desc, closer, ok))
    return rows


def unit_cost(family: str, p: Part):
    for key, c in D.COST_COTS.items():
        if family.startswith(key):
            return c
    if re.search(r"(_M2_5|_M2x|_M2$|_M3|_M5|_M6|_M3x|_M5_)", family) or family.startswith(("nut_", "bolt_")):
        return D.COST_FASTENER
    proc = material_of(p)[1]
    rate = D.COST_PER_G.get(proc, {}).get(p.density)
    return rate * p.mass if rate is not None else None


def eccentric_sweep(parts, step_deg: float = 30.0):
    """Rotate each bottom-wheel eccentric stack about its boss axis through a full
    turn and boolean it against every other carriage part (rails excluded: the
    throw is what generates the rail pinch preload)."""
    worst = (0.0, "", "", 0.0)
    n_checks = 0
    if any(p.name == "R_proto_endplate" for p in parts):
        return slot_sweep(parts)
    for sx, tag in ((1, "R"), (-1, "L")):
        stack_names = {f"{tag}_{n}" for n in ("eccentric", "ecc_locknut_M6", "ecc_washer_M3", "ecc_wheel_M3x6",
                                              "vwheel_body_bottom", "brg_MR105_2RS_bottom_0", "brg_MR105_2RS_bottom_1")}
        stack = [p for p in parts if p.name in stack_names]
        others = [p for p in parts if p.moving and p.name not in stack_names]
        obbs = [gate_cache.bbox(o.shape) for o in others]
        axis = Axis((sx * D.PLATE_X_IN, ECC_Y, D.WHEEL_BOT_Z), (1, 0, 0))
        ang = step_deg
        while ang < 360.0:
            for sp in stack:
                rs = sp.shape.rotate(axis, ang)
                rkey = gate_cache.tag(sp.shape, f"rot{tuple(axis.position)!r}{tuple(axis.direction)!r}{ang!r}")
                a = rs.bounding_box()
                for o, b in zip(others, obbs):
                    if (a.max.X < b.min.X or b.max.X < a.min.X or a.max.Y < b.min.Y or
                            b.max.Y < a.min.Y or a.max.Z < b.min.Z or b.max.Z < a.min.Z):
                        continue
                    n_checks += 1
                    v = gate_cache.common_volume(rs, o.shape, a_key=rkey)
                    if v > worst[0]:
                        worst = (v, sp.name, o.name, ang)
            ang += step_deg
    return n_checks, worst


def slot_sweep(parts):
    """Proto: the bottom wheel hangs on an M5 screw in a vertical slot. Slide the whole stack (wheel, bearings,
    screw, spacer, nut) through the slot's travel (rails excluded: pushing up against the rail is the preload)
    and boolean it against every other carriage part. Returns (n_checks, (worst mm^3, part, other, dz))."""
    from build123d import Pos
    worst = (0.0, "", "", 0.0)
    n_checks = 0
    dz_hi = D.PROTO_BOT_SLOT_ABOVE
    steps = [-(D.PROTO_BOT_SLOT_TRAVEL - dz_hi), -(D.PROTO_BOT_SLOT_TRAVEL - dz_hi) / 2, dz_hi / 2, dz_hi]
    for tag in ("R", "L"):
        stack_names = {f"{tag}_{n}" for n in ("proto_spacer_bottom", "proto_bolt_bottom_M5", "proto_nut_bottom_M5",
                                              "vwheel_body_bottom", "brg_MR105_2RS_bottom_0", "brg_MR105_2RS_bottom_1")}
        stack = [p for p in parts if p.name in stack_names]
        others = [p for p in parts if p.moving and p.name not in stack_names]
        obbs = [gate_cache.bbox(o.shape) for o in others]
        for dz in steps:
            for sp in stack:
                rs = Pos(0, 0, dz) * sp.shape
                rkey = gate_cache.tag(sp.shape, f"slide_z{dz!r}")
                a = rs.bounding_box()
                for o, b in zip(others, obbs):
                    if (a.max.X < b.min.X or b.max.X < a.min.X or a.max.Y < b.min.Y or
                            b.max.Y < a.min.Y or a.max.Z < b.min.Z or b.max.Z < a.min.Z):
                        continue
                    n_checks += 1
                    v = gate_cache.common_volume(rs, o.shape, a_key=rkey)
                    if v > worst[0]:
                        worst = (v, sp.name, o.name, dz)
    return n_checks, worst


def collision_matrix(parts):
    """Exact pairwise boolean interference. Returns (n_pairs, n_tested, hits)."""
    bbs = [gate_cache.bbox(p.shape) for p in parts]
    pad = 0.01
    hits, tested, n_pairs = [], 0, 0
    for i, j in itertools.combinations(range(len(parts)), 2):
        n_pairs += 1
        a, b = bbs[i], bbs[j]
        if (a.max.X < b.min.X - pad or b.max.X < a.min.X - pad or
                a.max.Y < b.min.Y - pad or b.max.Y < a.min.Y - pad or
                a.max.Z < b.min.Z - pad or b.max.Z < a.min.Z - pad):
            continue
        tested += 1
        vol = gate_cache.common_volume(parts[i].shape, parts[j].shape)
        if vol > D.COLLISION_TOL_MM3:
            hits.append((parts[i].name, parts[j].name, vol))
    return n_pairs, tested, hits


def _in_contact(a, b, tol: float, cache: dict | None) -> bool:
    """B-Rep distance <= tol. `cache` keeps answers for reuse across subsets of the same parts."""
    key = (frozenset((id(a), id(b))), tol)
    if cache is not None and key in cache:
        return cache[key]
    near = gate_cache.distance(a, b) <= tol
    if cache is not None:
        cache[key] = near
    return near


def connectivity_gate(parts, fit_tol: float = 0.5, cache: dict | None = None):
    """No floating hardware: build the contact graph of moving parts (edge if
    B-Rep distance <= fit_tol) and require a single connected component."""
    mov = [p for p in parts if p.moving]
    bbs = [gate_cache.bbox(p.shape) for p in mov]
    adj = {i: set() for i in range(len(mov))}
    cand = []                              # pairs whose boxes are within fit_tol: only these need the exact distance
    for i, j in itertools.combinations(range(len(mov)), 2):
        a, b = bbs[i], bbs[j]
        t = fit_tol
        if (a.max.X < b.min.X - t or b.max.X < a.min.X - t or a.max.Y < b.min.Y - t or
                b.max.Y < a.min.Y - t or a.max.Z < b.min.Z - t or b.max.Z < a.min.Z - t):
            continue
        cand.append((i, j))
    gate_cache.prefetch_distances([(mov[i].shape, mov[j].shape) for i, j in cand])
    for i, j in cand:
        if _in_contact(mov[i].shape, mov[j].shape, fit_tol, cache):
            adj[i].add(j)
            adj[j].add(i)
    seen, stack = {0}, [0]
    while stack:
        for k in adj[stack.pop()]:
            if k not in seen:
                seen.add(k)
                stack.append(k)
    floating = [mov[i].name for i in range(len(mov)) if i not in seen]
    n_edges = sum(len(v) for v in adj.values()) // 2
    return len(mov), n_edges, floating


def modularity_gate(all_parts, fit_tol: float = 0.5, cache: dict | None = None):
    """[3h] Every kit bolts onto the core and comes off without touching it. Takes the parts of ALL tiers
    (build_registered), whatever tier is being audited. Returns rows (check, ok, detail):
      1. registry: every carriage part is in exactly one kit, the one its `.kit` field names;
      2. the core alone is one connected component;
      3. each kit with the core (and the kits it requires) is one connected component;
      4. each separate piece of a kit reaches the core through its own screw, or is a declared press-in item
         touching the core. A core screw touching a loose piece is reported: that is a coupling;
      5. base-only parts do not interfere with the core."""
    cache = {} if cache is None else cache
    mov = [p for p in all_parts if p.moving]
    rows = []
    # Every contact question below is about two parts whose boxes are within fit_tol: measure them all at once.
    bbs = [gate_cache.bbox(p.shape) for p in mov]
    gate_cache.prefetch_distances([
        (mov[i].shape, mov[j].shape) for i, j in itertools.combinations(range(len(mov)), 2)
        if not (bbs[i].max.X < bbs[j].min.X - fit_tol or bbs[j].max.X < bbs[i].min.X - fit_tol or
                bbs[i].max.Y < bbs[j].min.Y - fit_tol or bbs[j].max.Y < bbs[i].min.Y - fit_tol or
                bbs[i].max.Z < bbs[j].min.Z - fit_tol or bbs[j].max.Z < bbs[i].min.Z - fit_tol)])

    bad = []
    for p in mov:
        found = kits.kits_matching(p.name)
        if found != [p.kit]:
            bad.append(f"{p.name} (kit '{p.kit}', registry says {found or 'nothing'})")
    rows.append(("every part in exactly one kit", not bad, "; ".join(bad) or f"{len(mov)} parts"))

    base_only = [p for p in mov if kits.base_only_entry(p.name)]
    core = [p for p in mov if p.kit == kits.CORE and not kits.base_only_entry(p.name)]
    _, _, floating = connectivity_gate(core, fit_tol, cache)
    rows.append(("core alone is connected", not floating,
                 f"floating: {', '.join(floating)}" if floating else f"{len(core)} parts"))

    def touching(a, group):
        bb = gate_cache.bbox(a.shape)
        out = []
        for o in group:
            b = gate_cache.bbox(o.shape)
            if (bb.max.X < b.min.X - fit_tol or b.max.X < bb.min.X - fit_tol or bb.max.Y < b.min.Y - fit_tol or
                    b.max.Y < bb.min.Y - fit_tol or bb.max.Z < b.min.Z - fit_tol or b.max.Z < bb.min.Z - fit_tol):
                continue
            if _in_contact(a.shape, o.shape, fit_tol, cache):
                out.append(o)
        return out

    for k in sorted({p.kit for p in mov} - {kits.CORE}):
        own = [p for p in mov if p.kit == k]
        needs = set(kits.KITS[k].requires) if k in kits.KITS else set()
        support = core + [p for p in mov if p.kit in needs]
        _, _, floating = connectivity_gate(support + own, fit_tol, cache)
        rows.append((f"kit {k} + core is connected", not floating,
                     f"floating: {', '.join(floating)}" if floating else f"{len(own)} kit parts"))
        # pieces: groups of the kit's parts that touch each other
        left, pieces = list(own), []
        while left:
            piece, todo = [], [left.pop(0)]
            while todo:
                a = todo.pop()
                piece.append(a)
                for o in touching(a, left):
                    left.remove(o)
                    todo.append(o)
            pieces.append(piece)
        loose = []
        for piece in pieces:
            fixed = any((kits.is_screw(p.name) or kits.is_press_in(p.name, k)) and touching(p, support)
                        for p in piece)
            if not fixed:
                held = sorted({o.name for p in piece for o in touching(p, support) if kits.is_screw(o.name)})
                what = " + ".join(sorted(p.name for p in piece))
                loose.append(f"{what}: no screw of its own into the core" +
                             (f"; it hangs on core screw {', '.join(held)}" if held else ""))
        rows.append((f"kit {k} is fixed by its own screws", not loose,
                     " | ".join(loose) or f"{len(pieces)} piece(s)"))

    clashes = []
    for p in base_only:
        pb = gate_cache.bbox(p.shape)
        for o in core:
            ob = gate_cache.bbox(o.shape)
            if (pb.max.X < ob.min.X - 0.01 or ob.max.X < pb.min.X - 0.01 or pb.max.Y < ob.min.Y - 0.01 or
                    ob.max.Y < pb.min.Y - 0.01 or pb.max.Z < ob.min.Z - 0.01 or ob.max.Z < pb.min.Z - 0.01):
                continue                      # boxes apart: the overlap is empty (same prefilter as the collision matrix)
            v = gate_cache.common_volume(p.shape, o.shape)
            if v > D.COLLISION_TOL_MM3:
                clashes.append(f"{p.name} x {o.name} {v:.4f} mm^3")
    waiting = [n for b in kits.BASE_ONLY if not b.built for n in b.names]
    detail = f"{len(base_only)} built" + (f", {len(waiting)} registered but not built yet" if waiting else "")
    rows.append(("base-only parts clear of the core", not clashes, "; ".join(clashes) or detail))
    return rows


def modularity_gate_proto(parts, fit_tol: float = 0.5, cache: dict | None = None):
    """[3h] for the proto tier. Upgrade kits are not offered on the proto box (it replaces the tray they bolt
    to), so the kit rows are skipped for the swapped parts. What is left: every part is in the registry as core
    or proto, every swap entry's core parts are gone and its proto parts are present, and the tier is one
    connected piece."""
    mov = [p for p in parts if p.moving]
    rows = []
    bad = [p.name for p in mov if p.kit not in (kits.CORE, kits.PROTO) or kits.kits_matching(p.name) != [p.kit]]
    rows.append(("every part is core or proto", not bad, ", ".join(bad) or f"{len(mov)} parts"))
    names = [p.name for p in mov]
    for e in kits.PROTO_REPLACEMENTS:
        left = [n for n in names if any(re.fullmatch(r, n) for r in e["removes"])]
        missing = [r for r in e["adds"] if not any(re.fullmatch(r, n) for n in names)]
        rows.append((f"swap: {e['adds'][0]}", not left and not missing,
                     (f"core parts still fitted: {left}" if left else "") + (f" missing: {missing}" if missing else "")
                     or f"{len(e['removes'])} core pattern(s) out"))
    _, _, floating = connectivity_gate(mov, fit_tol, cache)
    rows.append(("proto tier is connected", not floating, f"floating: {', '.join(floating)}" if floating
                 else f"{len(mov)} parts"))
    rows.append(("upgrade kits", True, "skipped: not offered on the proto box (swapped parts)"))
    return rows


def part_gate(all_parts, parts, name: str, fitted) -> bool:
    """`--part NAME`: the checks one part can fail, against its neighbours only (about a minute).
    Topology, bed size, the datum rows that name it, overlap with every other part of the tier, and contact
    (a carriage part must touch something). Returns True when all pass."""
    byname = {p.name: p for p in all_parts}
    if name not in byname:
        import difflib
        close = difflib.get_close_matches(name, byname, n=6, cutoff=0.4) or [n for n in byname if name.lower() in n.lower()][:6]
        print(f"  no part called '{name}'." + (f" Did you mean: {', '.join(close)}?" if close else ""))
        return False
    p = byname[name]
    pos = {id(q): k for k, q in enumerate(parts)}
    if id(p) not in pos:
        print(f"  '{name}' is in kit '{p.kit}', which is not fitted in this config.")
        return False
    ok = True
    print(f"PART {name}  (kit {p.kit}, group {p.group}, {'carriage' if p.moving else 'environment'})")
    solids, valid = len(p.shape.solids()), p.shape.is_valid
    t = solids == 1 and valid
    ok &= t
    print(f"  topology: {solids} solid(s), valid={valid} -> {'PASS' if t else 'FAIL'}")
    for n, dims, good in manufacturability_gate([p]):
        print(f"  bed size: {dims[2]:.1f} x {dims[1]:.1f} x {dims[0]:.1f} mm -> {'PASS' if good else 'FAIL'}")
        ok &= good
    rows = [r for r in datum_gate(parts, fitted) if name in r[0]]
    for label, meas, tgt, good in rows:
        print(f"  datum: {label:<30} {meas:+10.3f}  (target {tgt:+9.3f})  {'PASS' if good else 'FAIL'}")
        ok &= good
    if not rows:
        print("  datum: no datum row names this part")
    pb = gate_cache.bbox(p.shape)
    clashes, touching = [], []
    for o in parts:
        if o is p:
            continue
        ob = gate_cache.bbox(o.shape)
        if (pb.max.X < ob.min.X - 0.5 or ob.max.X < pb.min.X - 0.5 or pb.max.Y < ob.min.Y - 0.5 or
                ob.max.Y < pb.min.Y - 0.5 or pb.max.Z < ob.min.Z - 0.5 or ob.max.Z < pb.min.Z - 0.5):
            continue
        i, j = pos[id(p)], pos[id(o)]
        a, b = (p, o) if i < j else (o, p)                  # same operand order as the full collision matrix
        v = gate_cache.common_volume(a.shape, b.shape)
        if v > D.COLLISION_TOL_MM3:
            clashes.append((o.name, v))
        if o.moving and p.moving and gate_cache.distance(p.shape, o.shape) <= 0.5:
            touching.append(o.name)
    for n, v in clashes:
        print(f"  [CLASH] x {n}  {v:.4f} mm^3")
    print(f"  collisions: {len(clashes)} -> {'PASS' if not clashes else 'FAIL'}")
    ok &= not clashes
    if p.moving:
        print(f"  contacts (<= 0.5 mm): {len(touching)}: {', '.join(touching) or 'none'} -> {'PASS' if touching else 'FAIL (floating)'}")
        ok &= bool(touching)
    gate_cache.STORE.save()
    print(f"  {gate_cache.STORE.summary()}")
    print(f"RESULT [part {name}]: {'PASSED' if ok else 'FAILED'}")
    return ok


def mass_cog(parts):
    moving = [p for p in parts if p.moving]
    M = sum(p.mass for p in moving)
    cx = sum(p.mass * p.cog.X for p in moving) / M
    cy = sum(p.mass * p.cog.Y for p in moving) / M
    cz = sum(p.mass * p.cog.Z for p in moving) / M
    return M, (cx, cy, cz), moving


def export_all(parts, tiers: list[tuple] | None = None):
    (EXPORTS / "step").mkdir(parents=True, exist_ok=True)
    (EXPORTS / "stl").mkdir(parents=True, exist_ok=True)
    for stale in [*(EXPORTS / "step").glob("*.step"), *(EXPORTS / "stl").glob("*.stl")]:
        stale.unlink()   # generated artefacts only — avoids orphans after renames
    groups: dict[str, list] = {}
    for p in parts:
        s = p.shape
        s.label = p.name
        s.color = Color(*p.color)
        groups.setdefault(p.group, []).append(s)
        if p.moving:
            export_step(s, str(EXPORTS / "step" / f"{p.name}.step"))
            export_stl(s, str(EXPORTS / "stl" / f"{p.name}.stl"), tolerance=0.02, angular_tolerance=0.2)
    subs = [Compound(children=v, label=k) for k, v in groups.items()]
    asm = Compound(children=subs, label="ARC_MASTER_ASSEMBLY")
    export_step(asm, str(STEP_OUT))
    export_exploded(parts)
    export_tooling()
    _, cost, unpriced = export_bom(parts, tiers)
    BOM_COST[:] = [cost]
    if unpriced:
        print(f"    [warn] unpriced BOM items: {unpriced}")
    return asm


BOM_COST = [0.0]


EXPLODE = {"pod": (0, 0, 70), "spine": (0, 0, 0), "bogie_R": (90, 0, 0), "bogie_L": (-90, 0, 0),
           "roller": (0, 0, -70), "air_knife": (0, 90, -20)}


def export_exploded(parts):
    kids = []
    for p in parts:
        if not p.moving:
            continue
        off = EXPLODE.get(p.group, (0, 0, 0))
        if p.name.startswith(("lid_", "gasket")):
            off = (0, 0, 140)
        s = Pos(*off) * p.shape
        s.label, s.color = p.name, Color(*p.color)
        kids.append(s)
    export_step(Compound(children=kids, label="ARC_EXPLODED"), str(STEP_EXPLODED))


def _family(name: str) -> str:
    return re.sub(r"_\d{1,2}$", "", re.sub(r"^(L|R)_", "", name))   # strip side + instance index


def export_bom(parts, tiers: list[tuple] | None = None):
    """The product BOM (exports/arc_bom.*): a kit column, summaries by kit and tier, the first-robot board price."""
    from . import bom
    rws = bom.rows(parts, material_of, unit_cost)
    intro = ("Costs are budgetary INR estimates (Indian retail, Nov-2026, ±30 %); printed parts priced by filament mass. "
             "Rows are grouped by kit: core is the lab robot (tier `base`), every upgrade kit bolts on, `product` is "
             "core + every kit. The CSV has the same rows with a `kit` column.")
    return bom.write(rws, BOM_CSV, BOM_MD, "ARC — Clean-Sheet Carriage BOM (auto-generated)", intro,
                     tiers=tiers, notes=[bom.pcb_one_off_note(rws)])


def tier_summary(name: str, what: str, parts) -> tuple:
    """(name, kits, parts, mass, '₹ cost') for a BOM's tier table, priced like the product BOM (+ consumables)."""
    from . import bom
    n, m, c = bom.totals(bom.rows(parts, material_of, unit_cost))
    return (name, what, n, m, f"{c + sum(x for _, x in D.CONSUMABLES):,.0f}")


CONFIGS = EXPORTS / "configs"


def product_tiers(all_parts) -> list[tuple]:
    """Tier rows for the product BOM's summary. The proto has no price here: it is built from whatever you own."""
    prod = tier_parts(all_parts, kits.PRODUCT)
    base = tier_parts(all_parts, kits.parse_config("base"))
    proto = tier_parts(all_parts, kits.PROTO_CONFIG)
    from . import bom
    n, m, _ = bom.totals(bom.rows(proto, material_of, lambda *_: None))
    return [tier_summary("product", "core + every upgrade kit", prod),
            tier_summary("base", "core only (lab robot)", base),
            ("proto", "core with bought/printed swaps (first robot)", n, m, "see docs/parts-list.md")]


def export_tier(cfg, parts) -> list[str]:
    """exports/configs/<tier>/: assembly STEP and the tier's BOM (proto: no prices, plus the STLs of the proto-only parts)."""
    out = CONFIGS / cfg.name
    out.mkdir(parents=True, exist_ok=True)
    for stale in out.glob("*.step"):
        stale.unlink()
    groups: dict[str, list] = {}
    for p in parts:
        s = p.shape
        s.label, s.color = p.name, Color(*p.color)
        groups.setdefault(p.group, []).append(s)
    step = out / f"arc_{cfg.name}_assembly.step"
    export_step(Compound(children=[Compound(children=v, label=k) for k, v in groups.items()],
                         label=f"ARC_{cfg.name.upper()}_ASSEMBLY"), str(step))
    lines = [f"STEP : {step.relative_to(EXPORTS).as_posix()} ({step.stat().st_size / 1e6:.2f} MB)"]
    if cfg.is_proto:
        from . import bom
        (out / "stl").mkdir(exist_ok=True)
        for stale in (out / "stl").glob("*.stl"):
            stale.unlink()
        n = 0
        for p in parts:
            if p.moving and p.kit == kits.PROTO and material_of(p)[1] == "FDM":
                # printed spares: the file name carries the total number of copies to print (e.g. _x2 = one + one spare)
                copies = 1 + kits.PROTO_PRINT_SPARES.get(p.name, 0)
                stem = p.name if copies == 1 else f"{p.name}_x{copies}"
                export_stl(p.shape, str(out / "stl" / f"{stem}.stl"), tolerance=0.02, angular_tolerance=0.2)
                n += 1
        bom.write(bom.rows(parts, material_of, lambda *_: None), out / "arc_bom_proto.csv", out / "arc_bom_proto.md",
                  "ARC proto parts", "Parts in the CAD model of the first robot. Prices are not tracked for this version, so ignore the cost column.")
        lines += [f"STL  : {n} proto-only printed parts -> configs/proto/stl/",
                  "BOM  : configs/proto/arc_bom_proto.csv/.md"]
    else:
        from . import bom
        rws = bom.rows(parts, material_of, unit_cost)
        intro = (f"Tier `{cfg.name}`: " + ("core only, the lab robot. " if cfg.name == "base" else "") +
                 "Budgetary INR estimates (Indian retail, Nov-2026, ±30 %); printed parts priced by filament mass.")
        _, cost, _ = bom.write(rws, out / f"arc_bom_{cfg.name}.csv", out / f"arc_bom_{cfg.name}.md",
                               f"ARC — {cfg.name} BOM (auto-generated)", intro,
                               notes=[bom.pcb_one_off_note(rws)])
        lines.append(f"BOM  : configs/{cfg.name}/arc_bom_{cfg.name}.csv/.md (budgetary ₹{cost:,.0f})")
    return lines


VIEWS = {"iso": "-1,-0.8,-0.9", "front": "0,1,-0.35", "rear": "0.35,-1,-0.25", "right": "-1,0.6,-0.35"}


def render_views():
    f3d = shutil.which("f3d")
    if not f3d:
        return []
    RENDERS.mkdir(parents=True, exist_ok=True)
    out = []
    for name, cam in VIEWS.items():
        png = RENDERS / f"{name}.png"
        subprocess.run([f3d, str(STEP_OUT), f"--output={png}", "--resolution=1600,1000",
                        f"--camera-direction={cam}", "--up=+Z", "--camera-zoom-factor=1.4"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=180, check=False)
        if png.exists():
            out.append(png)
    return out


# --------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="ARC clean-sheet assembly + audit")
    ap.add_argument("--render", action="store_true", help="render PNG views with f3d")
    ap.add_argument("--no-export", action="store_true", help="skip STEP/STL/BOM export")
    ap.add_argument("--no-cache", action="store_true",
                    help="recompute every OpenCascade answer (also: ARC_GATE_CACHE=0). Release and CI builds use this")
    ap.add_argument("--part", help="check only this part against its neighbours (use with --no-export)")
    ap.add_argument("--config", default="product", help="product (default), base, base+<kit> or proto")
    args = ap.parse_args(argv)
    try:
        cfg = kits.parse_config(args.config)
    except kits.KitError as e:
        ap.error(str(e))
    if args.no_cache:
        gate_cache.disable()
    if args.part:
        args.no_export = True
    export = not args.no_export
    t0 = time.time()
    bar = "=" * 78
    print(bar)
    print(" ARC — CLEAN-SHEET MASTER ASSEMBLY AUDIT")
    print(bar)
    laps: list[tuple[str, float, int, int]] = []
    t_lap = [time.time()]
    last = [0, 0]
    gate_cache.STORE.reset_counters()

    def lap(name: str) -> None:
        now, st = time.time(), gate_cache.STORE
        laps.append((name, now - t_lap[0], st.hits - last[0], st.misses - last[1]))
        t_lap[0], last[0], last[1] = now, st.hits, st.misses
        st.save()                       # keep what we learned even if a later gate is stopped

    all_parts = build_registered()
    parts = tier_parts(all_parts, cfg)
    gate_cache.fingerprint_all(all_parts)          # before any gate touches the shapes
    absent = kits.absent_names(all_parts, cfg)
    contacts: dict = {}
    if args.part:
        print(f" Config: {cfg.name}   single-part check")
        return 0 if part_gate(all_parts, parts, args.part, cfg.fitted) else 1
    print(f" Config: {cfg.name}   kits fitted: {', '.join(k for k in kits.KITS if k in cfg.fitted)}")
    n_mov = sum(p.moving for p in parts)
    print(f" Parts built: {len(parts)}  ({n_mov} carriage, {len(parts) - n_mov} environment)  "
          f"[{time.time() - t0:.1f}s]")

    lap("build")
    print("\n[1] TOPOLOGY GATE (1 valid closed solid per part)")
    topo_ok = topology_gate(parts)
    print(f"    -> {'PASS' if topo_ok else 'FAIL'}")

    lap("1 topology")
    print("\n[2] IMMUTABLE DATUM GATE")
    rows = datum_gate(parts, cfg.fitted)
    for label, meas, tgt, ok in rows:
        print(f"    {label:<30} {meas:+10.3f}  (target {tgt:+9.3f})  {'PASS' if ok else 'FAIL'}")
    datum_ok = all(r[3] for r in rows)
    print(f"    -> {'PASS' if datum_ok else 'FAIL'}")

    lap("2 datum")
    print("\n[3] PAIRWISE OPENCASCADE COLLISION MATRIX")
    t1 = time.time()
    n_pairs, tested, hits = collision_matrix(parts)
    total_vol = sum(h[2] for h in hits)
    print(f"    Pairs: {n_pairs}   AABB-overlapping pairs booleaned: {tested}   [{time.time() - t1:.1f}s]")
    for a, b, v in sorted(hits, key=lambda h: -h[2]):
        print(f"    [CLASH] {a:<24} x {b:<24} {v:12.4f} mm^3")
    print(f"    Total interference volume: {total_vol:.4f} mm^3")
    coll_ok = not hits
    print(f"    -> {'PASS' if coll_ok else 'FAIL'}")

    lap("3 collision")
    print("\n[3b] CONNECTIVITY GATE (no floating parts; contact <= 0.5 mm fit)")
    n_mov_c, n_edges, floating = connectivity_gate(parts, cache=contacts)
    for n in floating:
        print(f"    [FLOATING] {n}")
    conn_ok = not floating
    print(f"    {n_mov_c} carriage parts, {n_edges} contact edges, 1 component required -> "
          f"{'PASS' if conn_ok else 'FAIL'}")

    lap("3b connectivity")
    print("\n[3h] MODULARITY GATE (every kit screws onto the core and comes off without touching it)")
    t_mod = time.time()
    if cfg.is_proto:
        krows = modularity_gate_proto(parts, cache=contacts)
    else:
        krows = modularity_gate([p for p in all_parts if p.kit != kits.PROTO], cache=contacts)
    for check, ok, detail in krows:
        print(f"    {check:<40} {'PASS' if ok else 'FAIL'}  {detail}")
    mod_ok = all(r[1] for r in krows)
    print(f"    [{time.time() - t_mod:.1f}s] -> {'PASS' if mod_ok else 'FAIL'}")

    lap("3h modularity")
    print("\n[3c] KINEMATIC GATE (" + ("bottom wheel slid through its slot" if cfg.is_proto else "eccentric cam swept 360° in 30° steps") + ")")
    n_chk, (wv, wa, wb, wang) = eccentric_sweep(parts)
    kin_ok = wv <= D.COLLISION_TOL_MM3
    detail = f"worst {wv:.4f} mm^3 ({wa} x {wb} @ {wang:.0f}°)" if wv > 0 else "no interference at any angle"
    print(f"    {n_chk} swept booleans, {detail} -> {'PASS' if kin_ok else 'FAIL'}")

    lap("3c kinematic")
    print(f"\n[3d] MANUFACTURABILITY GATE (FDM parts fit {D.PRINT_BED[0]:.0f}^3 mm bed)")
    mrows = manufacturability_gate(parts)
    for n, dims, ok in mrows:
        if not ok or max(dims) > 0.9 * max(D.PRINT_BED):
            print(f"    {n:<22} {dims[2]:6.1f} x {dims[1]:6.1f} x {dims[0]:6.1f}  {'PASS' if ok else 'FAIL'}")
    mfg_ok = all(r[2] for r in mrows)
    print(f"    {len(mrows)} FDM parts checked -> {'PASS' if mfg_ok else 'FAIL'}")

    lap("3d manufacturability")
    print("\n[3e] DESERT SEALING GATE (every enclosure penetration closed)")
    srows = sealing_gate(parts, cfg.fitted)
    for desc, closer, ok in srows:
        mark = ("LAB ONLY (proto: not sealed)" if cfg.is_proto else "LAB ONLY (open: kit not fitted)") if ok is None \
            else "PASS" if ok else "FAIL"
        print(f"    {desc:<30} <- {closer:<20} {mark}")
    seal_ok = all(r[2] is not False for r in srows)
    n_open = sum(r[2] is None for r in srows)
    print(f"    -> {'PASS' if seal_ok else 'FAIL'}" + (f" ({n_open} opening(s) lab only: not dust-sealed)" if n_open else ""))

    lap("3e sealing")
    print("\n[3g] ASSEMBLY-FEASIBILITY GATE (insertion paths at 1 mm steps + hex-key reach)")
    t2 = time.time()
    skipped: list = []
    arows = assembly_sequence.run(parts, absent, skipped)
    cur = None
    for seq, label, ok, detail in arows:
        if seq != cur:
            print(f"    {seq}")
            cur = seq
        if not ok:
            print(f"      [BLOCKED] {label}: {detail}")
    asm_ok = all(r[2] for r in arows)
    if skipped:
        print(f"    {len(skipped)} operation(s) skipped: their parts are not fitted in this config")
    print(f"    {len(arows)} assembly operations checked [{time.time() - t2:.1f}s] -> {'PASS' if asm_ok else 'FAIL'}")

    lap("3g assembly")
    if cfg.is_product:
        print(f"\n[3f] DESERT THERMAL GATE ({D.T_AMB_MAX:.0f} °C air, {D.T_GLASS_MAX:.0f} °C glass, {D.SOLAR_W_M2:.0f} W/m²)")
        trows, motor = thermal_evaluate()
        for r in trows:
            print(f"    {r['config']:<44} box {r['T_box']:6.1f} °C  hot-zone {r['T_hotzone']:6.1f} °C  "
                  f"{'OK' if r['batt_ok'] and r['elec_ok'] else 'over limit'}")
        final = trows[-1]
        print(f"    25GA after a 15-min pass: {motor['T_motor_end']:.1f} °C (limit 110)")
        therm_ok = final["batt_ok"] and final["elec_ok"] and motor["ok"]
        print(f"    v3 limits: battery <= {D.T_BATT_MAX:.0f} °C, electronics <= {D.T_ELEC_MAX:.0f} °C -> "
              f"{'PASS' if therm_ok else 'FAIL'}")
    else:
        print(f"\n[3f] LAB THERMAL GATE ({D.T_AMB_LAB:.0f} °C air, no sun, no heatsink; model, not a test)")
        r, motor = thermal_evaluate_lab()
        therm_ok = r["batt_ok"] and r["elec_ok"] and motor["ok"]
        print(f"    {r['config']:<44} box {r['T_box']:6.1f} °C  hot-zone {r['T_hotzone']:6.1f} °C  "
              f"{'OK' if r['batt_ok'] and r['elec_ok'] else 'over limit'}")
        print(f"    25GA after a 15-min pass: {motor['T_motor_end']:.1f} °C (limit 110)")
        if cfg.is_proto:
            soft = {"PETG": 70.0, "ASA": 95.0}
            for nm, lim_t, t in (("proto_box (PETG)", soft["PETG"], r["T_box"]),
                                 ("R_ga25_housing (ASA)", soft["ASA"], motor["T_motor_end"])):
                ok_m = t <= lim_t - 10.0
                therm_ok &= ok_m
                print(f"    {nm:<44} {t:6.1f} °C vs softening ~{lim_t:.0f} °C (10 K margin) {'OK' if ok_m else 'over limit'}")
        print(f"    limits: battery <= {D.T_BATT_MAX:.0f} °C, electronics <= {D.T_ELEC_MAX:.0f} °C -> "
              f"{'PASS' if therm_ok else 'FAIL'}")

    lap("3f thermal")
    print("\n[4] MASS & CENTRE OF GRAVITY (moving carriage)")
    M, (cx, cy, cz), moving = mass_cog(parts)
    by_group: dict[str, float] = {}
    for p in moving:
        by_group[p.group] = by_group.get(p.group, 0.0) + p.mass
    for g, m in sorted(by_group.items(), key=lambda kv: -kv[1]):
        print(f"    {g:<14} {m:8.1f} g")
    heavy = sorted(moving, key=lambda p: -p.mass)[:10]
    print("    Top-10 masses:")
    for p in heavy:
        c = p.cog
        print(f"      {p.name:<22} {p.mass:7.1f} g  @ ({c.X:+7.1f}, {c.Y:+7.1f}, {c.Z:+6.1f})")
    r = math.hypot(cx - D.COG_REF_XY[0], cy - D.COG_REF_XY[1])
    mass_ok = M <= D.MASS_BUDGET_G
    cog_ok = r <= D.COG_RADIUS_MAX
    print(f"    Composite carriage mass : {M:8.1f} g  (budget <= {D.MASS_BUDGET_G:.1f})  {'PASS' if mass_ok else 'FAIL'}")
    print(f"    Composite CoG (X,Y,Z)   : ({cx:+.2f}, {cy:+.2f}, {cz:+.2f}) mm")
    print(f"    Planar CoG radial offset: {r:8.2f} mm (<= {D.COG_RADIUS_MAX:.1f} from wheel-polygon centroid "
          f"{D.COG_REF_XY})  {'PASS' if cog_ok else 'FAIL'}")

    lap("4 mass")
    if export and not cfg.is_product:
        print(f"\n[5] EXPORT ({cfg.name})")
        for line in export_tier(cfg, parts):
            print(f"    {line}")
    elif export:
        print("\n[5] EXPORT")
        export_all(parts, product_tiers(all_parts))
        print(f"    Unified STEP : {STEP_OUT.relative_to(ROOT.parents[1]).as_posix()}  ({STEP_OUT.stat().st_size / 1e6:.2f} MB)")
        print(f"    Exploded STEP: exports/{STEP_EXPLODED.name}")
        print(f"    Per-part     : exports/step/*.step, exports/stl/*.stl ({n_mov} each)")
        print("    Tooling      : exports/tooling/*.stl (Phase-1 coupons + dowel drill jig)")
        print(f"    BOM          : exports/{BOM_CSV.name}, exports/{BOM_MD.name}  (budgetary cost ₹{BOM_COST[0]:,.0f})")
        if args.render:
            pngs = render_views()
            print(f"    Renders      : {len(pngs)} views -> exports/renders/" if pngs else "    Renders      : f3d not found")

    print("\n    GATE TIMINGS (s, cache hits/misses): " +
          "  ".join(f"{n} {t:.1f}" + (f" ({h}/{m})" if h or m else "") for n, t, h, m in laps))
    print(f"    {gate_cache.STORE.summary()}")
    for w in gate_cache.STORE.warnings:
        print(f"    cache warning: {w}")
    all_ok = (topo_ok and datum_ok and coll_ok and conn_ok and kin_ok and mfg_ok and seal_ok and therm_ok and asm_ok
              and mass_ok and cog_ok and mod_ok)
    print("\n" + bar)
    verdicts = {"topology": topo_ok, "datum": datum_ok, "collision": coll_ok, "connectivity": conn_ok,
                "modularity": mod_ok, "kinematic": kin_ok, "bed size": mfg_ok, "sealing": seal_ok,
                "assembly": asm_ok, "thermal": therm_ok, "mass": mass_ok, "CoG": cog_ok}
    if not all_ok:
        print(f" Failed gates: {', '.join(k for k, v in verdicts.items() if not v)}")
    print(f" RESULT [{cfg.name}]: {'ALL GATES PASSED' if all_ok else 'FAILED'}   "
          f"collisions={total_vol:.4f} mm^3 | mass={M:.1f} g | CoG r={r:.2f} mm   [{time.time() - t0:.1f}s]")
    print(bar)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
