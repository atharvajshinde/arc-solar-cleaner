"""
ARC — Assembly-feasibility gate (insertion paths + tool reach)
=========================================================================
The collision matrix only proves the FINAL pose is interference-free. This
module proves the parts can actually GET there, in a real build order:

  * insert  — a group of parts travels along a polyline of offsets (relative to
              its final pose) and is booleaned at 1 mm steps against everything
              already installed in that sequence.
  * tool    — a hex key (cylinder) is projected from a screw head / through an
              access port and booleaned against everything installed at that point.

Sequences cover every operation with blind access or ordering risk: the N20
drive pod, the 25GA roller pod, the avionics + thermal path, and the battery /
lid / sun-shield stack. Authored for the right side; mirrored for the left.
Not covered (simple, open access): wheel stacks, roller/beam/plate marriage.
The air-knife hanger screws get a hex-key reach check only (no insertion path).

A tier that leaves parts out (see kits.py) passes their names as `absent`: operations on those parts
are skipped. A part that is missing but not listed there still fails.
"""

from __future__ import annotations

import math

from build123d import Pos

from . import datums as D
from . import gate_cache, kits
from .primitives import cyl_x, cyl_z

STEP_MM = 1.0
# Compliant parts are checked in their FREE (uncompressed) state while others move;
# interference with them is only allowed over the final `allowance` mm of a path.
THERMAL_PAD_FREE = 1.5
COMPLIANT = {"thermal_pad": THERMAL_PAD_FREE - D.THERMAL_PAD_T}


def _free_state(name, shape):
    if name == "thermal_pad":
        from .primitives import box
        bb = shape.bounding_box()
        return box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z + COMPLIANT[name])
    return shape
KEY = {"M2.5_grub": 1.27, "M2.5": 1.5, "M3": 2.0, "M3_shcs": 2.5}   # hex-key across-flats

# Geometry needed for tool origins (kept in sync with the part modules)
from .bogie_endplate import (GA25_BULK_X0, GA25_CB_DEPTH, GA25_FACE_SCREW_DY, GA25_PORT_X, GA25_SCREW_ANG,
                             GA25_SCREW_R, N20_CS_END, N20_HUB_GRUB_X, N20_SCREW_DY, GA25_FLANGE_T, _pts)
from .armored_tray import (HS_BOLTS, HS_Y1, PCB_HOLES, SHIELD_SCREWS, PLAIN_LID_SCREWS, Z_LID_TOP, Z_PCB1,
                           Z_SHIELD1, Z_FLOOR_TOP, HANGER_HOLES)

HANGER_HEAD_H = 1.65          # M3 button head seated on the tray floor
HANGER_KEY_L = 60.0           # long enough to come out past the rim

WTY, WTZ, AY, AZ, XO = D.WHEEL_TOP_Y, D.WHEEL_TOP_Z, D.AXLE_Y, D.AXLE_Z, D.PLATE_X_OUT


def _key_x(x0, y, z, direction, length, d):
    return cyl_x(d, x0, x0 + direction * length, y, z)


def _key_z(x, y, z0, length, d):
    return cyl_z(d, z0, z0 + length, x, y)


def _key_y(x, y0, z, length, d):
    from .armored_tray import _cyl_y
    return _cyl_y(d, y0, y0 + length, x, z)


def sequences():
    """Returns [(title, base_names, steps)] where a step is
    ("insert", [names], [offset waypoints ending at (0,0,0)], label) or
    ("tool", shape_factory(sx), exclude_names, label, target_names): the targets are the screws or
    parts the key works on. sx = +1 right / -1 left."""
    seqs = []
    for sx, s in ((1, "R"), (-1, "L")):
        n = lambda k: f"{s}_{k}"
        seqs.append((f"{s} N20 drive pod", [n("endplate"), n("brg688_2RS")], [
            ("insert", [n("n20_drive_hub"), n("vwheel_body_front_drive"), n("dowel_2x12")], [(-sx * 15, 0, 0)],
             "hub + pinned wheel pushed through the 688 from inboard"),
            ("insert", [n("oil_seal_8x12x3"), n("n20_clamshell")], [(sx * 45, 0, 0)],
             "cap body (seal pre-pressed) slid over the journal"),
            ("insert", [n("n20_cap_gasket")], [(sx * 15, 0, 0)],
             "gasket onto the housing's rear face (before the motor: the encoder board can't pass its window)"),
            ("insert", [n("n20_motor")], [(sx * 40, 0, 0)], "N20 inserted from the OPEN REAR, shaft into hub"),
            ("tool", lambda sx=sx: _key_z(sx * N20_HUB_GRUB_X, -WTY, WTZ + D.HUB_JOURNAL_D / 2 + 0.1, 40, KEY["M2.5_grub"]),
             [], "hex key through the M4 port onto the hub grub", [n("n20_drive_hub")]),
            ("insert", [n("n20_port_plug_M4")], [(0, 0, 12)], "port sealing set screw"),
            ("insert", [n("n20_rear_cap"), n("n20_grommet")], [(sx * 15, 0, 0)], "rear cap over the encoder board"),
            ("insert", [n("n20_cap_M3x45")], [(sx * 46, 0, 0)], "aft M3x45 through cap into the plate"),
            ("insert", [n("n20_cap_fore_M3x45")], [(sx * 46, 0, 0)], "fore M3x45 through cap into the plate"),
            ("tool", lambda sx=sx: _key_x(sx * (N20_CS_END + 3.0), -WTY + N20_SCREW_DY, WTZ, sx, 60, KEY["M3_shcs"]),
             [n("n20_cap_M3x45")], "key on the aft cap screw", [n("n20_cap_M3x45")]),
            ("tool", lambda sx=sx: _key_x(sx * (N20_CS_END + 3.0), -WTY - N20_SCREW_DY, WTZ, sx, 60, KEY["M3_shcs"]),
             [n("n20_cap_fore_M3x45")], "key on the fore cap screw",
             [n("n20_cap_fore_M3x45")]),
        ]))
    # Rail wipers go onto (and come off) a finished corner: motor pod and wheels already fitted (bench)
    for sx, s in ((1, "R"), (-1, "L")):
        for end, sy in (("front", -1), ("rear", 1)):
            n = lambda k, s=s: f"{s}_{k}"
            corner = [n("endplate")]
            if end == "front":
                corner += [n(k) for k in ("brg688_2RS", "oil_seal_8x12x3", "n20_drive_hub", "vwheel_body_front_drive",
                                          "dowel_2x12", "n20_clamshell", "n20_motor", "n20_cap_gasket",
                                          "n20_rear_cap", "n20_grommet", "n20_cap_M3x45", "n20_cap_fore_M3x45",
                                          "n20_port_plug_M4")]
            else:
                corner += [n(k) for k in ("vwheel_body_rear", "brg_MR105_2RS_rear_0", "brg_MR105_2RS_rear_1",
                                          "spacer_rear", "bolt_rear_M5", "nut_rear_M5")]
            body = [n(f"rail_wiper_{end}")]
            if s == "L":                       # the switch is screwed under the shelf first
                body += [n(f"endstop_switch_{end}"), *(n(f"endstop_{end}_{k}_{i}") for k in ("M2x14", "nut_M2") for i in (0, 1))]
            pack, brush, fix = n(f"bristles_{end}"), n(f"brush_{end}_M3x12"), n(f"wiper_{end}_M3x8")
            ys = sy * D.BRUSH_SCREW_Y
            z_head = D.SW_Z1 + D.SW_SHELF_T + 1.65 + 0.02
            seqs.append((f"{s} {end} rail wiper", corner, [
                ("insert", body, [(-sx * 30, 0, 0)], "wiper slid onto the plate from inboard (pin + screw tip)"),
                ("insert", [pack], [(0, 0, -12)], "brush pack pushed up into its socket"),
                ("insert", [brush], [(0, 0, 16)], "brush screw down through shelf and holder into the pack"),
                ("tool", lambda sx=sx, ys=ys, z=z_head: _key_z(sx * D.BRUSH_SCREW_X, ys, z, 40, KEY["M3"]), [],
                 "key on the brush screw", [brush]),
                ("insert", [fix], [(sx * 20, 0, 0)], "wiper screw from outside the plate"),
                ("tool", lambda sx=sx, sy=sy: _key_x(sx * (XO + 1.65 + 0.02), sy * D.WIPER_FIX_Y, WTZ, sx, 60, KEY["M3"]),
                 [], "key on the wiper screw", [fix]),
            ]))
    # 25GA pod (right only): bench sub-assembly, then onto the plate
    face = [f"R_ga25_face_M3x6_{i}" for i in range(2)]
    seqs.append(("R 25GA bench sub-assembly", ["R_ga25_housing"], [
        ("insert", ["R_ga25_motor"], [(60, 0, 0)], "motor into the sleeve from the rear"),
        *[("insert", [f], [(-30, 0, 0)], f"face screw {i} through the Ø23.6 cavity") for i, f in enumerate(face)],
        *[("tool", lambda dy=dy: _key_x(GA25_BULK_X0 + GA25_CB_DEPTH - 1.65 - 0.02, AY + dy, AZ, -1, 50, KEY["M3"]), [],
           f"key reaches face screw {i} through the flange opening", [face[i]])
          for i, dy in enumerate((-GA25_FACE_SCREW_DY, GA25_FACE_SCREW_DY))],
        ("insert", ["R_ga25_coupler"], [(-14, 0, 0)], "coupler onto the motor shaft"),
    ]))
    pod = ["R_ga25_housing", "R_ga25_motor", "R_ga25_coupler", *face]
    seqs.append(("R 25GA onto the endplate", ["R_endplate", "axle_rod_EN31", "R_brg684_2RS", "R_beam_end_screw_M5"], [
        ("insert", pod, [(24, 0, 0)], "pod slid over the rod overhang (rod enters the coupler)"),
        *[("tool", lambda xp=xp: _key_z(xp, AY, AZ + D.COUPLER_D / 2 + 0.1, 40, KEY["M2.5_grub"]), [],
           f"key through port {i} onto coupler grub", ["R_ga25_coupler"]) for i, xp in enumerate(GA25_PORT_X)],
        *[("insert", [f"R_ga25_port_plug_M4_{i}"], [(0, 0, 10)], f"port plug {i}") for i in range(2)],
        *[("insert", [f"R_ga25_flange_M3x6_{i}"], [(10, 0, 0)], f"flange screw {i}") for i in range(3)],
        *[("tool", lambda y=y, z=z: _key_x(XO + GA25_FLANGE_T + 1.65 + 0.02, y, z, 1, 60, KEY["M3"]), [],
           f"60 mm key on flange screw {i}", [f"R_ga25_flange_M3x6_{i}"]) for i, (y, z) in enumerate(_pts(GA25_SCREW_R, GA25_SCREW_ANG))],
        ("insert", ["R_ga25_cap_gasket", "R_ga25_rear_cap", "R_ga25_grommet"], [(15, 0, 0)], "rear cap"),
    ]))
    # Avionics + thermal path: heatsink on the wall, bar slid back into the low window and screwed
    # from outside, pad laid on the bar, then the carrier lowered onto the isolators (pad compresses).
    pcb_screws = [f"pcb_M3x8_{i}" for i in range(len(PCB_HOLES))]
    isolators = [f"tpu_isolator_{i}" for i in range(len(PCB_HOLES))]
    seqs.append(("Avionics + thermal path", ["tray", *isolators], [
        ("insert", ["heatsink_gasket"], [(0, 10, 0)], "frame gasket onto the rear wall"),
        ("insert", ["heatsink_Al"], [(0, 12, 0)], "heatsink onto the gasket"),
        *[("insert", [f"hs_captive_nut_M3_{i}"], [(0, -8, 0)], f"nut {i} pressed into its hex pocket") for i in range(4)],
        *[("insert", [f"hs_bolt_M3x10_{i}"], [(0, 12, 0)], f"heatsink bolt {i}") for i in range(4)],
        *[("tool", lambda x=x, z=z: _key_y(x, HS_Y1 + 1.65 + 0.02, z, 40, KEY["M3"]), [], f"key on heatsink bolt {i}",
           [f"hs_bolt_M3x10_{i}"])
          for i, (x, z) in enumerate(HS_BOLTS)],
        ("insert", ["thermal_bridge_Al"], [(0, -5, 40), (0, -5, 0), (0, 0, 0)],
         "bar lowered in front of the window, then slid back into it"),
        *[("insert", [f"bar_M3x10_{i}"], [(0, 12, 0)], f"bar screw {i} from outside") for i in range(2)],
        ("insert", ["thermal_pad"], [(0, 0, 30)], "pad laid on the bar"),
        ("insert", ["pcb_ARC_carrier_v5", "lora_radio_RAK3172"], [(0, 0, 35)], "carrier lowered onto the isolators, squeezing the pad"),
        *[("insert", [p], [(0, 0, 10)], f"PCB screw {i}") for i, p in enumerate(pcb_screws)],
        *[("tool", lambda x=x, y=y: _key_z(x, y, Z_PCB1 + 3.0 + 0.02, 40, KEY["M3_shcs"]), [], f"key on PCB screw {i}", [pcb_screws[i]])
          for i, (x, y) in enumerate(PCB_HOLES)],
    ]))
    # Battery / lid / shield stack
    lid_screws = [f"lid_M3x6_{i:02d}" for i in range(len(PLAIN_LID_SCREWS))]
    sh_screws = [f"shield_M3x16_{i}" for i in range(len(SHIELD_SCREWS))]
    base_screws = [f"lid_M3x6_{len(PLAIN_LID_SCREWS) + i}" for i in range(len(SHIELD_SCREWS))]
    seqs.append(("Battery, lid and sun shield", ["tray", "pcb_ARC_carrier_v5", "lora_radio_RAK3172", "thermal_bridge_Al", "thermal_pad",
                                                "heatsink_Al", *pcb_screws, *isolators], [
        ("insert", ["battery_3S1P"], [(0, 0, 35)], "pack lowered between the cleats"),
        ("insert", ["battery_retainer"], [(0, 0, 25)], "hold-down bridge"),
        *[("insert", [f"retainer_M3x20_{i}"], [(0, 0, 22)], f"retainer screw {i}") for i in range(2)],
        *[("tool", lambda y=y: _key_z(D.RETAINER_X, y, Z_FLOOR_TOP + D.BATT_H + D.RETAINER_T + 1.65 + 0.02, 40, KEY["M3"]),
           [], f"key on retainer screw {i}", [f"retainer_M3x20_{i}"]) for i, y in enumerate(D.RETAINER_BOSS_Y)],
        ("insert", ["silicone_cord"], [(0, 0, 10)], "cord pressed into the groove"),
        ("insert", ["lid_ASA", "lora_antenna_fpc"], [(0, 0, 25)], "lid (antenna stuck under it, pigtail on the U.FL): tongue into the groove"),
        *[("insert", [p], [(0, 0, 10)], f"lid screw {p[-2:]}") for p in lid_screws],
        *[("insert", [p], [(0, 0, 10)], f"short lid screw {p[-2:]} (no sun shield)") for p in base_screws],
        ("insert", ["sun_shield_ASA"], [(0, 0, 25)], "sun shield onto its posts"),
        *[("insert", [p], [(0, 0, 20)], f"shield screw {p[-1]}") for p in sh_screws],
        *[("tool", lambda x=x, y=y: _key_z(x, y, Z_SHIELD1 - 1.8 + 1.65 + 0.02, 40, KEY["M3"]), [],
           f"key on shield screw {i}", [f"shield_M3x16_{i}"]) for i, (x, y) in enumerate(SHIELD_SCREWS)],
    ]))
    # Air-knife kit fitted to a finished tray: the hanger screws sit inside, beside the board's rear edge
    hangers = [f"{'L' if x < 0 else 'R'}_hanger_M3x8" for x, _ in HANGER_HOLES]
    seqs.append(("Air-knife hanger screws", ["tray", "pcb_ARC_carrier_v5", "lora_radio_RAK3172",
                                             "thermal_bridge_Al", "thermal_pad", "heatsink_Al", "battery_3S1P", "battery_retainer", "air_knife_cowl",
                                             *pcb_screws, *isolators, *hangers], [
        *[("tool", lambda x=x, y=y: _key_z(x, y, Z_FLOOR_TOP + HANGER_HEAD_H + 0.02, HANGER_KEY_L, KEY["M3"]),
           [h], f"key on hanger screw {h[0]} with the board fitted", [h])
          for h, (x, y) in zip(hangers, HANGER_HOLES)],
    ]))
    seqs += proto_sequences()
    return seqs


def proto_sequences():
    """Proto tier: perfboard (modules soldered on the bench) onto the box bosses, battery, strap, cover."""
    from . import proto_tier as PT
    perf = [f"proto_perf_M3x8_{i}" for i in range(len(PT.PERF_HOLES))]
    mods = ["proto_esp32_devkit", "proto_drv8833_drive", "proto_drv8833_roller", "proto_ina219", "proto_buck_mini360"]
    cover = [f"proto_cover_M3x8_{i}" for i in range(len(PT.COVER_SCREWS))]
    straps = [f"proto_strap_M3x10_{i}" for i in range(len(PT.STRAP_BOSS_Y))]
    return [("Proto box: electronics, battery and cover", ["proto_box"], [
        ("insert", ["proto_charge_socket"], [(0, -30, 0)], "charge socket through the front wall from outside"),
        ("insert", ["proto_charge_socket_nut"], [(0, 30, 0)], "socket nut run onto the thread from inside"),
        ("insert", ["proto_perfboard", *mods], [(0, 0, 40)], "perfboard with its soldered modules lowered onto the bosses"),
        *[("insert", [p], [(0, 0, 12)], f"perfboard screw {i}") for i, p in enumerate(perf)],
        *[("tool", lambda x=x, y=y: _key_z(x, y, PT.Z_PERF1 + 1.65 + 0.02, 40, KEY["M3"]), [], f"key on perfboard screw {i}",
           [perf[i]]) for i, (x, y) in enumerate(PT.PERF_HOLES)],
        ("insert", ["proto_2s_holder", "proto_18650_0", "proto_18650_1"], [(0, 0, 40)], "holder with its cells between the cleats"),
        ("insert", ["proto_batt_strap"], [(0, 0, 20)], "strap over the cells"),
        *[("insert", [p], [(0, 0, 14)], f"strap screw {i}") for i, p in enumerate(straps)],
        *[("tool", lambda y=y: _key_z(PT.STRAP_X, y, PT.CELL_TOP + D.PROTO_STRAP_T + 1.65 + 0.02, 40, KEY["M3"]), [],
           f"key on strap screw {i}", [straps[i]]) for i, y in enumerate(PT.STRAP_BOSS_Y)],
        ("insert", ["proto_cover"], [(0, 0, 25)], "cover: lip inside the walls"),
        *[("insert", [p], [(0, 0, 10)], f"cover screw {i}") for i, p in enumerate(cover)],
        *[("tool", lambda x=x, y=y: _key_z(x, y, PT.Z_COVER1 + 1.65 + 0.02, 40, KEY["M3"]), [], f"key on cover screw {i}",
           [cover[i]]) for i, (x, y) in enumerate(PT.COVER_SCREWS)],
    ])]


def _bb_overlap(a, b, pad=0.01):
    return not (a.max.X < b.min.X - pad or b.max.X < a.min.X - pad or a.max.Y < b.min.Y - pad or
                b.max.Y < a.min.Y - pad or a.max.Z < b.min.Z - pad or b.max.Z < a.min.Z - pad)


def _hits(shape, others, remaining=None, key=None):
    bb = shape.bounding_box()
    worst = (0.0, None)
    for name, o, obb in others:
        if remaining is not None and name in COMPLIANT and remaining <= COMPLIANT[name] + 1e-6:
            continue                              # final squeeze of a compliant part is intended
        if not _bb_overlap(bb, obb):
            continue
        v = gate_cache.common_volume(shape, o, a_key=key)
        if v > worst[0]:
            worst = (v, name)
    return worst


def _samples(waypoints):
    pts = [tuple(w) for w in waypoints]
    if pts[-1] != (0, 0, 0):
        pts.append((0, 0, 0))
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        L = math.dist(a, b)
        n = max(1, int(math.ceil(L / STEP_MM)))
        for k in range(n):                       # excludes the final pose (covered by the collision matrix)
            t = k / n
            out.append(tuple(a[i] + (b[i] - a[i]) * t for i in range(3)))
    # remaining path length to the final pose for each sample
    seg = [math.dist(a, b) for a, b in zip(pts[:-1], pts[1:])]
    res, total = [], sum(seg)
    walked = 0.0
    for a, b, L in zip(pts[:-1], pts[1:], seg):
        n = max(1, int(math.ceil(L / STEP_MM)))
        for k in range(n):
            res.append(total - walked - L * k / n)
        walked += L
    return list(zip(out, res))


def _proto_names() -> set[str]:
    """Every part name the proto sequences use (absent from every tier but proto)."""
    out = set()
    for _t, base, steps in proto_sequences():
        out.update(n for n in base if kits.is_proto_part(n))
        for st in steps:
            out.update(n for n in (st[1] if st[0] == "insert" else st[4]) if kits.is_proto_part(n))
    return out


def run(parts, absent=None, skipped: list | None = None):
    """Returns list of (sequence, step label, ok, detail). Operations whose parts are all in `absent`
    (not fitted in this tier) are skipped and, if `skipped` is given, listed there. `absent` defaults
    to the product's: only the base-only parts."""
    if absent is None:
        absent = {n for b in kits.BASE_ONLY for n in b.names} | {p.name for p in parts if kits.is_proto_part(p.name)}
        absent |= _proto_names()
    P = {p.name: p for p in parts if p.name not in absent}
    results = []
    for title, base, steps in sequences():
        def entry(nm):
            sh = _free_state(nm, P[nm].shape)
            return (nm, sh, gate_cache.bbox(sh))
        installed = [entry(nm) for nm in base if nm in P]
        for step in steps:
            kind, label = step[0], step[3]
            targets = step[1] if kind == "insert" else step[4]
            names = [nm for nm in targets if nm not in absent]
            if not names:
                if skipped is not None:
                    skipped.append((title, label))
                continue
            missing = [nm for nm in names if nm not in P]
            if missing:
                results.append((title, label, False, f"missing parts {missing}"))
                continue
            if kind == "insert":
                wps = step[2]
                worst = (0.0, None, None)
                for off, remaining in _samples(wps):
                    for nm in names:
                        base = _free_state(nm, P[nm].shape)
                        v, who = _hits(Pos(*off) * base, installed, remaining,
                                       key=gate_cache.tag(base, f"pos{tuple(off)!r}"))
                        if v > worst[0]:
                            worst = (v, who, f"{nm} at offset {tuple(round(c, 1) for c in off)}")
                ok = worst[0] <= D.COLLISION_TOL_MM3
                results.append((title, label, ok, "clear path" if ok else f"{worst[2]} hits {worst[1]} ({worst[0]:.2f} mm³)"))
                installed += [entry(nm) for nm in names]
            else:
                _, factory, exclude = step[:3]
                v, who = _hits(factory(), [i for i in installed if i[0] not in exclude])
                ok = v <= D.COLLISION_TOL_MM3
                results.append((title, label, ok, "key reaches" if ok else f"key blocked by {who} ({v:.2f} mm³)"))
    return results
