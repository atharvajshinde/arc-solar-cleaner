"""Regression gates for the clean-sheet digital twin (hardware/cad)."""

from __future__ import annotations

import math

import pytest
from build123d import Pos

from hardware.cad.src import datums as D
from hardware.cad.src import master_assembly as M
from hardware.cad.src.primitives import Part, cyl_x


@pytest.fixture(scope="module")
def parts():
    return M.build_all()


def test_topology(parts):
    assert M.topology_gate(parts)


def test_datums(parts):
    failed = [r for r in M.datum_gate(parts) if not r[3]]
    assert not failed, failed


def test_zero_collisions(parts):
    _, _, hits = M.collision_matrix(parts)
    assert not hits, hits


def test_no_floating_parts(parts):
    _, _, floating = M.connectivity_gate(parts)
    assert not floating, floating


def test_mass_and_cog(parts):
    mass, (cx, cy, _), _ = M.mass_cog(parts)
    assert mass <= D.MASS_BUDGET_G
    assert math.hypot(cx - D.COG_REF_XY[0], cy - D.COG_REF_XY[1]) <= D.COG_RADIUS_MAX


def test_axle_bilateral_symmetry(parts):
    rod = next(p for p in parts if p.name == "axle_rod_EN31").shape.bounding_box()
    assert rod.min.X == pytest.approx(-195.0) and rod.max.X == pytest.approx(195.0)


# ---- negative controls: the detectors must actually detect -----------------
def test_collision_detector_catches_oversize_rod(parts):
    real = [p for p in parts if p.name != "axle_rod_EN31"]
    bad = Part("CTRL_rod", cyl_x(4.10, -D.ROD_X, D.ROD_X, D.AXLE_Y, D.AXLE_Z))
    _, _, hits = M.collision_matrix(real + [bad])
    clashed = {a for a, b, _ in hits} | {b for a, b, _ in hits}
    assert {"R_brg684_2RS", "L_brg684_2RS", "R_end_plug", "L_end_plug", "R_ga25_coupler"} <= clashed


def test_connectivity_detects_displaced_screw(parts):
    moved = [Part(p.name, Pos(0, 0, 30.0) * p.shape) if p.name == "lid_M3x6_00" else p for p in parts]
    _, _, floating = M.connectivity_gate(moved)
    assert floating == ["lid_M3x6_00"]


def test_eccentric_sweep_clear(parts):
    _, (vol, *_rest) = M.eccentric_sweep(parts)
    assert vol <= D.COLLISION_TOL_MM3


def test_all_fdm_parts_fit_bed(parts):
    rows = M.manufacturability_gate(parts)
    assert rows and all(ok for _, _, ok in rows), [r for r in rows if not r[2]]


def test_sweep_detects_blocker_inside_cam_envelope(parts):
    # 0.44 mm under the bottom wheel: clear at 0°, hit once the cam throws it down 0.79 mm
    from hardware.cad.src.primitives import box
    z_bot = D.WHEEL_BOT_Z - D.VWHEEL_OD / 2
    blocker = Part("CTRL_blocker", box(D.WHEEL_X_IN, D.WHEEL_X_OUT, -3, 3, z_bot - 1.5, z_bot - 0.44))
    _, hits = M.collision_matrix(parts + [blocker])[1:]
    assert not any("CTRL_blocker" in (a, b) for a, b, _ in hits)
    _, (vol, a, b, _ang) = M.eccentric_sweep(parts + [blocker])
    assert vol > 0 and "CTRL_blocker" in (a, b)


def test_bed_gate_rejects_oversize_print(parts):
    from hardware.cad.src.primitives import box
    big = Part("CTRL_wide_cowl", box(-131.6, 131.6, 0, 60, 0, 40), density=D.RHO_PETG)  # old 263 mm cowl
    rows = M.manufacturability_gate([big])
    assert rows == [(rows[0][0], rows[0][1], False)]


def test_bom_families(parts, tmp_path, monkeypatch):
    monkeypatch.setattr(M, "BOM_CSV", tmp_path / "bom.csv")
    monkeypatch.setattr(M, "BOM_MD", tmp_path / "bom.md")
    M.export_bom(parts)
    text = (tmp_path / "bom.csv").read_text(encoding="utf-8")
    assert "blower_5015_housing,air_knife,1," in text and "pcb_ARC_carrier_v5,core,1," in text
    assert "lid_M3x6,core,10," in text and "lora_radio_RAK3172,radio,1," in text and "lora_antenna_fpc,radio,1," in text
    assert "shield_M3x16,sun_shield,6," in text and "EN31" in text and ",?" not in text   # every line priced
    assert "rail_wiper_front,core,1," in text and "rail_wiper_front,wipers,1," in text  # L carries the switch
    md = (tmp_path / "bom.md").read_text(encoding="utf-8")
    assert "## Summary by kit" in md and "Upgrade kit: Sun shield" in md and "**First robot:**" in md
    assert md.count("| **Total** |") == 1                                     # website + wiki parse this row


# ---- desert hardening -------------------------------------------------------
def test_every_penetration_sealed(parts):
    rows = M.sealing_gate(parts)
    assert rows and all(ok for *_x, ok in rows), [r for r in rows if not r[2]]


def test_sealing_gate_detects_missing_grommet(parts):
    rows = M.sealing_gate([p for p in parts if p.name != "R_wall_grommet"])
    assert [r[1] for r in rows if not r[2]] == ["R_wall_grommet"]


def test_desert_thermal_v3_within_limits_and_baseline_fails():
    from hardware.cad.src.desert_thermal import evaluate
    rows, motor = evaluate()
    assert not rows[0]["batt_ok"]                       # v2 smoked lid cooks the pack
    assert rows[-1]["batt_ok"] and rows[-1]["elec_ok"] and motor["ok"]


def test_drive_wheel_torque_path(parts):
    """v3 fix: driven wheel has no bearings of its own and is pinned to the hub;
    the hub runs in a 688 seated in the plate."""
    P = {p.name: p for p in parts}
    for s in "LR":
        assert f"{s}_brg688_2RS" in P and f"{s}_dowel_2x12" in P
        assert not any(n.startswith(f"{s}_brg_MR105_2RS_front") for n in P)
        hub, pin = P[f"{s}_n20_drive_hub"].shape, P[f"{s}_dowel_2x12"].shape
        wheel = P[f"{s}_vwheel_body_front_drive"].shape
        assert pin.distance_to(hub) < 0.05 and pin.distance_to(wheel) < 0.05
        assert hub.distance_to(P[f"{s}_brg688_2RS"].shape) < 0.05


def test_materials_desert_rated(parts):
    """No PETG (HDT ~70 °C) on a 75 °C panel; lid/shield/cowl are UV-stable ASA."""
    assert not any(p.density == D.RHO_PETG for p in parts)
    P = {p.name: p for p in parts}
    for n in ("lid_ASA", "sun_shield_ASA", "air_knife_cowl"):
        assert P[n].density == D.RHO_ASA


# ---- assembly feasibility (insertion paths + tool reach) ---------------------
def test_assembly_sequences_feasible(parts):
    rows = assembly_sequence_run(parts)
    assert rows and all(ok for *_x, ok, _d in rows), [r for r in rows if not r[2]]


def assembly_sequence_run(parts):
    from hardware.cad.src import assembly_sequence
    return assembly_sequence.run(parts)


def _swap(parts, name, new_shape):
    return [Part(p.name, new_shape, density=p.density, mass_g=p.mass_g) if p.name == name else p for p in parts]


def test_gate_catches_closed_n20_cap(parts):
    """v3.0 bug: one-piece cap with a rear wall -> the N20 cannot go in."""
    from hardware.cad.src.bogie_endplate import N20_BODY_END, N20_CAP_D
    from hardware.cad.src.primitives import cyl_x
    P = {p.name: p for p in parts}
    wall = cyl_x(N20_CAP_D, N20_BODY_END - 0.3, N20_BODY_END, -D.WHEEL_TOP_Y, D.WHEEL_TOP_Z)
    rows = assembly_sequence_run(_swap(parts, "R_n20_clamshell", P["R_n20_clamshell"].shape + wall))
    blocked = [r for r in rows if not r[2]]
    assert any("N20 inserted" in r[1] for r in blocked)


def test_gate_catches_missing_grub_port(parts):
    from hardware.cad.src.bogie_endplate import N20_HUB_GRUB_X, PORT_D
    from hardware.cad.src.primitives import cyl_z
    P = {p.name: p for p in parts}
    plug = cyl_z(PORT_D, D.WHEEL_TOP_Z + 4.6, D.WHEEL_TOP_Z + 13.0, N20_HUB_GRUB_X, -D.WHEEL_TOP_Y)
    rows = assembly_sequence_run(_swap(parts, "R_n20_clamshell", P["R_n20_clamshell"].shape + plug))
    assert any("hub grub" in r[1] for r in rows if not r[2])


def test_gate_catches_bar_dropped_straight_in(parts, monkeypatch):
    """Lowering the thermal bar straight down (no slide into the window) must hit the rear wall."""
    from hardware.cad.src import assembly_sequence as A
    orig = A.sequences

    def straight():
        out = []
        for title, base, steps in orig():
            steps = [(s[0], s[1], [(0, 0, 40)], s[3]) if s[0] == "insert" and "slid back" in s[3] else s
                     for s in steps]
            out.append((title, base, steps))
        return out
    monkeypatch.setattr(A, "sequences", straight)
    rows = A.run(parts)
    assert any("slid back" in r[1] and "tray" in r[3] for r in rows if not r[2])


def test_carrier_pcb_matches_kicad_outline(parts):
    """The CAD board is the real v5 outline (95 x 56 + the 37 x 22.5 radio tab) and every M3 hole sits on its isolator."""
    P = {p.name: p for p in parts}
    bb = P["pcb_ARC_carrier_v5"].shape.bounding_box()
    from hardware.cad.src.carrier_pcb import holes_tray, k2t
    from hardware.cad.src import datums as D
    assert len(holes_tray()) == 7
    for i, (x, y) in enumerate(holes_tray()):
        ib = P[f"tpu_isolator_{i}"].shape.bounding_box()
        assert abs(ib.center().X - x) < 1e-6 and abs(ib.center().Y - y) < 1e-6
        sb = P[f"pcb_M3x8_{i}"].shape.bounding_box()
        assert abs(sb.center().X - x) < 1e-6 and abs(sb.center().Y - y) < 1e-6
    assert (D.PCB_KX1 - D.PCB_KX0, D.PCB_KY1 - D.PCB_KY0) == (95.0, 56.0)
    tx0, ty0, tx1, ty1 = D.PCB_TAB_K
    assert (tx1 - tx0, ty1 - ty0) == (37.0, 22.5) and ty1 == D.PCB_KY0
    # tray X spans the main board plus the tab; tray Y the 95 mm length
    assert bb.size.X >= (D.PCB_KY1 - ty0) - 0.01 and bb.size.Y >= 95.0
    # the tab stops short of the right M5 clamp pad (tray Y = PCB_OY - kx)
    assert (D.PCB_OY - tx1) - (D.BEAM_Y + D.CLAMP_PAD_D / 2) >= 2.0
    # the U.FL sits on the tab, between the two lid ribs (tray Y -20 / 30)
    ux, uy = k2t(*D.PCB_UFL_K)
    assert tx0 < D.PCB_UFL_K[0] < tx1 and ty0 < D.PCB_UFL_K[1] < ty1 and -20.0 + 5 < uy < 30.0 - 5


# ---- v4 bi-directional chevron flail + de-duster comb -----------------------
def test_chevron_herringbone_geometry(parts):
    """Rigid crest inside the Ø52.6 free loft and 1.1 mm off the glass, opposite hands, zero net axial thrust."""
    from hardware.cad.src.roller_assembly import verify_chevron
    P = {p.name: p for p in parts}
    assert "sleeve_microfiber" not in P
    rep = verify_chevron(P["L_chevron_flail_collar"].shape, P["R_chevron_flail_collar"].shape,
                         P["crossbeam_2020"].shape)
    assert rep["L_helix_deg"] == pytest.approx(+30.0, abs=0.05)
    assert rep["R_helix_deg"] == pytest.approx(-30.0, abs=0.05)
    assert rep["net_axial_thrust_coeff"] == pytest.approx(0.0, abs=1e-3)
    assert rep["crest_to_beam_mm"] > rep["freeloft_to_beam_mm"] > 0.0
    assert rep["crest_to_glass_mm"] >= 1.0                          # v5: was 0.3 (8.7 % of builds touched)
    for t in "LR":
        assert P[f"{t}_chevron_flail_collar"].density == D.RHO_TPU
        assert max(P[f"{t}_chevron_flail_collar"].shape.bounding_box().size) <= D.CHEVRON_HALF_L + D.CHEVRON_KEY_L + 1e-6


def test_chevron_gate_rejects_same_hand_halves(parts):
    """Negative control: two right-hand halves (a plain spiral) must fail the zero-thrust check."""
    from hardware.cad.src.roller_assembly import chevron_collar_right, verify_chevron
    r = chevron_collar_right()
    same_hand_left = Pos(-D.CHEVRON_HALF_L, 0, 0) * r
    with pytest.raises(AssertionError):
        verify_chevron(same_hand_left, r)


def test_chevron_key_rejects_misclocked_collar(parts):
    """Rotating the left collar one blade pitch (60°) keeps blades aligned but the key must clash."""
    from build123d import Axis
    P = {p.name: p for p in parts}
    left = P["L_chevron_flail_collar"].shape.rotate(Axis((0, D.AXLE_Y, D.AXLE_Z), (1, 0, 0)), 60.0)
    clash = left & P["R_chevron_flail_collar"].shape
    assert sum(s.volume for s in clash.solids()) > 1.0


def test_comb_combs_pile_but_misses_rigid_crest(parts):
    P = {p.name: p for p in parts}
    crest = cyl_x(D.CHEVRON_TIP_D, -D.DRUM_LEN / 2, D.DRUM_LEN / 2, D.AXLE_Y, D.AXLE_Z)
    loft = cyl_x(D.SLEEVE_FREE_D, -D.DRUM_LEN / 2, D.DRUM_LEN / 2, D.AXLE_Y, D.AXLE_Z)
    for t in "LR":
        comb = P[f"{t}_comb_rake"].shape
        assert comb.distance_to(crest) >= 0.5                       # never hits a blade
        assert sum(s.volume for s in (comb & loft).solids()) > 0.0  # does reach into the pile
        assert comb.distance_to(P["tray"].shape) <= 0.05 and comb.distance_to(P["air_knife_cowl"].shape) <= 0.05
        assert P[f"{t}_comb_rake"].density == D.RHO_TPU


def test_wheel_seat_check_detects_flat_tangent_spacing(parts):
    # The pre-V-slot layout put the bottom wheel 3.2 mm lower (tip tangent to a flat rail face):
    # with the real groove that wheel floats, and the seating gap must flag it.
    from build123d import Pos
    P = {p.name: p for p in parts}
    rail = P["ENV_R_rail_2020"].shape
    seated = P["R_vwheel_body_bottom"].shape
    assert abs(seated.distance_to(rail) - D.VWHEEL_SEAT_CLR) <= 0.005
    floating = Pos(0, 0, -3.2) * seated
    assert floating.distance_to(rail) - D.VWHEEL_SEAT_CLR > 1.0


# ---- v5: serviceability fixes -------------------------------------------------
def _overlap(a, b) -> float:
    """Shared volume of two shapes (an empty intersection comes back as None)."""
    c = a & b
    return sum(x.volume for x in c.solids()) if c is not None else 0.0


def _backing(phi, x0, length, dr=0.0):
    """The pile strip's flexible backing, following a crest slot (dr pushes it outward)."""
    from hardware.cad.src.roller_assembly import R_HUB, _twisted
    w, t = D.STRIP_BACKING_W / 2, D.STRIP_BACKING_T
    r0 = R_HUB + 0.1 + dr
    return _twisted([(r0, -w), (r0 + t, -w), (r0 + t, w), (r0, w)], phi, x0, length)


def test_strip_slides_in_and_is_held(parts):
    """Each crest has a T-slot: the backing fits it end to end, can't lift out, and stops at the centre end."""
    P = {p.name: p for p in parts}
    right = P["R_chevron_flail_collar"].shape
    L = D.CHEVRON_HALF_L
    for i in range(D.CHEVRON_STARTS):
        phi = D.CHEVRON_PHASE_DEG + i * 360.0 / D.CHEVRON_STARTS
        strip = _backing(phi, D.SLOT_STOP + 0.2, L - D.SLOT_STOP + 8.0)       # pokes 8 mm out of the open end
        assert _overlap(strip, right) <= D.COLLISION_TOL_MM3, f"slot {i} blocked"
    phi = D.CHEVRON_PHASE_DEG
    lifted = _backing(phi, 40.0, 20.0, dr=D.SLOT_H)                         # pulled radially: the roof holds it
    assert _overlap(lifted, right) > 1.0
    too_far = _backing(phi, 0.5, 10.0)                                       # past the closed end
    assert _overlap(too_far, right) > 1.0


def test_endstop_rollers_lead_and_gate_catches_a_blocker(parts):
    P = {p.name: p for p in parts}
    for end, sy in (("front", -1), ("rear", 1)):
        assert M.endstop_lead(parts, P[f"L_endstop_switch_{end}"], sy) >= M.ENDSTOP_LEAD_MIN
    from hardware.cad.src.primitives import box
    y_tip = P["L_endstop_switch_front"].shape.bounding_box().min.Y
    blocker = Part("CTRL_bumper", box(-D.RAIL_X - 5, -D.RAIL_X + 5, y_tip - 2.0, y_tip + 5.0, -10.0, -5.0))
    assert M.endstop_lead(parts + [blocker], P["L_endstop_switch_front"], -1) < M.ENDSTOP_LEAD_MIN


def test_eccentric_turned_and_locked_from_outside(parts):
    """v5: socket and lock nut are outboard of the plate; nothing to hold under the rail."""
    P = {p.name: p for p in parts}
    for s, sx in (("R", 1), ("L", -1)):
        assert f"{s}_bolt_bottom_M5" not in P and f"{s}_nut_bottom_M5" not in P
        ecc, nut = P[f"{s}_eccentric"].shape.bounding_box(), P[f"{s}_ecc_locknut_M6"].shape.bounding_box()
        outer = ecc.max.X if sx > 0 else -ecc.min.X
        assert outer > D.PLATE_X_OUT + 4.0
        assert (nut.min.X if sx > 0 else -nut.max.X) >= D.PLATE_X_OUT - 1e-6
    rail = P["ENV_R_rail_2020"].shape
    assert P["R_eccentric"].shape.distance_to(rail) >= 1.0            # v3 hex was 0.6 mm under the rail


def test_n20_cap_fits_the_encoder_and_catches_a_bigger_board(parts):
    from hardware.cad.src import bogie_endplate as B
    from hardware.cad.src.primitives import box
    P = {p.name: p for p in parts}
    cap = P["R_n20_rear_cap"].shape
    assert _overlap(P["R_n20_motor"].shape, cap) <= D.COLLISION_TOL_MM3
    y, z = -D.WHEEL_TOP_Y, D.WHEEL_TOP_Z
    big = box(B.N20_ENC_X0, B.N20_ENC_X1, y - 7.5, y + 7.5, z - 5.0, z + 15.0)   # 15 x 20 board: too big
    assert _overlap(big, cap) > 1.0


def test_heatsink_nuts_are_captive(parts):
    P = {p.name: p for p in parts}
    for i in range(4):
        assert P[f"hs_captive_nut_M3_{i}"].shape.distance_to(P["tray"].shape) <= 0.05


def test_filter_drawer_slides_out_sideways(parts):
    """The drawer + pad come out along -X with nothing in the way (no tools, 2 parts)."""
    from build123d import Pos
    from hardware.cad.src.air_knife_cowl import FIL_PULL
    P = {p.name: p for p in parts}
    moving = ("filter_drawer", "filter_media")
    others = [p for p in parts if p.moving and p.name not in moving]
    for nm in moving:
        for k in range(2, int(FIL_PULL) + 1, 2):
            sh = Pos(-k, 0, 0) * P[nm].shape
            bb = sh.bounding_box()
            for o in others:
                ob = o.shape.bounding_box()
                if bb.max.X < ob.min.X or ob.max.X < bb.min.X or bb.max.Y < ob.min.Y or ob.max.Y < bb.min.Y \
                        or bb.max.Z < ob.min.Z or ob.max.Z < bb.min.Z:
                    continue
                assert _overlap(sh, o.shape) <= 0.05, f"{nm} hits {o.name} at {k} mm"


# ---- v5.1: kits bolt on and off (C1, C2, C4, C5) ------------------------------
def test_front_cap_screw_threads_into_the_plate_not_the_wiper(parts):
    """C1: the motor pod and the front wiper no longer depend on each other."""
    P = {p.name: p for p in parts}
    for s in "LR":
        screw = P[f"{s}_n20_cap_fore_M3x45"].shape
        assert screw.distance_to(P[f"{s}_endplate"].shape) <= 0.06                 # tapped hole
        assert screw.distance_to(P[f"{s}_rail_wiper_front"].shape) >= 0.2          # blind clearance over its tip
        for end in ("front", "rear"):                                               # each wiper: its own screw
            fix, body = P[f"{s}_wiper_{end}_M3x8"].shape, P[f"{s}_rail_wiper_{end}"].shape
            assert fix.distance_to(body) <= 0.06 and _overlap(fix, body) <= D.COLLISION_TOL_MM3
            assert fix.distance_to(P[f"{s}_n20_clamshell"].shape) >= 1.0


def test_wiper_is_one_design_for_all_four_corners(parts):
    P = {p.name: p for p in parts}
    vols = [P[f"{s}_rail_wiper_{e}"].volume for s in "LR" for e in ("front", "rear")]
    assert max(vols) - min(vols) < 0.01


def test_each_brush_pack_is_held_by_its_screw(parts):
    P = {p.name: p for p in parts}
    for s in "LR":
        for end in ("front", "rear"):
            screw, pack = P[f"{s}_brush_{end}_M3x12"].shape, P[f"{s}_bristles_{end}"].shape
            assert screw.distance_to(pack) <= 0.06 and screw.bounding_box().min.Z <= D.RAIL_TOP_Z + 2.5
            assert screw.bounding_box().min.Z >= D.RAIL_TOP_Z + 1.0                 # never reaches the rail


def test_charge_jack_fits_an_11mm_hole(parts):
    assert D.JACK_HOLE_D == 11.0 and D.JACK_THREAD_D < D.JACK_HOLE_D


def test_radio_is_its_own_part(parts):
    P = {p.name: p for p in parts}
    radio, pcb = P["lora_radio_RAK3172"], P["pcb_ARC_carrier_v5"]
    assert radio.mass + pcb.mass == pytest.approx(47.0)
    assert radio.shape.distance_to(pcb.shape) <= 0.01
    assert _overlap(radio.shape, pcb.shape) <= D.COLLISION_TOL_MM3


def test_tray_clamp_has_a_washer_and_does_not_bottom_out(parts):
    """v5.2: an M5 flat washer under each clamp screw; the 12 mm screw stops above the T-slot floor and still passes
    through the whole T-nut (without the washer it reached the floor before it clamped)."""
    P = {p.name: p for p in parts}
    floor_z = D.BEAM_Z + D.BEAM_W / 2 - D.BEAM_SLOT_DEPTH             # T-slot cavity floor
    for s in "LR":
        screw = P[f"{s}_clamp_M5_SHCS"].shape.bounding_box()
        nut = P[f"{s}_tnut_M5"].shape.bounding_box()
        washer = P[f"{s}_clamp_washer_M5"].shape.bounding_box()
        assert screw.min.Z > floor_z + 0.5 and screw.min.Z < nut.min.Z
        assert abs(screw.size.Z - (D.CLAMP_SCREW_L + 5.0)) < 0.05                 # 12 mm + SHCS head
        assert washer.size.X < D.CLAMP_CB_D and abs(washer.size.Z - D.CLAMP_WASHER_T) < 1e-6


def test_radio_antenna_sits_under_the_lid(parts):
    P = {p.name: p for p in parts}
    ant = P["lora_antenna_fpc"].shape
    from hardware.cad.src import gate_cache
    assert gate_cache.distance(ant, P["lid_ASA"].shape) <= 0.01
    assert gate_cache.distance(ant, P["pcb_ARC_carrier_v5"].shape) > 2.0
