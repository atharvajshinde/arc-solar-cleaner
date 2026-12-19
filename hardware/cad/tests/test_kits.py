"""Modular kits: the registry, the tier configs and gate [3h]."""

from __future__ import annotations

import pytest
from build123d import Pos

from hardware.cad.src import assembly_sequence, kits
from hardware.cad.src import master_assembly as M
from hardware.cad.src.primitives import Part, box


@pytest.fixture(scope="module")
def registered():
    return M.build_registered()


@pytest.fixture(scope="module")
def contacts():
    return {}                        # contact answers shared between gate runs (distance checks are slow)


@pytest.fixture(scope="module")
def nonproto(registered):
    """Every part the product and base tiers can fit (the modularity gate's input outside proto)."""
    return [p for p in registered if p.kit != kits.PROTO]


def tier(parts, name):
    cfg = kits.parse_config(name)
    return cfg, M.tier_parts(parts, cfg)


# ---- registry ---------------------------------------------------------------
def test_registry_is_complete(registered):
    moving = [p for p in registered if p.moving]
    for p in moving:
        assert kits.kits_matching(p.name) == [p.kit], p.name
    assert {p.kit for p in moving} == set(kits.KITS) | {kits.PROTO}
    for k in kits.KITS.values():
        assert k.title and k.purpose and all(r in kits.KITS for r in k.requires)


def test_assign_kits_rejects_pattern_matching_nothing(registered):
    bad = dict(kits.KITS)
    bad["charge_jack"] = kits.Kit("charge_jack", "t", "p", (r"dc_jack_5521", r"jack_nut_M8", r"no_such_part"))
    with pytest.raises(kits.KitError, match="'no_such_part' matches no part"):
        kits.assign_kits(registered, bad)


def test_assign_kits_rejects_part_claimed_twice(registered):
    bad = dict(kits.KITS)
    bad["charge_jack"] = kits.Kit("charge_jack", "t", "p", (r"dc_jack_5521", r"jack_nut_M8", r"tray"))
    with pytest.raises(kits.KitError, match="part tray: claimed by 2 kits"):
        kits.assign_kits(registered, bad)
    kits.assign_kits(registered)                  # leave the shared parts as they were


def test_assign_kits_rejects_unregistered_part(registered):
    with pytest.raises(kits.KitError, match="part new_widget: in no kit"):
        kits.assign_kits([*registered, Part("new_widget", box(0, 1, 0, 1, 0, 1))])


# ---- tier configs -------------------------------------------------------------
def test_product_is_the_default_and_unchanged(registered):
    names = [p.name for p in M.build_all()]
    assert names == [p.name for p in M.build_all("product")]
    assert not any(kits.base_only_entry(n) for n in names)
    assert names == [p.name for p in registered if not kits.base_only_entry(p.name) and p.kit != kits.PROTO]


def test_base_is_core_only_and_one_kit_adds_only_itself(registered):
    _, base = tier(registered, "base")
    assert {p.kit for p in base if p.moving} == {"core"}
    for k in kits.UPGRADES:
        _, some = tier(registered, f"base+{k}")
        assert {p.kit for p in some if p.moving} == {"core", k}


@pytest.mark.parametrize("text", ["proto+wipers", "base+proto", "base+nothing", "product+wipers", "base+core", ""])
def test_unknown_config_rejected(text):
    with pytest.raises(kits.KitError):
        kits.parse_config(text)


def test_base_has_all_sixteen_lid_screws(registered):
    assert sum(p.name.startswith("lid_M3x6_") for p in tier(registered, "base")[1]) == 16
    assert sum(p.name.startswith("lid_M3x6_") for p in tier(registered, "base+sun_shield")[1]) == 10


def test_base_only_screws_are_clear_of_everything_in_base(registered):
    _, base = tier(registered, "base")
    extra = {p.name for p in base if kits.base_only_entry(p.name)}
    near = [p for p in base if p.name in extra or p.name in ("tray", "lid_ASA", "pcb_ARC_carrier_v5")]
    _, _, hits = M.collision_matrix(near)
    assert len(extra) == 6 and not hits, hits


def test_base_only_lid_screws_follow_the_sun_shield():
    ten = Part("lid_M3x6_10", box(0, 1, 0, 1, 0, 1))
    assert kits.parse_config("base").includes(ten)
    assert kits.parse_config("base+cooling").includes(ten)
    assert not kits.parse_config("base+sun_shield").includes(ten)
    assert not kits.PRODUCT.includes(ten)


# ---- gate [3h] ----------------------------------------------------------------
def failures(rows):
    return {check: detail for check, ok, detail in rows if not ok}


def test_modularity_passes(nonproto, contacts):
    rows = M.modularity_gate(nonproto, cache=contacts)
    assert not failures(rows), failures(rows)


def test_modularity_catches_a_wiper_hung_on_the_motor_screw(nonproto, contacts):
    """The session 02 fault: without its own screw the right front wiper only touches core hardware."""
    parts = [p for p in nonproto if p.name != "R_wiper_front_M3x8"]
    detail = failures(M.modularity_gate(parts, cache=contacts))["kit wipers is fixed by its own screws"]
    assert "R_rail_wiper_front" in detail and "R_n20_cap_fore_M3x45" in detail
    assert "R_rail_wiper_rear" not in detail


def test_modularity_rejects_kit_part_with_no_screw(nonproto, contacts):
    """Negative control: a kit part that only touches the core is not bolted on."""
    plate = next(p for p in nonproto if p.name == "R_endplate").shape.bounding_box()
    c = plate.center()
    patch = box(plate.max.X, plate.max.X + 1.0, c.Y - 3, c.Y + 3, c.Z - 3, c.Z + 3)
    ctrl = Part("CTRL_stuck_on", patch, kit="charge_jack")
    rows = M.modularity_gate([*nonproto, ctrl], cache=contacts)
    assert "CTRL_stuck_on: no screw of its own" in failures(rows)["kit charge_jack is fixed by its own screws"]
    assert "kit charge_jack + core is connected" not in failures(rows)        # it touches: only the screw is missing


def test_modularity_rejects_kit_without_its_screw(nonproto, contacts):
    parts = [p for p in nonproto if p.name != "R_wiper_rear_M3x8"]
    detail = failures(M.modularity_gate(parts, cache=contacts))["kit wipers is fixed by its own screws"]
    assert "R_rail_wiper_rear" in detail


def test_modularity_rejects_floating_kit_part(nonproto, contacts):
    moved = [Part(p.name, Pos(0, 0, 60.0) * p.shape, kit=p.kit) if p.name == "sun_shield_ASA" else p
             for p in nonproto]
    assert "kit sun_shield + core is connected" in failures(M.modularity_gate(moved, cache=contacts))


# ---- tier-aware gates ---------------------------------------------------------
def test_base_datums_leave_out_the_air_knife(registered):
    cfg, base = tier(registered, "base")
    rows = M.datum_gate(base, cfg.fitted)
    assert not any("comb" in r[0] or "knife" in r[0].lower() or "Jet" in r[0] for r in rows)
    assert all(r[3] for r in rows), [r for r in rows if not r[3]]


def test_base_sealing_lists_open_holes(registered):
    cfg, base = tier(registered, "base")
    rows = M.sealing_gate(base, cfg.fitted)
    assert not [r for r in rows if r[2] is False]
    assert {r[1] for r in rows if r[2] is None} == {"silicone_cord", "eptfe_vent_M12", "dc_jack_5521",
                                                    "heatsink_gasket", "L_hanger_M3x8"}
    cfg, sealed = tier(registered, "base+dust_seal")
    assert {r[1] for r in M.sealing_gate(sealed, cfg.fitted) if r[2] is None} == {
        "dc_jack_5521", "heatsink_gasket", "L_hanger_M3x8"}


def test_base_sealing_still_fails_on_a_missing_core_grommet(registered):
    cfg, base = tier(registered, "base")
    rows = M.sealing_gate([p for p in base if p.name != "R_wall_grommet"], cfg.fitted)
    assert [r[1] for r in rows if r[2] is False] == ["R_wall_grommet"]


def test_base_assembly_skips_absent_parts_and_passes(registered):
    cfg, base = tier(registered, "base")
    skipped = []
    rows = assembly_sequence.run(base, kits.absent_names(registered, cfg), skipped)
    assert skipped and rows
    assert all(r[2] for r in rows), [r for r in rows if not r[2]]


def test_assembly_still_reports_an_unexplained_missing_part(registered):
    cfg, base = tier(registered, "base")
    rows = assembly_sequence.run([p for p in base if p.name != "battery_retainer"],
                                 kits.absent_names(registered, cfg))
    assert any(not r[2] and "battery_retainer" in r[3] for r in rows)


def test_lab_thermal_row():
    from hardware.cad.src.desert_thermal import evaluate_lab
    row, motor = evaluate_lab()
    assert row["batt_ok"] and row["elec_ok"] and motor["ok"]
    assert 35.0 < row["T_box"] < 60.0 and 35.0 < motor["T_motor_end"] < 110.0


@pytest.mark.parametrize("name", ["product", "base", "proto", *(f"base+{k}" for k in kits.UPGRADES)])
def test_mass_and_cog_every_tier(registered, name):
    import math
    from hardware.cad.src import datums as D
    mass, (cx, cy, _), _ = M.mass_cog(tier(registered, name)[1])
    assert mass <= D.MASS_BUDGET_G
    assert math.hypot(cx - D.COG_REF_XY[0], cy - D.COG_REF_XY[1]) <= D.COG_RADIUS_MAX


# ---- proto tier (session 04) ----------------------------------------------------
def test_proto_config_builds_with_the_swaps(registered):
    cfg, proto = tier(registered, "proto")
    names = {p.name for p in proto if p.moving}
    assert cfg.is_proto and {p.kit for p in proto if p.moving} == {kits.CORE, kits.PROTO}
    for e in kits.PROTO_REPLACEMENTS:
        assert not any(kits._matches(e["removes"], n) for n in names), e["removes"]
        assert all(any(__import__("re").fullmatch(a, n) for n in names) for a in e["adds"]), e["adds"]
    assert not any(kits.base_only_entry(n) for n in names)
    wheel = next(p for p in proto if p.name == "R_proto_drive_wheel")
    assert M.material_of(wheel)[0].startswith("PETG")
    assert not {"R_n20_drive_hub", "R_vwheel_body_front_drive", "R_dowel_2x12"} & names     # one printed piece instead
    assert M.material_of(next(p for p in registered if p.name == "R_n20_drive_hub"))[0].startswith("Aluminium")
    P = M.by_name(proto)
    assert P["R_n20_drive_hub"] is wheel and P["R_vwheel_body_front_drive"] is wheel   # gates still find it
    


def test_proto_modularity_and_connectivity(registered, contacts):
    _, proto = tier(registered, "proto")
    assert not failures(M.modularity_gate_proto(proto, cache=contacts))


def test_proto_tpu_is_collars_and_seals(registered):
    """Proto TPU (10 Dec 2026): the two chevron flail collars plus seals (grommets, cap gaskets). Nothing structural."""
    _, proto = tier(registered, "proto")
    tpu = {p.name for p in proto if "TPU" in M.material_of(p)[0].upper()}
    collars = {"L_proto_flail_collar", "R_proto_flail_collar"}
    assert collars <= tpu, tpu
    assert all("grommet" in n or "gasket" in n for n in tpu - collars), tpu
    assert {n for n in tpu if "_proto_" in n} - collars == {"L_proto_wall_grommet", "L_proto_stop_grommet",
                                                            "R_proto_wall_grommet"}


def test_proto_cots_sizes_are_labelled():
    """Every COTS size in the proto datums says where it came from."""
    import inspect
    from hardware.cad.src import datums as D
    src = inspect.getsource(D).split("# 8. PROTO TIER")[1]
    for line in src.splitlines():
        if line.startswith(("PROTO_ESP32", "PROTO_DRV", "PROTO_INA", "PROTO_BUCK", "PROTO_HOLDER", "PROTO_CELL",
                            "PROTO_PERF_L", "PROTO_SWITCH_CUT", "PROTO_SWITCH_BEZEL", "PROTO_SWITCH_DEPTH", "PROTO_PIPE", "PROTO_WROOM", "PROTO_SOCKET")):
            assert "PUBLISHED" in line or "ASSUMED" in line or "MEASURED" in line, line
