"""
ARC — Kit registry (the single place that says which part belongs to which kit)
=========================================================================================
Three tiers come out of one CAD model:

  product   core + every upgrade kit (the full robot, default)
  base      core only, plus the base-only parts that stand in for a missing kit
  base+<k>  core + one kit (and whatever that kit `requires`)

Part lists are regular expressions matched against the WHOLE part name. Every carriage part must
match exactly one of them; a new part that nobody registered stops the build. Environment parts
(rails, glass) belong to no kit and are in every tier.

This module only knows names, so it imports without the CAD library.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

CORE = "core"


@dataclass(frozen=True)
class Kit:
    name: str
    title: str
    purpose: str
    patterns: tuple[str, ...]
    requires: tuple[str, ...] = ()
    # Parts of the kit that fix it WITHOUT a screw head: pushed in, trapped or squeezed.
    press_in: tuple[str, ...] = ()


# A fastener: a kit is bolted on if one of these (belonging to the kit) touches the core.
SCREW_PATTERNS = (
    r".*_M\d+(_\d+)?x\d+(_\d+)?",            # lid_M3x6_00, R_wiper_rear_M3x8, shield_M3x16_0
    r".*_M\d+x\d+_SHCS|[LR]_clamp_M5_SHCS",
    r"[LR]_(n20|ga25)_port_plug_M4(_\d+)?",   # sealing set screws
    r"jack_nut_M8|vent_nut_M12",             # panel nuts
)

KITS: dict[str, Kit] = {k.name: k for k in (
    Kit(CORE, "Core", "Lab robot: drives along the rails, runs the roller, senses the rail ends.", (
        # frame
        r"crossbeam_2020", r"[LR]_tnut_M5", r"[LR]_clamp_M5_SHCS", r"[LR]_clamp_washer_M5", r"[LR]_endplate", r"[LR]_beam_end_screw_M5",
        # wheels
        r"[LR]_vwheel_body_(front_drive|rear|bottom)", r"[LR]_brg_MR105_2RS_(rear|bottom)_\d", r"[LR]_eccentric",
        r"[LR]_ecc_(locknut_M6|washer_M3|wheel_M3x6)", r"[LR]_(spacer|bolt|nut)_rear(_M5)?",
        # N20 drive pods (gaskets and grommets are core: the gasket is also a spacer)
        r"[LR]_n20_(clamshell|motor|rear_cap|cap_gasket|cap_M3x45|cap_fore_M3x45|grommet|drive_hub)",
        r"[LR]_dowel_2x12", r"[LR]_brg688_2RS",
        # roller and its motor
        r"axle_rod_EN31", r"drum_UPVC", r"[LR]_end_plug", r"[LR]_chevron_flail_collar", r"[LR]_brg684_2RS",
        r"R_ga25_(coupler|housing|motor|rear_cap|cap_gasket|grommet)", r"R_ga25_(cap|face|flange)_M3x\d+_\d",
        r"L_bearing_cap", r"L_cap_M3x6_\d",
        # electronics bay
        r"tray", r"lid_ASA", r"lid_M3x6_0\d", r"pcb_ARC_carrier_v5", r"pcb_M3x8_\d", r"tpu_isolator_\d",
        r"battery_3S1P", r"battery_retainer", r"retainer_M3x20_\d", r"([LR]_wall|[LR]_stop|floor)_grommet",
        r"hs_captive_nut_M3_\d",
        # end-stops: the left wiper bodies carry the switches
        r"L_endstop_switch_(front|rear)", r"L_endstop_(front|rear)_M2x14_\d", r"L_endstop_(front|rear)_nut_M2_\d", r"L_rail_wiper_(front|rear)",
        r"L_wiper_(front|rear)_M3x8",
    )),
    Kit("sun_shield", "Sun shield", "Shades the lid in desert sun.",
        (r"sun_shield_ASA", r"shield_M3x16_\d")),
    Kit("cooling", "Passive cooling", "Heatsink on the rear wall, thermal bar and pad under the board.",
        (r"heatsink_Al", r"heatsink_gasket", r"thermal_bridge_Al", r"thermal_pad", r"hs_bolt_M3x10_\d",
         r"bar_M3x10_\d"),
        press_in=(r"heatsink_gasket", r"thermal_pad")),
    Kit("dust_seal", "Dust seal", "Lid cord, shaft seals, port plugs and breather for desert dust.",
        (r"silicone_cord", r"[LR]_oil_seal_8x12x3", r"[LR]_n20_port_plug_M4", r"R_ga25_port_plug_M4_\d",
         r"eptfe_vent_M12", r"vent_nut_M12"),
        press_in=(r"silicone_cord", r"[LR]_oil_seal_8x12x3")),
    Kit("air_knife", "Air knife and comb", "Blows off the dust the roller lifts; the comb flicks the pile into the jet.",
        (r"air_knife_cowl", r"blower_5015_(housing|impeller)", r"filter_(drawer|sleeve|media)",
         r"[LR]_hanger_insert_M3", r"[LR]_hanger_M3x8", r"[LR]_comb_rake")),
    Kit("wipers", "Rail wipers", "Brush packs that sweep the rails ahead of the wheels.",
        (r"[LR]_bristles_(front|rear)", r"[LR]_brush_(front|rear)_M3x12", r"R_rail_wiper_(front|rear)",
         r"R_wiper_(front|rear)_M3x8")),
    Kit("charge_jack", "Charge jack", "Charge the battery without opening the lid.",
        (r"dc_jack_5521", r"jack_nut_M8")),
    Kit("radio", "LoRaWAN radio", "RAK3172 module for the solar park network (firmware does not use it yet).",
        (r"lora_radio_RAK3172", r"lora_antenna_fpc"),
        press_in=(r"lora_radio_RAK3172", r"lora_antenna_fpc")),     # soldered onto the carrier; antenna stuck under the lid
)}

UPGRADES = tuple(k for k in KITS if k != CORE)


@dataclass(frozen=True)
class BaseOnly:
    """Parts fitted only while a kit is NOT: they close the gap it leaves. They are core hardware."""
    names: tuple[str, ...]
    replaces: str          # kit whose absence needs them
    reason: str
    built: bool = True     # False: registered, CAD builder still to come


BASE_ONLY: tuple[BaseOnly, ...] = (
    BaseOnly(tuple(f"lid_M3x6_{i}" for i in range(10, 16)), "sun_shield",
             "6 short lid screws at the sun-shield screw positions", built=True),
)

# --------------------------------------------------------------------------
# Proto tier: the first robot. Core parts swapped for bought (COTS) modules or plain prints.
# Parts are built by proto_tier.build_proto() and tagged kit "proto"; only the proto config fits them.
# Each entry:
#   "removes": [regex, ...]     core parts taken out (whole-name match)
#   "adds":    [regex, ...]     the proto parts that replace them
#   "reason":  one line
# --------------------------------------------------------------------------
PROTO = "proto"

PROTO_REPLACEMENTS: list[dict] = [
    {"removes": [r"pcb_ARC_carrier_v5", r"pcb_M3x8_\d", r"tpu_isolator_\d"],
     "adds": [r"proto_perfboard", r"proto_perf_M3x8_\d", r"proto_esp32_devkit", r"proto_drv8833_(drive|roller)",
              r"proto_ina219", r"proto_buck_mini360"],
     "reason": "No custom PCB fab: owned ESP32 dev board, INA219 and two DRV8833 modules (2S pack, 8.4 V max: "
               "inside the DRV8833's 10.8 V) soldered on a perfboard"},
    {"removes": [r"tray", r"lid_ASA", r"lid_M3x6_\d+", r"hs_captive_nut_M3_\d", r"[LR]_wall_grommet", r"floor_grommet",
                 r"L_stop_grommet"],
     "adds": [r"proto_box", r"proto_cover", r"proto_cover_M3x8_\d", r"proto_power_switch", 
              r"proto_charge_socket", r"proto_charge_socket_nut", r"[LR]_proto_(wall|stop)_grommet"],
     "reason": "Plain PETG box X -150..+90 (battery far left for the CoG) on the same M5 clamps; no seal, "
               "heatsink window or captive nuts; cable holes with a 0.5 mm chamfer and a TPU grommet each; "
               "a panel DC socket in the front wall for the 2S charger"},
    {"removes": [r"battery_3S1P", r"battery_retainer", r"retainer_M3x20_\d"],
     "adds": [r"proto_2s_holder", r"proto_18650_\d", r"proto_batt_strap", r"proto_strap_M3x10_\d"],
     "reason": "Owned 2S 18650 holder + 2 cells, charged through the box's DC socket; printed strap"},
    {"removes": [r"[LR]_endplate", r"[LR]_eccentric", r"[LR]_ecc_(locknut_M6|washer_M3|wheel_M3x6)"],
     "adds": [r"[LR]_proto_endplate", r"[LR]_proto_(spacer|bolt|nut)_bottom(_M5)?"],
     "reason": "No machined eccentric axle: the bottom wheel hangs on the owned kit's M5 screw in a 3 mm vertical "
               "slot of the printed plate (slide it up against the rail, tighten the nyloc nut)"},
    {"removes": [r"[LR]_vwheel_body_front_drive", r"[LR]_n20_drive_hub", r"[LR]_dowel_2x12"],
     "adds": [r"[LR]_proto_drive_wheel"],
     "reason": "No drilling, no dowel: wheel, hub and Ø3 D-bore printed as one PETG piece (torque through the "
               "motor shaft's D-flat); two spares are printed with it"},
    {"removes": [r"R_ga25_coupler", r"axle_rod_EN31", r"L_bearing_cap"],
     "adds": [r"R_proto_coupler", r"proto_rod_4mm", r"L_proto_bearing_cap"],
     "reason": "No machine shop: printed PETG coupler with M3 heat-set inserts, bought 4 x 400 mm rod used uncut "
               "(its extra 10 mm leaves through a longer left bearing cap)"},
    {"removes": [r"drum_UPVC", r"[LR]_end_plug", r"[LR]_chevron_flail_collar"],
     "adds": [r"proto_drum_pipe", r"[LR]_proto_end_plug", r"[LR]_proto_flail_collar"],
     "reason": "No turned parts: 40 mm uPVC pipe cut square, printed plugs; the product's TPU chevron collars bored to "
               "the pipe, microfibre stuck on the crest tops so the pile reaches the glass (10 Dec 2026; the 3 Dec "
               "cut wrapped EVA foam on the pipe instead)"},
]

# Same part, different material in proto (no PA-CF, no machined hub). Name regex -> (material key, reason).
# Keys: "PETG", "ASA", "TPU". The 25GA housing and cap stay hot-tolerant (lab model: motor about 65 °C after a pass,
# PETG softens near 70 °C).
PROTO_MATERIALS: list[tuple[str, str, str]] = [
    (r"[LR]_n20_(clamshell|rear_cap)", "PETG", "PA-CF print -> PETG (normal FDM printer)"),
    (r"L_rail_wiper_(front|rear)", "PETG", "ASA print -> PETG (lab use, no sun)"),
    (r"R_ga25_(housing|rear_cap)", "ASA", "PA-CF print -> ASA (or ABS): PETG is too close to the motor's 65 °C"),
    (r"[LR]_n20_cap_gasket|R_ga25_cap_gasket", "TPU", "Die-cut EPDM -> printed TPU 95A, same 0.8 mm (10 Dec 2026: was PETG)"),
    (r"[LR]_n20_grommet|R_ga25_grommet", "TPU", "TPU grommet, as the product (10 Dec 2026: was a PETG bushing)"),
]
# Printed spares made with the proto print set: part name -> extra copies. They are listed as the line
# "spare prints" (CAD mass x the print rate); the proto STL export writes the file with an `_x<total>` suffix.
PROTO_PRINT_SPARES: dict[str, int] = {"R_proto_drive_wheel": 1, "L_proto_drive_wheel": 1}
PROTO_PATTERNS = tuple(p for e in PROTO_REPLACEMENTS for p in e["adds"])
PROTO_REMOVES = tuple(p for e in PROTO_REPLACEMENTS for p in e["removes"])


class KitError(ValueError):
    """The registry and the built parts disagree."""


def _matches(patterns, name: str) -> bool:
    return any(re.fullmatch(p, name) for p in patterns)


def base_only_entry(name: str) -> BaseOnly | None:
    return next((b for b in BASE_ONLY if name in b.names), None)


def is_proto_part(name: str) -> bool:
    return _matches(PROTO_PATTERNS, name)


def proto_removes(name: str) -> bool:
    return _matches(PROTO_REMOVES, name)


def proto_material(name: str) -> str | None:
    return next((m for pat, m, _ in PROTO_MATERIALS if re.fullmatch(pat, name)), None)


def kits_matching(name: str, kits: dict[str, Kit] | None = None) -> list[str]:
    found = [k.name for k in (kits or KITS).values() if _matches(k.patterns, name)]
    if is_proto_part(name):
        found.append(PROTO)
    if base_only_entry(name):
        found.append(CORE)
    return found


def kit_of(name: str) -> str:
    found = kits_matching(name)
    if len(found) != 1:
        raise KitError(f"{name}: expected exactly one kit, found {found or 'none'}")
    return found[0]


def is_screw(name: str) -> bool:
    return _matches(SCREW_PATTERNS, name)


def is_press_in(name: str, kit: str) -> bool:
    return kit in KITS and _matches(KITS[kit].press_in, name)


def assign_kits(parts: list, kits: dict[str, Kit] | None = None) -> list:
    """Set `.kit` on every carriage part. Raises KitError, listing every problem, if a pattern matches
    nothing, a part matches two kits, a part matches none, or a built base-only part is missing."""
    kits = kits or KITS
    names = [p.name for p in parts if p.moving]
    errors = [f"kit '{k.name}': pattern {pat!r} matches no part"
              for k in kits.values() for pat in k.patterns if not any(re.fullmatch(pat, n) for n in names)]
    errors += [f"base-only part {n} is marked built but missing"
               for b in BASE_ONLY if b.built for n in b.names if n not in names]
    errors += [f"base-only part {n} exists: mark its entry built=True"
               for b in BASE_ONLY if not b.built for n in b.names if n in names]
    errors += [f"kit '{k.name}' requires unknown kit '{r}'" for k in kits.values() for r in k.requires
               if r not in kits]
    errors += [f"proto pattern {pat!r} matches no part" for pat in PROTO_PATTERNS + PROTO_REMOVES
               if not any(re.fullmatch(pat, n) for n in names)]
    errors += [f"proto material pattern {pat!r} matches no part" for pat, _, _ in PROTO_MATERIALS
               if not any(re.fullmatch(pat, n) for n in names)]
    errors += [f"proto removes {n}, which is not a core part" for n in names
               if proto_removes(n) and kits_matching(n, kits) != [CORE]]
    for p in parts:
        if not p.moving:
            continue
        found = kits_matching(p.name, kits)
        if len(found) != 1:
            errors.append(f"part {p.name}: " + (f"claimed by {len(found)} kits {found}" if found else "in no kit"))
        else:
            p.kit = found[0]
    if errors:
        raise KitError("kit registry errors:\n  " + "\n  ".join(errors))
    return parts


# --------------------------------------------------------------------------
# Tier configs
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Config:
    name: str
    fitted: frozenset[str]     # kit names in this tier, always including core ("proto" for the proto tier)

    @property
    def is_product(self) -> bool:
        return self.fitted == frozenset(KITS)

    @property
    def is_proto(self) -> bool:
        return PROTO in self.fitted

    def includes(self, part) -> bool:
        if not part.moving:
            return True
        if self.is_proto and proto_removes(part.name):
            return False
        b = base_only_entry(part.name)
        if b:
            return b.replaces not in self.fitted
        return part.kit in self.fitted


PRODUCT = Config("product", frozenset(KITS))
PROTO_CONFIG = Config("proto", frozenset({CORE, PROTO}))


def parse_config(text: str) -> Config:
    """'product', 'base', 'base+<kit>' (more kits: 'base+a+b'), or 'proto'. A kit's `requires` come with it."""
    if text == "product":
        return PRODUCT
    if text == "proto":
        return PROTO_CONFIG
    head, *extra = text.split("+")
    unknown = [k for k in extra if k not in UPGRADES]
    if head != "base" or unknown:
        raise KitError(f"unknown config {text!r}: use product, base, base+<kit> or proto (kits: {', '.join(UPGRADES)})")
    fitted, todo = {CORE}, list(extra)
    while todo:
        k = todo.pop()
        if k not in fitted:
            fitted.add(k)
            todo += KITS[k].requires
    return Config(text, frozenset(fitted))


def absent_names(all_parts: list, config: Config) -> set[str]:
    """Names this tier leaves out on purpose (including base-only parts that are not built yet)."""
    out = {p.name for p in all_parts if not config.includes(p)}
    for b in BASE_ONLY:
        if b.replaces in config.fitted:
            out.update(b.names)
    return out
