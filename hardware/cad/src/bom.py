"""
ARC — Bill of materials per tier
==========================================
One row per (part family, kit). The CSV carries a `kit` column; the Markdown groups the rows by kit (one table
per kit) and adds:

  * a summary by kit (parts, mass, cost) and by tier (product, base, proto);
  * the carrier board's first-robot price (a one-off assembled order, not the volume price).

Product and base are priced with the budgetary datums (COST_COTS, COST_PER_G). Proto has no prices.
"""

from __future__ import annotations

import csv
import re
from pathlib import Path

from . import datums as D
from . import kits

KIT_ORDER = [kits.CORE, *kits.UPGRADES, kits.PROTO]


def family(name: str) -> str:
    return re.sub(r"_\d{1,2}$", "", re.sub(r"^(L|R)_", "", name))   # strip side + instance index


def rows(parts, material_of, unit_cost) -> list[tuple[str, str, dict]]:
    """[(family, kit, entry)] for the moving parts, sorted by kit, process, then heaviest first."""
    fam: dict[tuple[str, str], dict] = {}
    for p in parts:
        if not p.moving:
            continue
        f = family(p.name)
        mat, proc = material_of(p)
        e = fam.setdefault((f, p.kit), {"qty": 0, "mass": 0.0, "mat": mat, "proc": proc, "group": p.group,
                                         "cost": 0.0, "priced": True})
        e["qty"] += 1
        e["mass"] += p.mass
        c = unit_cost(f, p)
        if c is None:
            e["priced"] = False
        else:
            e["cost"] += c
    out = [(f, k, e) for (f, k), e in fam.items()]
    out.sort(key=lambda r: (KIT_ORDER.index(r[1]) if r[1] in KIT_ORDER else 99, r[2]["proc"], -r[2]["mass"]))
    return out


def totals(rws) -> tuple[int, float, float]:
    return (sum(e["qty"] for *_x, e in rws), sum(e["mass"] for *_x, e in rws), sum(e["cost"] or 0.0 for *_x, e in rws))


def pcb_one_off_note(rws) -> str | None:
    """The board's BOM price is a volume price; the first robot pays for a one-off assembled order."""
    board = [e for f, _k, e in rws if f == "pcb_ARC_carrier_v5"]
    if not board:
        return None
    lo, hi = D.PCB_ONE_OFF_INR
    vol = board[0]["cost"]
    _, _, cost = totals(rws)
    cons = sum(c for _, c in D.CONSUMABLES)
    t = cost + cons
    return (f"**First robot:** `pcb_ARC_carrier_v5` is priced at ₹{vol:,.0f} (volume price). One board for the first "
            f"robot is a one-off JLCPCB assembled order of about ₹{lo:,}–{hi:,} (estimate, 1–2 weeks lead), so the "
            f"first robot costs about ₹{t - vol + lo:,.0f}–{t - vol + hi:,.0f}, not ₹{t:,.0f}.")


def write(rws, csv_path: Path, md_path: Path, title: str, intro: str, tiers: list[tuple] | None = None,
          consumables=D.CONSUMABLES, notes: list[str] | None = None) -> tuple[int, float, list[str]]:
    """Write one BOM. `tiers`: [(tier name, kits, parts, mass, cost)] for the summary. Returns (n rows, cost,
    unpriced families)."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["item", "kit", "qty", "material", "process", "unit_mass_g", "total_mass_g", "cost_inr"])
        for f, k, e in rws:
            w.writerow([f, k, e["qty"], e["mat"], e["proc"], f"{e['mass'] / e['qty']:.2f}", f"{e['mass']:.2f}",
                        f"{e['cost']:.0f}" if e["priced"] else "?"])
        for name, c in consumables:
            w.writerow([name, "consumables", "1 lot", "-", "consumable", "", "", c])
    n, mass, cost = totals(rws)
    cost += sum(c for _, c in consumables)
    kits_here = [k for k in KIT_ORDER if any(r[1] == k for r in rws)]
    with open(md_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(f"# {title}\n\n{intro}\n\n")
        fh.write("## Summary by kit\n\n| Kit | Parts | Mass (g) | Cost (₹) |\n|---|---:|---:|---:|\n")
        for k in kits_here:
            kn, km, kc = totals([r for r in rws if r[1] == k])
            fh.write(f"| {kit_title(k)} | {kn} | {km:.1f} | {kc:,.0f} |\n")
        if consumables:
            fh.write(f"| Consumables | 1 lot | – | {sum(c for _, c in consumables):,.0f} |\n")
        if tiers:
            fh.write("\n## Summary by tier\n\n| Tier | Kits fitted | Parts | Mass (g) | Cost (₹) |\n|---|---|---:|---:|---:|\n")
            for name, what, tn, tm, tc in tiers:
                fh.write(f"| {name} | {what} | {tn} | {tm:.1f} | {tc} |\n")
        for note in [n_ for n_ in (notes or []) if n_]:
            fh.write(f"\n{note}\n")
        for i, k in enumerate(kits_here):
            fh.write(f"\n## {kit_title(k)}\n\n")
            fh.write("| Item | Qty | Material | Process | Unit (g) | Total (g) | Cost (₹) |\n|---|---:|---|---|---:|---:|---:|\n")
            for f, kk, e in rws:
                if kk != k:
                    continue
                cst = f"{e['cost']:.0f}" if e["priced"] else "?"
                fh.write(f"| {f} | {e['qty']} | {e['mat']} | {e['proc']} | {e['mass'] / e['qty']:.2f} | "
                         f"{e['mass']:.2f} | {cst} |\n")
        if consumables:
            fh.write("\n## Consumables\n\n")
            fh.write("| Item | Qty | Material | Process | Unit (g) | Total (g) | Cost (₹) |\n|---|---:|---|---|---:|---:|---:|\n")
            for name, c in consumables:
                fh.write(f"| {name} | 1 lot | – | consumable | | | {c} |\n")
        else:
            fh.write("\n| Item | Qty | Material | Process | Unit (g) | Total (g) | Cost (₹) |\n|---|---:|---|---|---:|---:|---:|\n")
        fh.write(f"| **Total** | **{n}** | | | | **{mass:.1f}** | **{cost:,.0f}** |\n")
    return len(rws), cost, [f for f, _k, e in rws if not e["priced"]]


def kit_title(k: str) -> str:
    if k == kits.PROTO:
        return "Proto swaps (bought modules and plain prints)"
    if k in kits.KITS:
        return kits.KITS[k].title if k == kits.CORE else f"Upgrade kit: {kits.KITS[k].title}"
    return k
