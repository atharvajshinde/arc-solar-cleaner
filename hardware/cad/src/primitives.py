"""
Shared geometric primitives and the `Part` record used by every clean-sheet
module. All helpers take ABSOLUTE global coordinates so call-sites read like
the datum sheet (no hidden local frames).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from build123d import (
    Align,
    Box,
    Cylinder,
    Location,
    Plane,
    Pos,
    Rot,
    Shape,
    Solid,
    Vector,
)

from . import datums as D


@dataclass
class Part:
    """One rigid body in the digital twin."""

    name: str
    shape: Shape
    density: Optional[float] = None   # g/mm^3 (geometry-derived mass)
    mass_g: Optional[float] = None    # fixed COTS mass (overrides density)
    color: tuple = (0.6, 0.6, 0.6)
    moving: bool = True               # False = environment (rails / glass)
    group: str = "misc"
    meta: dict = field(default_factory=dict)
    kit: str = "core"                 # which kit it ships in (set by kits.assign_kits)

    @property
    def volume(self) -> float:
        return self.shape.volume

    @property
    def mass(self) -> float:
        if self.mass_g is not None:
            return self.mass_g
        return self.volume * (self.density or 0.0)

    @property
    def cog(self) -> Vector:
        return self.shape.center()   # volume centroid


# --------------------------------------------------------------------------
# Primitive builders (global coordinates)
# --------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1) -> Solid:
    """Axis-aligned box from min/max corners."""
    lo = (min(x0, x1), min(y0, y1), min(z0, z1))
    return Pos(*lo) * Box(
        abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), align=(Align.MIN, Align.MIN, Align.MIN)
    )


def cyl_x(d, x0, x1, y, z) -> Solid:
    """Cylinder along X from x0 to x1, axis through (y, z)."""
    a, b = min(x0, x1), max(x0, x1)
    return Pos(a, y, z) * Rot(0, 90, 0) * Cylinder(
        d / 2, b - a, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )


def cyl_z(d, z0, z1, x, y) -> Solid:
    a, b = min(z0, z1), max(z0, z1)
    return Pos(x, y, a) * Cylinder(d / 2, b - a, align=(Align.CENTER, Align.CENTER, Align.MIN))


def mirror_x(shape: Shape) -> Shape:
    """Mirror a right-hand (+X) part to the left (-X) side."""
    return shape.mirror(Plane.YZ)


def jet_plane(x_origin: float = 0.0) -> Plane:
    """Air-knife local frame: u = jet axis pointing UPSTREAM (away from slit),
    v = perpendicular toward the roller side, w = global X."""
    a = math.radians(D.JET_ANGLE)
    return Plane(
        origin=(x_origin, D.SLIT_Y, D.SLIT_Z),
        x_dir=(0, math.cos(a), math.sin(a)),
        z_dir=(1, 0, 0),
    )


def single_solid(shape: Shape, name: str) -> Shape:
    """Assert a part is one watertight, valid solid."""
    solids = shape.solids()
    if len(solids) != 1:
        raise AssertionError(f"[{name}] expected 1 solid, got {len(solids)}")
    if not shape.is_valid:
        raise AssertionError(f"[{name}] B-Rep is not valid")
    return solids[0] if not isinstance(shape, Solid) else shape


# --------------------------------------------------------------------------
# Detailed ISO fasteners and bearings
# --------------------------------------------------------------------------
# size: (shank Ø modelled, button head Ø, button h, SHCS head Ø, SHCS h, socket AF, socket depth)
_FAST = {
    "M2": (1.9, 3.5, 1.3, 3.8, 2.0, 1.5, 1.0),
    "M2.5": (2.4, 4.7, 1.5, 4.5, 2.5, 1.5, 0.9),
    "M3": (2.9, 5.7, 1.65, 5.5, 3.0, 2.0, 1.1),
    "M5": (4.9, 9.5, 2.75, 8.5, 5.0, 3.0, 1.7),
}


def _screw_local(size: str, length: float, head: str):
    """Screw along +Z: head occupies z ∈ [0, h], shank z ∈ [-length, 0]."""
    from build123d import Axis, RegularPolygon, chamfer, extrude, fillet
    d, bd, bh, sd, sh, af, sdep = _FAST[size]
    if head == "button":
        hd, hh = bd, bh
        h = Cylinder(hd / 2, hh, align=(Align.CENTER, Align.CENTER, Align.MIN))
        h = fillet(h.edges().group_by(Axis.Z)[-1], hh * 0.6)
    else:
        hd, hh = sd, sh
        h = Cylinder(hd / 2, hh, align=(Align.CENTER, Align.CENTER, Align.MIN))
        h = chamfer(h.edges().group_by(Axis.Z)[-1], 0.3)
    sock = Pos(0, 0, hh - sdep) * extrude(RegularPolygon(af / 2 / math.cos(math.radians(30)), 6), sdep + 0.01)
    shank = Pos(0, 0, -length) * Cylinder(d / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tip = chamfer(shank.edges().group_by(Axis.Z)[0], min(0.3, d * 0.1))
    return (h - sock) + tip


def screw_x(size, y, z, x_seat, length, toward=-1, head="button"):
    """Screw seated on the plane X = x_seat; shank points toward -X (toward=-1) or +X."""
    s = _screw_local(size, length, head)
    rot = Rot(0, 90, 0) if toward < 0 else Rot(0, -90, 0)
    return Pos(x_seat, y, z) * rot * s


def screw_z_down(size, x, y, z_seat, length, head="button"):
    return Pos(x, y, z_seat) * _screw_local(size, length, head)


def hex_nut_x(af, thick, bore, x0, y, z):
    from build123d import RegularPolygon, extrude, chamfer, Axis
    n = Pos(x0, y, z) * Rot(0, 90, 0) * extrude(RegularPolygon(af / 2 / math.cos(math.radians(30)), 6), thick)
    n = n & cyl_x(af * 1.08, x0, x0 + thick, y, z)          # 30° chamfered corners (ISO look)
    return n - cyl_x(bore, x0 - D.EPS, x0 + thick + D.EPS, y, z)


def ball_bearing_x(od, idia, w, x0, y, z):
    """Deep-groove 2RS bearing as one solid: rings + recessed rubber seal faces."""
    b = cyl_x(od, x0, x0 + w, y, z) - cyl_x(idia, x0 - D.EPS, x0 + w + D.EPS, y, z)
    t = (od - idia) / 2
    r_in, r_out = idia / 2 + 0.22 * t, od / 2 - 0.22 * t
    rec = 0.25
    for xa, xb in ((x0 - D.EPS, x0 + rec), (x0 + w - rec, x0 + w + D.EPS)):
        b -= cyl_x(2 * r_out, xa, xb, y, z) - cyl_x(2 * r_in, xa - 1, xb + 1, y, z)
    return b
