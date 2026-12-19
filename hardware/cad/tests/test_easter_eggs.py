"""Easter eggs: three hidden 0.3 mm debossed marks (datums '# Easter eggs').

Each part is built with and without its egg. The egg must keep the part one solid, remove only a little material,
be EGG_DEPTH deep, have marks at least 3 mm tall, and leave at least EGG_MIN_WALL of wall behind the cut.
"""
from __future__ import annotations

import pytest

from hardware.cad.src import bogie_endplate as B
from hardware.cad.src import datums as D
from hardware.cad.src import proto_tier as P


def _cover(eggs):
    return P.proto_cover(eggs=eggs)


def _box(eggs):
    return P.proto_box(eggs=eggs)


def _plate_r(eggs):
    return B.endplate(1, eggs=eggs)


def _plate_l(eggs):
    return B.endplate(-1, eggs=eggs)


# (builder, depth axis, far face, sign: +1 = cut goes up the axis from its face, height axis)
CASES = {
    "cover": (_cover, "Z", P.Z_COVER1, +1, "Y"),
    "box_floor": (_box, "Z", P.Z0, -1, "Y"),
    "endplate_R": (_plate_r, "X", B.XO, +1, "Z"),
    "endplate_L": (_plate_l, "X", B.XO, +1, "Z"),
}


@pytest.fixture(scope="module", params=list(CASES))
def case(request):
    build, axis, far, sign, up = CASES[request.param]
    with_egg, without = build(True), build(False)
    return request.param, with_egg, without, (without - with_egg), axis, far, sign, up


def test_one_solid(case):
    name, with_egg, *_ = case
    assert len(with_egg.solids()) == 1, name
    assert with_egg.is_valid, name


def test_small_volume_drop(case):
    name, with_egg, without, *_ = case
    drop = without.volume - with_egg.volume
    assert 1.0 < drop < 300.0, f"{name}: volume drop {drop:.2f} mm^3"


def test_depth_wall_and_height(case):
    name, _, _, cut, axis, far, sign, up = case
    bb = cut.bounding_box()
    lo, hi = getattr(bb.min, axis), getattr(bb.max, axis)
    assert hi - lo == pytest.approx(D.EGG_DEPTH, abs=1e-3), f"{name}: depth {hi - lo:.3f}"
    wall = far - hi if sign > 0 else lo - far
    assert wall >= D.EGG_MIN_WALL, f"{name}: wall {wall:.2f} mm behind the cut"
    height = getattr(bb.max, up) - getattr(bb.min, up)
    assert height >= 3.0, f"{name}: mark only {height:.2f} mm tall"
