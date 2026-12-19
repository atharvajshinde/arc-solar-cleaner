"""Persistent gate cache: fingerprints, keys, corruption and the safety switch (src/gate_cache.py). Small boxes only: fast."""

from __future__ import annotations

import pytest
from build123d import Pos

from hardware.cad.src import gate_cache as G
from hardware.cad.src.primitives import box


@pytest.fixture()
def store(tmp_path, monkeypatch):
    """A clean cache folder and fresh counters for each test."""
    monkeypatch.setattr(G, "CACHE_ROOT", tmp_path)
    monkeypatch.setenv("ARC_GATE_CACHE", "1")
    s = G._Store()
    monkeypatch.setattr(G, "STORE", s)
    return s


def test_fingerprint_is_stable_and_sees_geometry():
    a = box(0, 10, 0, 10, 0, 10)
    same = box(0, 10, 0, 10, 0, 10)
    bigger = box(0, 10, 0, 10, 0, 10.001)
    moved = Pos(0, 0, 0.001) * a
    assert G.shape_fingerprint(a) == G.shape_fingerprint(same)
    assert G.shape_fingerprint(a) != G.shape_fingerprint(bigger)
    assert G.shape_fingerprint(a) != G.shape_fingerprint(moved)      # a placement change is a different part


def test_fingerprint_ignores_meshes():
    a = box(0, 10, 0, 10, 0, 10)
    before = G.shape_fingerprint(box(0, 10, 0, 10, 0, 10))
    a.tessellate(0.1)
    assert G.shape_fingerprint(a) == before


def test_distance_and_volume_are_cached_and_exact(store):
    a, b = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10)
    d1 = G.distance(a, b)
    assert (store.hits, store.misses) == (0, 1)
    assert G.distance(b, a) == d1 == pytest.approx(0.3)             # unordered pair, same entry
    assert (store.hits, store.misses) == (1, 1)
    c = box(5, 15, 0, 10, 0, 10)
    v = G.common_volume(a, c)
    assert v == pytest.approx(500.0)
    assert G.common_volume(a, c) == v and store.hits == 2


def test_cache_survives_a_new_process(store):
    a, b = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10)
    G.distance(a, b)
    store.save()
    fresh = G._Store()
    assert fresh.get("dist", G._pair(G.tag(a), G.tag(b))) == pytest.approx(0.3)


def test_a_moved_part_is_recomputed(store):
    a, b = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10)
    assert G.distance(a, b) > 0.25
    b2 = Pos(-0.2, 0, 0) * b                                          # now 0.1 mm away
    misses = store.misses
    assert G.distance(a, b2) == pytest.approx(0.1)
    assert store.misses == misses + 1


@pytest.mark.parametrize("junk", ["", "{", '{"a": ', "[1,2]", '{"k": "text"}', "\x00\x01"])
def test_corrupt_file_is_recomputed_not_a_crash(store, junk):
    a, b = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10)
    G.distance(a, b)
    store.save()
    path = store._path("dist")
    path.write_text(junk, encoding="utf-8")
    fresh = G._Store()
    G.STORE = fresh
    assert G.distance(a, b) == pytest.approx(0.3)
    assert fresh.misses == 1 and fresh.warnings or junk == ""
    fresh.save()
    assert G._Store().get("dist", G._pair(G.tag(a), G.tag(b))) == pytest.approx(0.3)


def test_two_runs_merge_their_entries(store):
    a, b, c = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10), box(30, 40, 0, 10, 0, 10)
    other = G._Store()                       # a second process that started from the same empty cache
    G.distance(a, b)
    G.STORE = other
    G.distance(b, c)
    other.save()
    store.save()                              # saved later: must keep the other run's entry
    both = G._Store()
    assert both.get("dist", G._pair(G.tag(a), G.tag(b))) is not None
    assert both.get("dist", G._pair(G.tag(b), G.tag(c))) is not None


def test_switch_off_never_reads_or_writes(store, monkeypatch):
    a, b = box(0, 10, 0, 10, 0, 10), box(10.3, 20, 0, 10, 0, 10)
    G.distance(a, b)
    store.save()
    monkeypatch.setenv("ARC_GATE_CACHE", "0")
    off = G._Store()
    G.STORE = off
    G.distance(a, b)
    assert off.hits == 0 and off.misses == 1
    assert "OFF" in off.summary()


def test_parallel_prefetch_matches_in_process(store):
    boxes = [box(i * 10.2, i * 10.2 + 10, 0, 10, 0, 10) for i in range(6)]
    pairs = [(boxes[i], boxes[j]) for i in range(6) for j in range(i + 1, 6)]
    assert G.prefetch_distances(pairs, workers=2) == len(pairs)
    misses = store.misses
    for a, b in pairs:
        assert G.distance(a, b) == pytest.approx(a.distance_to(b), abs=1e-9)
    assert store.misses == misses                                   # all answered from the prefetch
