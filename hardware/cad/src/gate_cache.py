"""
Persistent cache for the slow OpenCascade checks of the audit gates.

What is cached (the expensive answers only, never a verdict):
  * "dist"   : B-Rep distance between two shapes (mm)            -> connectivity / modularity gates
  * "common" : volume of the boolean COMMON of two shapes (mm^3) -> collision matrix, sweeps, insertion paths
The gate limits (fit tolerance, collision tolerance) are applied AFTER the lookup, so a changed limit never
needs a cache flush.

Why it is safe (a stale PASS is worse than a slow run):
  * The key is a hash of the SHAPE ITSELF (its B-Rep text, placement included), not of source files. If any
    dimension, datum or placement changes, the shape changes, the hash changes and the pair is recomputed.
    Nothing has to be traced through imports.
  * The cache folder name carries the CAD library versions and a schema number: a new OpenCascade starts
    from an empty cache.
  * A moved copy of a part (assembly paths, cam sweep) is keyed by the part's hash + the exact move.
  * A broken or half-written file is ignored and rewritten. Writes go to a temp file, then an atomic rename.
  * Every hit is counted and printed at the end of the run ("cache: N hits, M misses").

Switches: `--no-cache` on master_assembly, or the environment variable ARC_GATE_CACHE=0.
Release builds and CI set ARC_GATE_CACHE=0.

Files: <repo>/.cache/cad/gates/<salt>/<kind>.json  (gitignored).
"""

from __future__ import annotations

import hashlib
from collections import OrderedDict
import json
import os
import re
import tempfile
from pathlib import Path

SCHEMA = 1
REPO = Path(__file__).resolve().parents[3]
CACHE_ROOT = Path(os.environ.get("ARC_CACHE_DIR", REPO / ".cache")) / "cad" / "gates"


def _versions() -> str:
    parts = [f"schema{SCHEMA}"]
    try:
        import build123d
        parts.append(f"b3d{build123d.__version__}")
    except Exception:  # pragma: no cover
        parts.append("b3d?")
    try:
        import OCP
        parts.append(f"ocp{getattr(OCP, '__version__', '?')}")
    except Exception:  # pragma: no cover
        parts.append("ocp?")
    return "-".join(parts)


def enabled() -> bool:
    return os.environ.get("ARC_GATE_CACHE", "1").strip().lower() not in ("0", "off", "false", "no")


def disable() -> None:
    os.environ["ARC_GATE_CACHE"] = "0"


# --------------------------------------------------------------------------- shape fingerprint
_FLAGS = re.compile(rb"(?m)^[01]{7}$")
_FP: "OrderedDict[int, tuple[object, str]]" = OrderedDict()   # id(shape) -> (shape, fingerprint); the shape is held so the id stays valid
_FP_MAX = 4096                                                # moved copies are short-lived: keep the newest only


def shape_fingerprint(shape) -> str:
    """Hash of the shape's B-Rep text (geometry, topology, placement, tolerances). Meshes are left out."""
    hit = _FP.get(id(shape))
    if hit is not None and hit[0] is shape:
        return hit[1]
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_FormatVersion
    copy = BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape()      # no mesh
    tmpdir = Path(tempfile.gettempdir())
    fd, name = tempfile.mkstemp(suffix=".brep", dir=tmpdir)
    os.close(fd)
    try:
        BRepTools.Write_s(copy, name, False, False, TopTools_FormatVersion.TopTools_FormatVersion_VERSION_1)
        text = Path(name).read_bytes()
        # Each topology record carries 7 status bits (Checked, Free, ...) that flip when a validity check or a
        # mesh has run. They are bookkeeping, not geometry: blank them so the hash does not depend on gate order.
        text = _FLAGS.sub(b"0000000", text)
        digest = hashlib.sha256(text).hexdigest()[:24]
    finally:
        try:
            os.unlink(name)
        except OSError:
            pass
    _FP[id(shape)] = (shape, digest)
    while len(_FP) > _FP_MAX:
        _FP.popitem(last=False)
    return digest


_BB: "OrderedDict[int, tuple[object, object]]" = OrderedDict()


def bbox(shape):
    """shape.bounding_box() remembered for this run (OpenCascade's tight box is slow and the gates ask many times)."""
    hit = _BB.get(id(shape))
    if hit is not None and hit[0] is shape:
        return hit[1]
    bb = shape.bounding_box()
    _BB[id(shape)] = (shape, bb)
    while len(_BB) > _FP_MAX:
        _BB.popitem(last=False)
    return bb


def fingerprint_all(parts) -> None:
    """Fingerprint every part now, before any gate touches the shapes (gates add caches inside OpenCascade)."""
    for p in parts:
        shape_fingerprint(p.shape)


def tag(shape, extra: str = "") -> str:
    """Key text for a shape, optionally moved/rotated by something described in `extra`."""
    return shape_fingerprint(shape) + (f"@{extra}" if extra else "")


# --------------------------------------------------------------------------- the store
class _Store:
    def __init__(self) -> None:
        self.data: dict[str, dict[str, float]] = {}
        self.new: dict[str, dict[str, float]] = {}
        self.hits = 0
        self.misses = 0
        self.warnings: list[str] = []
        self.loaded: set[str] = set()

    def _path(self, kind: str) -> Path:
        return CACHE_ROOT / _versions() / f"{kind}.json"

    def _load(self, kind: str) -> None:
        if kind in self.loaded:
            return
        self.loaded.add(kind)
        self.data[kind] = self._read(kind) if enabled() else {}      # switched off: nothing is read from disk

    def _read(self, kind: str) -> dict[str, float]:
        path = self._path(kind)
        if not path.exists():
            return {}
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                raise ValueError("not a table")
            return {str(k): float(v) for k, v in raw.items()}
        except Exception as e:                      # corrupt, truncated, wrong type: start again
            self.warnings.append(f"cache file {path.name} unreadable ({type(e).__name__}); recomputing it")
            return {}

    def get(self, kind: str, key: str):
        self._load(kind)
        v = self.data[kind].get(key)
        if v is None:
            self.misses += 1
        else:
            self.hits += 1
        return v

    def put(self, kind: str, key: str, value: float) -> None:
        self._load(kind)
        self.data[kind][key] = value                  # also when switched off: the same pair is not measured twice in one run
        if enabled():
            self.new.setdefault(kind, {})[key] = value

    def save(self) -> None:
        """Merge what this run learned into the file on disk (other runs may have added theirs) and swap it in atomically."""
        if not enabled():
            return
        for kind, fresh in list(self.new.items()):
            if not fresh:
                continue
            path = self._path(kind)
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                merged = self._read(kind)
                merged.update(fresh)
                fd, tmp = tempfile.mkstemp(suffix=".tmp", dir=path.parent)
                with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
                    json.dump(merged, f, separators=(",", ":"), sort_keys=True)
                last = None
                for _ in range(20):                 # Windows refuses a rename while another process reads the file
                    try:
                        os.replace(tmp, path)
                        last = None
                        break
                    except OSError as e:
                        last = e
                        import time
                        time.sleep(0.1)
                if last is not None:
                    os.unlink(tmp)
                    self.warnings.append(f"could not write {path.name}: {last}")
                else:
                    self.data[kind] = merged
                    self.new[kind] = {}
            except OSError as e:
                self.warnings.append(f"could not write {path.name}: {e}")

    def summary(self) -> str:
        if not enabled():
            return (f"cache: OFF (nothing read from or written to disk; every answer measured in this run; "
                    f"{self.hits} repeats of the same pair reused, {self.misses} measured)")
        return f"cache: {self.hits} hits, {self.misses} misses"

    def reset_counters(self) -> None:
        self.hits = 0
        self.misses = 0
        self.warnings = []


STORE = _Store()


# --------------------------------------------------------------------------- cached OpenCascade calls
def _pair(a: str, b: str) -> str:
    return "|".join(sorted((a, b)))


def distance(a, b, a_extra: str = "", b_extra: str = "") -> float:
    """B-Rep minimum distance a <-> b in mm (symmetric, so the pair is stored unordered)."""
    key = _pair(tag(a, a_extra), tag(b, b_extra))
    v = STORE.get("dist", key)
    if v is None:
        v = float(a.distance_to(b))
        STORE.put("dist", key, v)
    return v


def common_volume(a, b, a_extra: str = "", b_extra: str = "", a_key: str | None = None) -> float:
    """Volume of a & b in mm^3. The operand order is part of the key: OpenCascade is not exactly symmetric.
    `a_key` names a MOVED copy of a part as (fingerprint of the original + the exact move). OpenCascade nudges
    the tolerances of shapes it has combined, so a copy made after a skipped boolean would hash differently
    from one made after a real one; naming the move avoids that."""
    key = f"{a_key or tag(a, a_extra)}|{tag(b, b_extra)}"
    v = STORE.get("common", key)
    if v is None:
        c = a & b
        v = float(sum(s.volume for s in c.solids())) if c is not None else 0.0
        STORE.put("common", key, v)
    return v


# --------------------------------------------------------------------------- parallel prefetch of distances
_W_CACHE: dict[str, object] = {}


def _worker_distance(job):
    """Runs in a worker process: read two B-Rep files, return (key, distance). Reads are kept for the next job."""
    key, fa, fb = job
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.TopoDS import TopoDS_Shape
    from build123d import Shape

    def load(f):
        if f not in _W_CACHE:
            if len(_W_CACHE) > 24:
                _W_CACHE.clear()
            s, b = TopoDS_Shape(), BRep_Builder()
            BRepTools.Read_s(s, f, b)
            _W_CACHE[f] = Shape.cast(s)
        return _W_CACHE[f]

    return key, float(load(fa).distance_to(load(fb)))


def workers_default() -> int:
    """Each worker holds a few hundred MB of OpenCascade state: stay well inside 10 GB."""
    try:
        return max(1, int(os.environ["ARC_GATE_WORKERS"]))
    except (KeyError, ValueError):
        return max(1, min(4, (os.cpu_count() or 2) - 2))


def prefetch_distances(pairs, workers: int | None = None) -> int:
    """Compute, in parallel, every distance in `pairs` [(shape_a, shape_b)] that is not cached yet, and store it.
    The answer is the same OpenCascade call as in-process, on the shape re-read from its B-Rep text.
    Returns how many were computed. With workers == 1 it does nothing: the gate computes in place. With the cache off
    the answers are kept for this run only."""
    workers = workers_default() if workers is None else workers
    if workers <= 1:
        return 0
    STORE._load("dist")
    todo, seen = [], set()
    for a, b in pairs:
        key = _pair(tag(a), tag(b))
        if key in STORE.data["dist"] or key in seen:
            continue
        seen.add(key)
        todo.append((key, a, b))
    if len(todo) < 4:
        return 0
    import concurrent.futures as cf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_FormatVersion
    tmpbase = Path(tempfile.gettempdir())
    with tempfile.TemporaryDirectory(dir=tmpbase) as d:
        files: dict[str, str] = {}

        def dump(shape) -> str:
            t = tag(shape)
            if t not in files:
                f = str(Path(d) / f"{len(files)}.brep")
                c = BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape()
                BRepTools.Write_s(c, f, False, False, TopTools_FormatVersion.TopTools_FormatVersion_VERSION_1)
                files[t] = f
            return files[t]

        jobs = [(key, dump(a), dump(b)) for key, a, b in todo]
        # group by first file so a worker re-uses what it has already read
        jobs.sort(key=lambda j: (j[1], j[2]))
        done = 0
        with cf.ProcessPoolExecutor(max_workers=workers) as ex:
            for key, dist in ex.map(_worker_distance, jobs, chunksize=4):
                STORE.put("dist", key, dist)
                done += 1
    STORE.save()
    return done
