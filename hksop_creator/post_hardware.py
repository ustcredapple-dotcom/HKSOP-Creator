"""Recover nominal post fasteners from the assembled, oriented CAD surfaces.

Bore intervals exclude drill tips. All distances are millimetres. The board
interface is a seating reference only: its thread depth and free space remain
unknown without the specific board. No new hardware is added to the BOM.
"""

import math
from collections import Counter
from dataclasses import dataclass
from functools import cache

# Numeric tolerances for imported analytic surfaces, not part tolerances.
_EPS = 0.003
_UP = (0.0, 0.0, 1.0)
_POST = (
    "custom-post-metric-",
    "custom-small-post-",
    "custom-rotpost-",
    "xbk-existing-standard-post-",
    "it399-motor2-post-",
    "custom-p08-mt-am1-post-",
)
_FRAME = (
    "custom-periscope-straight-",
    "custom-periscope-turn90-",
    "custom-laser308-periscope-base",
    "custom-periscope-25s4-",
    "custom-fc75-b-",
    "custom-f1xs-b-",
    "custom-suruga-xyz-base-",
    "32-XYZ-B_",
    "custom-txb-",
    "it75-reused-mtl1-b-",
    "LS30-B",
    "LS35E-B",
    "PT1-B",
    "custom-xbk-b01-",
)


def _at(point, direction, distance):
    return tuple(x + distance * u for x, u in zip(point, direction, strict=True))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def _near(a, b):
    return abs(a - b) <= _EPS


def _parallel(a, b):
    return abs(_dot(a, b)) > 1 - 5e-9


@dataclass(frozen=True)
class _Hole:
    axis: tuple
    start: tuple
    end: tuple
    r: float
    arc: float

    def along(self, axis):
        if _dot(self.axis, axis) < 0:
            return _Hole(axis, self.end, self.start, self.r, self.arc)
        return self

    @property
    def depth(self):
        return math.dist(self.start, self.end)


def _features(shape):
    """Read the finite interior cylinders and axial plane locations in world space."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS

    from hksop_creator import cad

    face_type = getattr(TopoDS, "Face", None) or TopoDS.Face_s
    holes, planes, bevels = [], [], []
    for face in cad.shapes(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(face_type(face))
        if surface.GetType() == GeomAbs_Plane:
            plane = surface.Plane()
            planes.append((plane.Location().Coord(), plane.Axis().Direction().Coord()))
        elif surface.GetType() == GeomAbs_Cone and face.Orientation() == TopAbs_REVERSED:
            cone = surface.Cone()
            angle = cone.SemiAngle()
            if abs(abs(angle) - math.pi / 4) > 1e-5:
                continue
            ends = []
            for v in (surface.FirstVParameter(), surface.LastVParameter()):
                radius = cone.RefRadius() + v * math.sin(angle)
                at = _at(
                    cone.Location().Coord(), cone.Axis().Direction().Coord(), v * math.cos(angle)
                )
                ends.append((radius, at))
            (small, inside), (large, outside) = sorted(ends)
            if 2 <= small <= 4.6 and _near(large - small, 0.3):
                bevels.append((small, inside, outside))
        elif surface.GetType() == GeomAbs_Cylinder and face.Orientation() == TopAbs_REVERSED:
            cyl = surface.Cylinder()
            if not 0.95 <= cyl.Radius() <= 6.1:
                continue
            u, pt = cyl.Axis().Direction().Coord(), cyl.Location().Coord()
            holes.append(
                _Hole(
                    u,
                    _at(pt, u, surface.FirstVParameter()),
                    _at(pt, u, surface.LastVParameter()),
                    cyl.Radius(),
                    surface.LastUParameter() - surface.FirstUParameter(),
                )
            )
    # A real entrance bevel can continue a clearance slot. Do not count a
    # drill tip or chamfer towards thread engagement or pin insertion depth.
    for r, inside, outside in bevels:
        for i, h in enumerate(holes):
            if not _near(r, h.r) or _near(h.r, 3.2):
                continue
            if math.dist(h.start, inside) <= _EPS and _near(
                math.dist(h.end, outside), h.depth + 0.3
            ):
                holes[i] = _Hole(h.axis, outside, h.end, h.r, h.arc)
            elif math.dist(h.end, inside) <= _EPS and _near(
                math.dist(h.start, outside), h.depth + 0.3
            ):
                holes[i] = _Hole(h.axis, h.start, outside, h.r, h.arc)
    return holes, planes


def _axial(features, axis):
    return [h.along(axis) for h in features[0] if _parallel(h.axis, axis)]


def _post(features):
    """Orient from the foot to the end with the pin sockets, including wall mounts."""
    holes, planes = features
    pins = [h for h in holes if _near(h.r, 1.005) and _near(h.depth, 4.2)]
    feet = [h for h in holes if _near(h.r, 3.2) and h.arc > 6.27]
    if len(pins) < 2 or not feet:
        return None
    u = feet[0].axis
    if any(not _parallel(h.axis, u) for h in feet + pins):
        return None
    if _dot(u, pins[0].start) + _dot(u, pins[0].end) < (
        _dot(u, feet[0].start) + _dot(u, feet[0].end)
    ):
        u = tuple(-e for e in u)
    levels = sorted(_dot(u, p) for p, n in planes if _parallel(n, u))
    if len(levels) < 3:
        return None
    lo, top = levels[0], levels[-1]
    # C0.3 foot chamfers shorten the cylindrical wall by 0.3 at each end.
    seats = [v for v in levels if _near(v - lo, 4) or _near(v - lo, 6)]
    for seat in seats:
        if all(
            _near(_dot(f.start, u) - lo, seat - _dot(f.end, u))
            and any(_near(_dot(f.start, u) - lo, t) for t in (0, 0.3))
            for f in (h.along(u) for h in feet)
        ) and all(_near(_dot(h.along(u).end, u), top) for h in pins):
            return u, lo, seat, top
    return None


def _on_segment(p, a, b):
    ab = tuple(v - x for x, v in zip(a, b, strict=True))
    d = _dot(ab, ab)
    if d < _EPS**2:
        return False
    k = (_dot(p, ab) - _dot(a, ab)) / d
    # Imported endpoints can round just beyond 0 or 1 on a rotated slot.
    # Limit the accepted error to the distance from the finite segment.
    return math.dist(_at(a, ab, min(1.0, max(0.0, k))), p) <= _EPS


def _bores_at(holes, pt, rmin, rmax):
    """Match a round bore or the line joining both semicircles of one slot."""
    arcs = [h for h in holes if rmin <= h.r <= rmax]
    for i, h in enumerate(arcs):
        if h.arc > 6.27 and math.dist(h.start, pt) <= _EPS:
            yield h
        if abs(h.arc - math.pi) > 1e-4:
            continue
        for q in arcs[i + 1 :]:
            if (
                abs(q.arc - math.pi) <= 1e-4
                and _near(h.r, q.r)
                and _near(h.depth, q.depth)
                and _on_segment(pt, h.start, q.start)
            ):
                yield h


def _head_clear(shape, pt, axis, spec):
    # A merged counterbore can consist of several partial cylindrical walls.
    # Check actual clearance instead of inferring a full opening from one arc.
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    from hksop_creator import cad

    head = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(*pt), gp_Dir(*axis)), spec["head_diameter"] / 2, spec["head_height"]
    ).Shape()
    test = BRepAlgoAPI_Common(head, shape)
    return test.IsDone() and abs(cad.volume(test.Shape())) < 1e-6


def _seat(holes, pt, axis, spec, shape):
    """Find the shoulder shared by a clearance bore and a head recess."""
    for through in _bores_at(holes, pt, 2.05, 2.35):
        seat = _at(pt, axis, through.depth)
        for recess in _bores_at(holes, seat, spec["head_diameter"] / 2, 4.6):
            if recess.depth + _EPS >= spec["head_height"]:
                return through.depth
        if any(
            3.5 <= b.r <= 4.6
            and math.dist(b.start, seat) <= _EPS
            and b.depth + _EPS >= spec["head_height"]
            and b.arc > math.pi * 0.9
            for b in holes
        ) and _head_clear(shape, seat, axis, spec):
            return through.depth
    return None


def _shim_path(pt, radius, axis, neighbors, features):
    """Walk only contiguous, registered PS25 shims with a matching through bore."""
    chain = []
    while True:
        matches = []
        for name in neighbors(pt):
            iris = _key(name).startswith("new-iris-adapter-1_") and _near(radius, 2.15)
            if name in chain or not (iris or _key(name).startswith(("custom-ps25-", "ps25-"))):
                continue
            data = features(name)
            levels = [_dot(p, axis) for p, n in data[1] if _parallel(n, axis)]
            if not levels:
                continue
            for hole in _axial(data, axis):
                if (
                    hole.arc > 6.27
                    and _near(hole.r, radius)
                    and math.dist(pt, hole.start) <= _EPS
                    and (_near(hole.depth, max(levels) - min(levels)) or iris)
                ):
                    matches.append((name, hole.end))
        if not matches:
            return pt, chain
        if len(matches) > 1:
            return None, []
        name, pt = matches[0]
        chain.append(name)


def _key(name):
    # kit_build labels target solids with their zero-padded index.
    return name.partition("_")[2] if name[:4].isdigit() else name


def _touches(bounds, point, radius):
    return all(bounds[i] - radius <= x <= bounds[i + 3] + radius for i, x in enumerate(point))


def _rounded(x):
    return [round(v, 9) for v in x]


def _board_holes(name, data):
    """Read a base plate's through bores and their actual counterbore shoulders."""
    holes = _axial(data, _UP)
    levels = [p[2] for p, n in data[1] if _parallel(n, _UP)]
    if not levels:
        return []
    lo, hi = min(levels), max(levels)
    result = []
    for h in holes:
        if not _near(h.r, 3.2) or h.arc < 6.27:
            continue
        if not any(_near(h.start[2] - lo, c) for c in (0, 0.25, 0.3)):
            continue
        seats = [
            b
            for b in holes
            if _near(b.r, 5.625)
            and b.arc > 6.27
            and h.end[2] + 6 <= b.end[2] + 0.3 + _EPS
            and math.dist(h.end, b.start) <= _EPS
        ]
        if len(seats) == 1:
            seat = h.end[2]
        elif _key(name).startswith("LS35E-B") and _near(h.end[2], hi - 0.25):
            seat = hi
        else:
            continue
        result.append(((*h.start[:2], lo), seat - lo, None, math.inf))
    return result


_CAMERA_BASE = ("custom-35-hq-b-r2_", "custom-36-a65-b-r2_")
_CAMERA_TRAY = ("custom-35-hq-c-r2_", "custom-36-a65-c-r2_")


def _cap_preference(adapter, keys):
    """Separate known column-side items from the clamp and holder BOM lines."""
    steps = (
        (_CAMERA_BASE, "new-hardware-f0579b934c7c"),
        (("custom-mcve05-",), "v7-iso4762-m4x12"),
        (("custom-periscope-mirror-adapter10c-",), "periscope-m4x14-screw"),
        (("custom-wpc2-", "custom-13_"), "hardware-h2-r3-m4x20"),
        (("custom-p20-l-", "custom-qp1b-"), "new-hardware-f0579b934c7c"),
        (("custom-bdp-a1-",), "new-hardware-1d23c1ca342d"),
        (
            (
                "custom-waveplate-single-05-",
                "custom-waveplate-double-05-",
                "custom-fc-mft-r3-",
                "custom-fc-kz-r3-",
            ),
            "new-hardware-1d23c1ca342d",
        ),
    )
    for group, selector in steps:
        if _key(adapter).startswith(group):
            return [selector] if selector in keys else []
    return [k for k in keys if k.startswith("metric-m1-post-")] or keys


def plan(doc, parts, remaining, specs):
    """Return BOM-limited placements and review notes. Do not mutate the caller's data."""
    qty = Counter(remaining)
    requests, issues = [], []
    board_candidates = []
    extents = [row["bounds_mm"][2] for row in doc.get("targets", []) if row.get("bounds_mm")]
    floor = min(extents, default=0.0)
    posts = [k for k in parts if _key(k).startswith(_POST)]
    frames = [k for k in parts if _key(k).startswith(_FRAME)]
    washer_key = "hardware-iso7089-m4"
    washer = specs.get(washer_key, {})
    specs = {
        k: v
        for k, v in specs.items()
        if qty[k] > 0
        and v.get("length", 0) > 0
        and (
            v.get("shape") == "dowel"
            or (v.get("head_height", 0) > 0 and v.get("head_diameter", 0) > 0)
        )
    }
    # Explicitly keep motor clamp screws and unrelated M6 trial sizes out of this pool.
    m6 = [
        k
        for k, v in specs.items()
        if v.get("shape") == "cap"
        and v.get("diameter") == 6
        and k.startswith(
            (
                "hardware-iso4762-",
                "periscope-",
                "v7-iso4762-",
                "new-r3-hardware-",
                "hardware-txyfixed-",
                "hardware-r6-",
                "hardware-xbk-iso4762-",
            )
        )
    ]
    pins = [k for k, v in specs.items() if v.get("shape") == "dowel" and v.get("diameter") == 2]
    m4 = [
        k
        for k, v in specs.items()
        if v.get("shape") == "cap"
        and v.get("diameter") == 4
        and k.startswith(
            (
                "metric-m1-post-",
                "periscope-",
                "new-hardware-",
                "new-r3-hardware-",
                "v7-iso4762-",
                "new-slm-m4",
                "ls75-",
                "hardware-iso4762-",
                "right532-pcaod-",
            )
        )
    ]

    if doc.get("id", "").startswith(
        ("fixed-dichroic-", "periscope-fixed-25s4-", "waveplate-centered-dual-")
    ):
        if "hardware-h2-r3-m4x20" in specs:
            m4.append("hardware-h2-r3-m4x20")

    @cache
    def features(name):
        return _features(parts[name])

    def neighbors(pt):
        for name in parts:
            if name in posts or not _key(name).startswith(
                (
                    "custom-",
                    "new-",
                    "it399-",
                    "ps25-",
                    "servo-pd-ug01-",
                    "servo-detector-sg01-",
                    "LS30-T",
                    "LS35E-T",
                    "PT1-T",
                    "MT1-T",
                )
            ):
                continue
            prefix = name.partition("_")[0]
            if prefix.isdigit() and int(prefix) < len(doc.get("targets", [])):
                box = doc["targets"][int(prefix)].get("bounds_mm")
                if box and not _touches(box, pt, 0.5):
                    continue
            yield name

    def add(key, tip, axis, hosts, note):
        if qty[key] <= 0:
            return
        qty[key] -= 1
        requests.append(
            dict(id=key, base=_rounded(tip), axis=_rounded(axis), hosts=hosts, note=note)
        )

    def blocked(host, why):
        item = dict(host=host, reason=why)
        if item not in issues:
            issues.append(item)

    def feet(name, axis, candidates, *, fork=False):
        if not candidates:
            return
        valid = []
        for base, grip, host, depth in candidates:
            if host is None and not (
                _dot(axis, _UP) > 1 - 5e-9 and (_near(base[2], 0) or _near(base[2], floor) or fork)
            ):
                blocked(name, "底脚未找到同轴接收孔，也不在台面基准上。")
                return
            valid.append((base, grip, host, depth))
        if not valid:
            return
        keys = [
            k
            for k in m6
            if qty[k] >= len(valid)
            and all(0 < specs[k]["length"] - g <= d + _EPS for _, g, _, d in valid)
        ]
        if _key(name).startswith("it75-reused-mtl1-b-"):
            keys = [k for k in keys if k == "hardware-txyfixed-iso4762-m6x20"]
        elif _key(name).startswith("custom-txb-"):
            keys = [k for k in keys if k == "hardware-r6-iso4762-m6x16"]
        elif _key(name).startswith("custom-suruga-xyz-base-"):
            keys = [k for k in keys if k == "hardware-iso4762-m6x16"]
        elif doc.get("id") == "suruga-xyz-post25-left-r2" and name in posts:
            keys = [k for k in keys if k == "hardware-iso4762-m6x12"]
        if len(keys) != 1:
            if not keys and any(k not in specs and "m6" in k.lower() for k in qty):
                board_candidates.extend(
                    dict(
                        host=name,
                        point=_rounded(b),
                        grip_mm=round(g, 6),
                        axis=_rounded(axis),
                        condition="按母板可用孔、有效牙深及背面净空选长，不计已装。",
                    )
                    for b, g, host, _ in valid
                    if host is None
                )
            blocked(name, "M6 规格、数量或接收深度不足以唯一核定整组。")
            return
        key = keys[0]
        for base, grip, host, _ in valid:
            length = specs[key]["length"] - grip
            note = (
                f"底脚与支承的 Ø5 孔同轴，名义旋入 {length:g} mm。"
                if host
                else f"底面至承压面 {grip:g} mm，伸出台面 {length:g} mm，板厚与有效牙深待核。"
            )
            add(key, _at(base, axis, -length), axis, [name, host] if host else [name], note)

    unknown_board = any(k not in specs and "m6" in k.lower() for k in qty)
    if posts and unknown_board:
        blocked("M6", "存在未定长度或规格的 M6 紧固件，不能假设板厚或牙深。")

    for name in posts:
        if not (m6 or m4 or pins or unknown_board):
            break
        if _key(name).startswith("custom-small-post-"):
            # The LBC1 fork seats above a locating peg. Its closed end, not
            # the bottom of the peg, defines the support and fastening axis.
            slots = [
                h
                for h in _axial(features(name), _UP)
                if _near(h.r, 3.2) and _near(h.depth, 4) and _near(h.arc, math.pi)
            ]
            if len(slots) == 1 and doc.get("id", "").startswith("lbtek-lbc1-h62p5-smallpost"):
                feet(name, _UP, [(slots[0].start, slots[0].depth, None, math.inf)], fork=True)
            else:
                blocked(name, "小柱叉槽未确定唯一夹持位置。")
            continue
        frame = _post(features(name))
        if frame is None:
            blocked(name, "未识别封闭的柱脚孔组和柱顶基准。")
            continue
        axis, lo, seat, top = frame
        holes = _axial(features(name), axis)
        feet_group = []
        matched_pins, matched_caps = [], []
        for h in holes:
            if _near(h.r, 3.2) and h.arc > 6.27 and (m6 or unknown_board):
                base = _at(h.start, axis, lo - _dot(axis, h.start))
                support = [
                    (near, b.depth)
                    for near in neighbors(base)
                    for b in _axial(features(near), axis)
                    if _near(b.r, 2.5) and b.arc > 6.27 and math.dist(base, b.end) <= _EPS
                ]
                if len(support) > 1:
                    blocked(name, "柱脚有多个同轴支承件，无法确定接收孔。")
                elif len(support) == 1:
                    host, depth = support[0]
                    feet_group.append((base, seat - lo, host, depth))
                elif not support:
                    feet_group.append((base, seat - lo, None, math.inf))
                continue
            if not _near(_dot(h.end, axis), top) or h.arc < 6.27:
                continue
            is_pin = _near(h.r, 1.005) and bool(pins)
            is_screw = _near(h.r, 1.65) and bool(m4)
            if not (is_pin or is_screw):
                continue
            pt, shims = _shim_path(h.end, 1.005 if is_pin else 2.15, axis, neighbors, features)
            if pt is None:
                blocked(name, "垫片位置存在冲突。")
                continue
            stack = math.dist(pt, h.end)
            for near in neighbors(pt):
                if _key(near).startswith(("custom-ps25-", "ps25-")):
                    continue
                other = _axial(features(near), axis)
                if is_pin:
                    for b in other:
                        if _near(b.r, 1.005) and b.arc > math.pi and math.dist(b.start, pt) <= _EPS:
                            matched_pins.append((h.end, near, min(h.depth, b.depth), stack, shims))
                if is_screw:
                    for key in m4:
                        s = specs[key]
                        if _key(near).startswith(_CAMERA_BASE):
                            # The R2 tray clears a screw preinstalled through
                            # the four millimetre base into the offset hole.
                            grip = next(
                                (
                                    hole.depth
                                    for hole in other
                                    if _near(hole.r, 2.15)
                                    and _near(hole.depth, 4)
                                    and math.dist(hole.start, pt) <= _EPS
                                    and any(
                                        _near(b.r, 4.125)
                                        and b.depth >= s["head_height"]
                                        and math.dist(hole.end, b.start) <= _EPS
                                        for tray in neighbors(hole.end)
                                        if _key(tray).startswith(_CAMERA_TRAY)
                                        for b in _axial(features(tray), axis)
                                    )
                                ),
                                None,
                            )
                        elif _key(near).startswith("custom-v7-2a_"):
                            # V7 two-inch: 6.4 clearance opening and a separate
                            # 0.8 mm washer on the shoulder. The hardware is M4.
                            if not (
                                key == "v7-iso4762-m4x16"
                                and qty[washer_key] > 0
                                and washer.get("shape") == "washer"
                                and (
                                    washer.get("outer_diameter"),
                                    washer.get("bore"),
                                    washer.get("height"),
                                )
                                == (9, 4.3, 0.8)
                            ):
                                continue
                            grip = next(
                                (
                                    stem.depth + washer["height"]
                                    for stem in other
                                    if _near(stem.r, 3.2)
                                    and math.dist(stem.start, pt) <= _EPS
                                    and _near(stem.depth, 8.2)
                                    and any(
                                        _near(b.r, 5.625)
                                        and math.dist(b.start, stem.end) <= _EPS
                                        and b.depth >= s["head_height"] + washer["height"]
                                        for b in other
                                    )
                                ),
                                None,
                            )
                        else:
                            grip = _seat(other, pt, axis, s, parts[near])
                        if grip:
                            grip += stack
                        if grip and 0 < s["length"] - grip <= h.depth + _EPS:
                            matched_caps.append((h.end, near, grip, key, shims))
        feet(name, axis, feet_group)
        if pins and len(matched_pins) == 2 and matched_pins[0][1] == matched_pins[1][1]:
            adapter = _key(matched_pins[0][1])
            if adapter.startswith(_CAMERA_BASE):
                # Only the front through pair continues into the two Ø2.01
                # blind bores in the tray. Rear pins end flush with the base.
                through = [_at(p[0], axis, 4) for p in matched_pins]
                trays = [
                    tray
                    for tray in neighbors(through[0])
                    if _key(tray).startswith(_CAMERA_TRAY)
                    and all(
                        any(
                            _near(b.r, 1.005) and b.depth >= 2 and math.dist(b.start, end) <= _EPS
                            for b in _axial(features(tray), axis)
                        )
                        for end in through
                    )
                ]
                key = "hardware-dowel-d2x10" if trays else "new-hardware-ff9fb49c865c"
                if (
                    key in pins
                    and qty[key] >= 2
                    and len(trays) <= 1
                    and all(_near(m[2], 4) for m in matched_pins)
                ):
                    for pt, near, *_ in matched_pins:
                        add(
                            key,
                            _at(pt, axis, -4),
                            axis,
                            [name, near, *trays],
                            "前销入柱4、贯穿底座4、入托板2 mm。"
                            if trays
                            else "后销入柱4、底座4 mm。",
                        )
                else:
                    blocked(name, "未能确认相机前后两种销长。")
            elif adapter.startswith(("custom-pcf-b01-", "custom-yxra40-")):
                choices = [k for k in pins if _near(specs[k]["length"], 6) and qty[k] >= 2]
                if len(choices) == 1 and all(_near(m[2], 2.5) for m in matched_pins):
                    for pt, near, *_ in matched_pins:
                        add(
                            choices[0],
                            _at(pt, axis, -4),
                            axis,
                            [name, near],
                            "柱孔深4.2，板孔深2.5，按柱入4、板入2 mm 复核。",
                        )
                else:
                    blocked(name, "未能确认短盲孔的定位销插深。")
            else:
                allowed = [
                    k
                    for k in pins
                    if qty[k] >= 2
                    and all(
                        0 < (specs[k]["length"] - stack) / 2 <= depth + _EPS
                        for _, _, depth, stack, _ in matched_pins
                    )
                ]
                preferred = [
                    k
                    for k in allowed
                    if k.startswith("metric-m1-post-pin-") or k == "periscope-d2x8-pin"
                ]
                # The 8 mm dowel belongs to the pair of 4.2 mm blind sockets.
                # The shorter pin in the same assembly belongs to the holder.
                if not preferred and all(_near(depth, 4.2) for _, _, depth, _, _ in matched_pins):
                    preferred = [
                        k for k in allowed if k in ("v7-pin-d2x8", "new-hardware-ff9fb49c865c")
                    ]
                if _key(matched_pins[0][1]).startswith("custom-30-obj-"):
                    preferred = [
                        k for k in allowed if k in ("new-hardware-d56c7b8035c3", "v7-pin-d2x6")
                    ]
                choices = preferred or allowed
                if len(choices) == 1:
                    key = choices[0]
                    for pt, near, _, stack, shims in matched_pins:
                        d = (specs[key]["length"] - stack) / 2
                        add(
                            key,
                            _at(pt, axis, -d),
                            axis,
                            [name, *shims, near],
                            f"柱顶双孔与转接件同轴，按两侧各插入 {d:g} mm 复核。",
                        )
                else:
                    blocked(name, "定位销尺寸或数量不唯一，未指定插深。")
        elif pins:
            blocked(name, "未找到唯一成对的柱顶销孔。")
        if m4 and matched_caps:
            options = [k for k in m4 if qty[k] and any(c[3] == k for c in matched_caps)]
            keys = _cap_preference(matched_caps[0][1], options)
            if len(keys) != 1:
                blocked(name, "多种 M4 长度均可入孔，未确认柱侧用件。")
                continue
            key = keys[0]
            seats = [c for c in matched_caps if c[3] == key]
            if len(seats) > qty[key] or len(set(c[1] for c in seats)) > 1:
                blocked(name, "可用孔位不唯一，或 M4 数量不足。")
                continue
            for pt, near, grip, _, shims in seats:
                d = specs[key]["length"] - grip
                if _key(near).startswith("custom-v7-2a_"):
                    if not qty[washer_key]:
                        blocked(name, "V7 两英寸转接座缺 M4 平垫。")
                        continue
                    add(
                        washer_key,
                        _at(pt, axis, grip - washer["height"]),
                        axis,
                        [near],
                        "Ø4.3/Ø9×0.8 平垫贴合 Ø11.25 沉孔底，覆盖 Ø6.4 通孔。",
                    )
                add(
                    key,
                    _at(pt, axis, -d),
                    axis,
                    [name, *shims, near],
                    f"配对沉孔与柱顶 Ø3.3 底孔同轴，承压厚度 {grip:g} mm，名义旋入 {d:g} mm。",
                )
        elif m4:
            blocked(name, "未识别 M4 沉孔、通孔与柱顶底孔的完整配对。")

    for name in frames:
        if not any(qty[k] for k in m6):
            break
        if _key(name).startswith(("LS30-B", "PT1-B")) and posts:
            # The stage module is bought separately. These BOM lines
            # belong to the post seated on its moving top plate.
            continue
        feet(name, _UP, _board_holes(name, features(name)))
    return requests, dict(
        posts=len(posts),
        placements=len(requests),
        unresolved=issues,
        board_candidates=board_candidates,
    )
