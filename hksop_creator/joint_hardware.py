"""Nominal internal joints inferred from registered B-reps and remaining BOM counts.

A candidate needs two distinct members. A diameter alone never establishes a joint.
Tapped holes are represented by the drill cylinder in these files. Keep that host
identified for the separate interference audit. No thread engagement is certified.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from math import pi

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_REVERSED
from OCP.TopoDS import TopoDS

from hksop_creator import cad

_FACE = getattr(TopoDS, "Face", None) or TopoDS.Face_s
_DRILL = {2: 1.6, 2.5: 2.05, 3: 2.5, 4: 3.3, 6: 5.0}
# Registration precision for nominal centerlines, not a machining tolerance.
_XY = 0.025


@dataclass(eq=False)
class Hole:
    part: str
    member: tuple
    origin: np.ndarray
    axis: np.ndarray
    lo: float
    hi: float
    diameter: float
    angle: float
    slot: bool = False

    def point(self, t):
        return self.origin + self.axis * t

    @property
    def length(self):
        return self.hi - self.lo

    def reverse(self):
        return replace(self, axis=-self.axis, lo=-self.hi, hi=-self.lo)


def _frame(z):
    x = np.cross(z, np.eye(3)[np.argmin(abs(z))])
    x /= np.linalg.norm(x)
    return x, np.cross(z, x)


def _features(name, shape, member):
    """Merge split cylindrical faces. A semicircle alone is not a hole."""
    holes, planes = {}, []
    for face in cad.shapes(shape, TopAbs_FACE):
        f = _FACE(face)
        s = BRepAdaptor_Surface(f, True)
        if s.GetType() == GeomAbs_Plane:
            pl = s.Plane()
            normal = np.array(pl.Axis().Direction().Coord())
            if f.Orientation() == TopAbs_REVERSED:
                normal *= -1
            planes.append((normal, np.array(pl.Location().Coord()), f))
            continue
        if s.GetType() != GeomAbs_Cylinder or f.Orientation() != TopAbs_REVERSED:
            continue
        c = s.Cylinder()
        dia = 2 * c.Radius()
        if not 1.4 <= dia <= 13:
            continue
        z = np.array(c.Axis().Direction().Coord())
        a = np.array(c.Location().Coord())
        lo, hi = s.FirstVParameter() + a @ z, s.LastVParameter() + a @ z
        if hi - lo < .18:
            continue
        # Avoid sign flips at diagonal axes when two components have equal magnitude.
        if z[np.argmax(np.round(abs(z), 4))] < 0:
            z, lo, hi = -z, -hi, -lo
        a = a - (a @ z) * z
        key = tuple(np.round([*a, *z, lo, hi, dia], 5))
        if key not in holes:
            holes[key] = Hole(name, member, a, z, lo, hi, dia, 0.)
        holes[key].angle += s.LastUParameter() - s.FirstUParameter()
    # Imported cylindrical faces can be split at a seam. At an asymmetric
    # entrance chamfer the two halves may have unequal axial bounds.
    joined = []
    for h in holes.values():
        if abs(h.angle - pi) <= .03:
            mate = next((q for q in joined if abs(q.angle - pi) <= .03
                         and abs(h.diameter - q.diameter) <= .002
                         and np.linalg.norm(q.axis - h.axis) < .00001
                         and np.linalg.norm(q.origin - h.origin) <= .003
                         and max(abs(q.lo - h.lo), abs(q.hi - h.hi)) <= .55
                         and min(q.hi, h.hi) - max(q.lo, h.lo) > .1), None)
            if mate is not None:
                mate.angle += h.angle
                mate.lo, mate.hi = min(h.lo, mate.lo), max(h.hi, mate.hi)
                continue
        joined.append(h)
    return joined, planes


def _face(planes, c, z, radius, *, slot=False):
    """Check opposing lands at a real plane. Allow the two open ends of a slot."""
    x, y = _frame(z)
    directions = [x, y]
    if slot:
        directions.extend(((x + y) / np.sqrt(2), (x - y) / np.sqrt(2)))
    probes = [gp_Pnt(*(c + radius * sign * v)) for v in directions for sign in (-1, 1)]
    hit = [False] * len(probes)
    for normal, p, face in planes:
        if normal @ z < .999999 or abs((c - p) @ z) > .018:
            continue
        hit = [yes or BRepClass_FaceClassifier(face, q, 1.e-5).State() in (TopAbs_IN, TopAbs_ON)
               for yes, q in zip(hit, probes)]
        if slot and any(a and b for a, b in zip(hit[::2], hit[1::2])):
            return True
        if not slot and sum(hit) >= 3:
            return True
    return False


def _locate(h, axis_hole, local):
    """Use the opposite member's round hole to locate within an obround slot."""
    z = axis_hole.axis
    if abs(h.axis @ z) < .999999:
        return None
    if h.axis @ z < 0:
        h = h.reverse()
    delta = axis_hole.origin - h.origin
    if np.linalg.norm(delta) <= _XY and h.angle > 1.8 * pi:
        return h
    if abs(h.angle - pi) > .03:
        return None
    for end in local:
        if end.part != h.part or abs(end.angle - pi) > .03:
            continue
        if abs(end.diameter - h.diameter) > .01 or end.axis @ z < .999999:
            continue
        if max(abs(h.lo - end.lo), abs(h.hi - end.hi)) > .55:
            continue
        line = end.origin - h.origin
        dist = np.linalg.norm(line)
        if not .05 < dist < 25:
            continue
        ratio = (delta @ line) / (dist * dist)
        if -.001 <= ratio <= 1.001 and np.linalg.norm(delta - ratio * line) < _XY:
            return replace(h, origin=axis_hole.origin, slot=True)
    return None


def _request(key, start, z, pair, note):
    return dict(id=key, base=np.round(start, 8).tolist(), axis=np.round(z, 11).tolist(),
                hosts=[h.part for h in pair], note=note)


def _pin(a, b, key, spec):
    d, length = spec["diameter"], spec["length"]
    if not all(d - .005 <= h.diameter <= d + .065 for h in (a, b)):
        return
    mt05 = any(h.member[0] in ("lbtek-mt-am05-purchased", "mt-am05s5") for h in (a, b))
    if (b.lo - a.hi > .04 and not mt05) or min(a.length, b.length) < d * .55:
        return
    # Pair of blind bores: leave end play at both bottoms. Shorter pin options
    # must not consume the deeper joint when it has its own length on the BOM.
    spare = b.hi - a.lo - length
    if not -.001 <= spare <= 1.55:
        return
    seam = (a.hi + b.lo) / 2
    if mt05:
        seam = a.hi if a.length > b.length else b.lo
    allowance = min(.2, max(0., spare / 2))
    start = min(b.hi - length - allowance, max(a.lo + allowance, seam - length / 2))
    if min(seam - start, start + length - seam) < .55 * d:
        return
    if length == 5 and mt05:
        # The half-inch carrier calls out 3.5 / 1.5 mm from the flat, not from
        # the top of the asymmetrical relief at the mouth of the fitted hole.
        start = a.hi - 3.5 if a.length > b.length else b.lo - 1.5
    if length == 6 and max(a.length, b.length) >= 4.65 and (mt05 or min(a.length, b.length) >= 1.47):
        # 10-C and UMA: 4.5 mm into the deep bore and 1.5 mm into the mount.
        start = a.hi - 4.5 if a.length > b.length else b.lo - 1.5
    if start < a.lo - .005 or start + length > b.hi + .005:
        return
    note = (f"同轴定位孔 Ø{a.diameter:g}/Ø{b.diameter:g}，名义分配 "
            f"{seam-start:.2f} / {start+length-seam:.2f} mm，核实销孔配合。")
    yield [_request(key, a.point(start), a.axis, (a, b), note)]


def _land(h, planes, radius):
    """Locate the true seat past an entry chamfer rather than at a drill edge."""
    offsets = sorted({float(p @ h.axis) for n, p, _ in planes
                      if n @ h.axis > .999999 and -.012 <= p @ h.axis - h.hi <= .65})
    for t in offsets:
        if _face(planes, h.point(t), h.axis, radius, slot=h.slot):
            return t
    return None


def _bore(h, local, spec):
    # Look at the shoulder on the exposed side of the clearance bore.
    for q in local:
        if q.diameter <= h.diameter + .01 or abs(q.axis @ h.axis) < .999999:
            continue
        t = q if h.axis @ q.axis > 0 else q.reverse()
        if abs(t.lo - h.hi) > .4 or np.linalg.norm(q.origin - h.origin) > _XY:
            continue
        if q.diameter + .005 < spec["head_diameter"]:
            return False
        return True
    return None


def _cap(a, b, key, spec, planes, local, washer=None):
    """a is the tapped member, b the clearance member. Positive Z points to the head."""
    d, length = spec["diameter"], spec["length"]
    if b.member[0] == "custom-bdp-s85-r1":
        # This face is covered by BDP-A1. Only the complete stack can take a bolt.
        return
    if key.startswith("periscope-m4x"):
        # In the split 308 frame the two M4x16s connect base to upright.
        # The M4x14s instead attach the optical mounts to 10-C or S45.
        frame_pair = all("laser308-periscope-" in h.member[0] for h in (a, b))
        if (length == 16) != frame_pair:
            return
    # Registered stack interfaces put M3x10 in the moving plate and M3x8
    # at the stationary face. The same lengths can also fit the opposite bores.
    if a.member[0].startswith("LS30-B") and b.member[0].startswith("lbtek-ls30-"):
        if length != 8:
            return
    if b.member[0].startswith("LS30-T") and a.member[0].startswith("lbtek-ls30-"):
        if length != 10:
            return
    if a.member[0] == "cmrm05s" and b.member[0].startswith("custom-waveplate-") and length != 10:
        return
    if b.member[0] == "lbtek-mt-am1-purchased" and "mt-am1-dual" in a.member[0] and length != 16:
        return
    # The flat and compact 1-inch fixed carriers use the 8 mm fastener.
    if b.member[0] == "mt-flf1s" and a.member[0].startswith("custom-uma1-") and length != 8:
        return
    if a.member[0].startswith("custom-xbk-b") and "ls35x" in b.member[0] and length != 5:
        return
    if b.member[0] == "mt-flf1s" and a.member[0].startswith("custom-dc1-") and length != 8:
        return
    if (b.member[0] == "mt-am1s5" and a.member[0] == "custom-uma1-r10"
            and key == "metric-m1-post-m4x14"):
        return
    photodiode = a.member[0] == "new-pd-vendor-1" and b.member[0] == "custom-bdp-a1-r4"
    arm = a.member[0].startswith("servo-pd-ug02-") and b.member[0] == "pd-module-37p3-r1"
    if photodiode:
        # DETS36 has a nominal 3.454 mm minor diameter. Its effective thread
        # depth is not published, so only the designated H3 screw is reviewed.
        if key != "new-hardware-f0579b934c7c" or abs(a.diameter - 3.454) > .005:
            return
    elif d not in _DRILL or abs(a.diameter - _DRILL[d]) > (.015 if d == 2.5 else .10):
        return
    if arm and (not washer or washer[0] != "servo-pd-m3-washer-0p5"
                or abs(a.length - 5.5) > .015 or abs(b.length - 1.6) > .015):
        return
    if a.member[0] == "custom-v7-2a" and b.member[0] == "v7-source-mt-am2":
        if key != "v7-iso4762-m4x12":
            return
        washer = None  # The 0.8 mm washer belongs under the post screw.
    if b.member[0] == "custom-bdp-a1-r4" and a.member[0] == "opm-12.5bs" and length != 16:
        return
    if not d + .05 <= b.diameter <= d + .72 or b.length < .6:
        return
    cb = _bore(b, local[b.part], spec)
    if cb is False:
        return
    outer = washer[1]["outer_diameter"] if washer else spec["head_diameter"]
    seat_at = _land(b, planes[b.part], (outer + b.diameter) / 4)
    if seat_at is None:
        return
    if "ls35x" in b.member[0] and cb is not True:
        # One LS35x mounting passage lacks a complete clearance counterbore.
        return
    seat = b.point(seat_at)
    extra = washer[1]["height"] if washer else 0.
    start = seat_at + extra - length
    depth = a.hi - start
    if depth < .65 * d:
        return
    if start < a.lo - .025:
        # Exit chamfer in the 1-inch D-mirror carrier: check its lower land.
        end = _land(a.reverse(), planes[a.part], d / 2 + .85)
        extension = .41 if arm else .025
        if end is None or start < -end - extension:
            return
    note = (f"Ø{b.diameter:g} 通孔与 Ø{a.diameter:g} 底孔同轴，"
            f"{'沉孔肩' if cb else '承压面'}至旋入端 {length:g} mm，"
            f"名义旋入 {depth:.2f} mm。底孔不证明牙型及有效牙深。")
    if b.member[0] == "custom-aa4s-r1" and a.member[0].startswith("aa-mt"):
        note += "计入 0.05 mm 导热界面层，待核压实厚度和散热。"
    if photodiode:
        note += "H3 采用 M4×10 候选，PD 有效牙深未实测。"
    if arm:
        note = "载臂 Ø2.5 通底孔与探测板 Ø3.6 同轴，1.6 mm 板配 0.5 mm 垫片，螺尾名义外露 0.4 mm。"
    items = [_request(key, b.point(start), b.axis, (a, b), note)]
    if washer:
        items.append(_request(washer[0], seat, b.axis, (a, b), "按同轴螺钉的头下承压面放置。"))
    yield items


def _clamp(a, b, key, spec, planes, local, nut, washer):
    """Slot on the bracket, shoulder on the mount, nut and washer outside the bracket."""
    d = spec["diameter"]
    if not (a.slot and not b.slot and d == 4 and spec["length"] == 20):
        return
    if not all(d + .1 <= h.diameter <= d + .6 for h in (a, b)):
        return
    if _bore(b, local[b.part], spec) is not True:
        return
    z = b.axis
    if not _face(planes[b.part], b.point(b.hi), z, (d + spec["head_diameter"]) / 4):
        return
    thickness = washer[1]["height"]
    outer = _land(a.reverse(), planes[a.part], (washer[1]["outer_diameter"] + a.diameter) / 4)
    if outer is None:
        return
    # Keep all three parts on the mount's measured bore axis. The bracket
    # can be slightly tilted relative to it. At the axis/land intersection
    # a centered washer would still penetrate the plane at its outer rim.
    # Project the rim radius onto the plane normal, then back along the bolt.
    radius = washer[1]["outer_diameter"] / 2
    tip = b.hi - spec["length"]
    shank_end = b.point(tip)
    contacts = []
    for normal, point, _ in planes[a.part]:
        cosine = -normal @ z
        if cosine < .999999 or abs((a.point(-outer) - point) @ normal) > .005:
            continue
        to_plane = (shank_end - point) @ normal / cosine
        rim = radius * np.linalg.norm(np.cross(normal, z)) / cosine
        contacts.append(to_plane - rim)
    if not contacts:
        return
    grip = min(contacts)
    engagement = grip - thickness
    if not nut[1]["height"] <= engagement <= nut[1]["height"] + d + .02:
        return
    # Avoid independent coordinate rounding at the nominal zero-clearance nut.
    hosts = [a.part, b.part]
    yield [
        dict(id=key, base=shank_end.tolist(), axis=z.tolist(), hosts=hosts,
             note="镜架内沉孔向外穿过侧板长槽，外侧垫圈与螺母夹紧。"),
        dict(id=washer[0], base=(shank_end + z * grip).tolist(), axis=(-z).tolist(), hosts=hosts,
             note="垫圈与螺杆同轴，按侧板实测外平面和垫圈外缘确定初始接触位置。"),
        dict(id=nut[0], base=(shank_end + z * engagement).tolist(), axis=(-z).tolist(),
             hosts=hosts, note="螺母与螺杆同轴并贴合垫圈外侧，六角扳手空间待核。"),
    ]


def _pairs(groups):
    for axes in groups.values():
        for original in axes:
            if original.angle < 1.8 * pi:
                continue
            for other in axes:
                if original.member == other.member:
                    continue
                if other.angle > 1.8 * pi and original.part > other.part:
                    continue
                if original.hi + .82 < other.lo or other.hi + .82 < original.lo:
                    continue
                if min(abs(original.hi - other.lo), abs(other.hi - original.lo)) > .82:
                    continue
                h = _locate(other, original, axes)
                if h is None:
                    continue
                a, b = sorted((original, h), key=lambda q: q.lo)
                if -.02 <= b.lo - a.hi <= .82:
                    yield a, b


def _touching_pad(a, b, c, radius, planes):
    def landing(h, z):
        return [face for n, p, face in planes[h.part]
                if n @ z > .999999 and abs((c - p) @ z) < .01]

    first, second = landing(a, a.axis), landing(b, -a.axis)
    if not first or not second:
        return False
    x, y = _frame(a.axis)
    for r in (radius + .65, radius + 1.8, radius + 3.8):
        supported = 0
        for i in range(8):
            point = gp_Pnt(*(c + r * (x*np.cos(i*pi/4) + y*np.sin(i*pi/4))))
            if all(any(BRepClass_FaceClassifier(f, point, 1.e-5).State() == TopAbs_IN
                       for f in side) for side in (first, second)):
                supported += 1
            if supported >= 2:
                return True
    return False


def _abut(a, b, planes):
    """A chamfer can shorten the cylindrical wall. Prove the contact on adjacent flats."""
    gap = b.lo - a.hi
    names = (a.member[0], b.member[0])
    if ("custom-aa4s-r1" in names and any(k.startswith("aa-mt") for k in names)
            and abs(gap - .05) < .005 and abs(a.diameter - 2.7) < .02
            and abs(b.diameter - 2.05) < .02):
        # The registered thermal interface layer separates AA4S from the AOM.
        return True
    if (a.member[0].startswith("LS30-B") and b.member[0].startswith("lbtek-ls30-")
            and abs(gap - .2) < .003 and abs(b.diameter - 3.4) < .01
            and abs(b.length - 3.8) < .01):
        # A 0.2 mm relief at the M3 base holes leaves a 4 mm grip to the shoulder.
        return True
    if max(a.diameter, b.diameter) < 2.08 and abs(b.lo - a.hi) <= .02:
        # A locating pin has no load-bearing head. Near-coincident edges on two
        # fitted bores are the joint datum, even on a relieved mount face.
        return True
    r = max(a.diameter, b.diameter) / 2
    seen = set()
    for n, p, f in planes[a.part]:
        if n @ a.axis < .99999:
            continue
        depth = p @ a.axis
        if not a.hi - .02 <= depth <= b.lo + .02:
            continue
        if round(depth, 3) in seen:
            continue
        seen.add(round(depth, 3))
        c = a.point(depth)
        for radius in (r + .42, r + 1.0, r + 1.6, r + 3.2):
            if (_face(planes[a.part], c, a.axis, radius, slot=True)
                    and _face(planes[b.part], c, -a.axis, radius, slot=True)):
                return True
        # Some mounts have pads only on one side of the center line. Test
        # both contact surfaces at the same nearby point in the tangent plane.
        if _touching_pad(a, b, c, r, planes):
            return True
    return False


def _clamped_post(local, planes, specs):
    """BDP-S85 spacer between the top of OP1B and the H1 slot on BDP-A1."""
    key = "precool-m4x20"
    if key not in specs:
        return
    by_id = defaultdict(list)
    for holes in local.values():
        for h in holes:
            if h.axis[2] > .999999:
                by_id[h.member[0]].append(h)
    for stem in by_id["lbtek-op1b-40b4"]:
        if abs(stem.diameter - 3.3) > .01 or stem.angle < 6.2:
            continue
        q = stem.origin
        for spacer in by_id["custom-bdp-s85-r1"]:
            if (np.linalg.norm(spacer.origin - q) > _XY or abs(spacer.diameter - 4.3) > .01
                    or abs(spacer.length - 8.5) > .01 or not _abut(stem, spacer, planes)):
                continue
            for seat in by_id["custom-bdp-a1-r4"]:
                if (abs(seat.diameter - 4.3) > .01 or abs(seat.length - 6.) > .01
                        or abs(seat.lo - spacer.hi) > .018 or abs(seat.angle - pi) > .02
                        or np.linalg.norm(seat.origin - q) > _XY):
                    continue
                bore = replace(seat, slot=True)
                if (_bore(bore, local[seat.part], specs[key]) is not True
                        or _land(bore, planes[seat.part], 2.85) is None):
                    continue
                start = seat.hi - specs[key]["length"]
                if stem.lo < start < stem.hi - 4.:
                    yield [_request(key, stem.point(start), stem.axis, (stem, spacer, seat),
                                    "柱顶 M4、8.5 mm 垫块和 H1 长槽端同轴，单颗 M4×20 通过 14.5 mm 夹层。")]


def _shafts(shape):
    """Occupied cylindrical intervals of hardware already added by another planner."""
    for face in cad.shapes(shape, TopAbs_FACE):
        if face.Orientation() == TopAbs_REVERSED:
            continue
        s = BRepAdaptor_Surface(_FACE(face), True)
        if s.GetType() != GeomAbs_Cylinder:
            continue
        c = s.Cylinder()
        a = np.array(c.Location().Coord())
        z = np.array(c.Axis().Direction().Coord())
        yield z, a + z * s.FirstVParameter(), a + z * s.LastVParameter()


def _occupied(request, spec, shafts):
    origin, axis = (np.array(request[k]) for k in ("base", "axis"))
    length = spec["length"] + spec.get("head_height", 0.)
    for direction, start, end in shafts:
        if abs(axis @ direction) < .99999:
            continue
        offset = start - origin
        if np.linalg.norm(offset - axis * (offset @ axis)) > _XY:
            continue
        lo, hi = sorted((offset @ axis, (end - origin) @ axis))
        if min(hi, length) - max(lo, 0.) > .01:
            return True
    return False


def _members(doc):
    return {j: (row["id"], row["instance"])
            for row in doc["occurrences"] for pose in row["poses"] for i, j in pose["pairs"]}


def plan(doc, parts, remaining, specs):
    """Return pose requests and auditable omissions. Never change callers' counters or shapes."""
    counts = Counter({k: n for k, n in remaining.items() if n > 0})
    known = set(specs)
    occupied = []
    specs = {k: s for k, s in specs.items() if counts[k]}
    members = _members(doc)
    groups, local, planes = defaultdict(list), {}, {}
    if not any(s.get("shape") in ("cap", "dowel") for s in specs.values()):
        return [], dict(unresolved={k: "没有适用的螺钉或定位销规格。" for k in counts},
                        manufacturing_released=False)
    for name, shape in parts.items():
        if name.startswith("HW_") or "_nominal" in name:
            occupied.extend(_shafts(shape))
            continue
        if "_review_" in name:
            continue
        head = name.split("_", 1)[0]
        part = members.get(int(head)) if head.isdigit() else None
        if part is None:
            part = (name, 0)
        if part[0] in known:
            occupied.extend(_shafts(shape))
            continue
        if part[0].startswith(("custom-post-metric-", "custom-small-post-", "custom-rotpost-",
                               "xbk-existing-standard-post-", "it399-motor2-post-",
                               "custom-p08-mt-am1-post-")):
            continue
        holes, planes[name] = _features(name, shape, part)
        local[name] = holes
        for h in holes:
            groups[tuple(np.round(h.axis, 4))].append(h)
    pins = {k: v for k, v in specs.items() if v["shape"] == "dowel"}
    caps = {k: v for k, v in specs.items() if v["shape"] == "cap"}
    washers = {k: v for k, v in specs.items() if v["shape"] == "washer"}
    nuts = {k: v for k, v in specs.items() if v["shape"] == "nut"}
    candidates = defaultdict(dict)
    for a, b in _pairs(groups):
        if not _abut(a, b, planes):
            continue
        for k, v in pins.items():
            for items in _pin(a, b, k, v):
                candidates[k][tuple(items[0]["base"])] = items
        for src, dst in ((a, b), (b.reverse(), a.reverse())):
            for k, v in caps.items():
                # M2 motor screws are assigned by the separate servo planner.
                if v["diameter"] == 2 and ("motor" in k or "h2-r3" in k or "v7-" in k):
                    continue
                ws = [(w, s) for w, s in washers.items()
                      if 0 <= s["bore"] - v["diameter"] < .6]
                ns = [(n, s) for n, s in nuts.items()
                      if abs(s["bore_envelope"] - v["diameter"]) < .05]
                if len(ws) == len(ns) == 1:
                    for items in _clamp(src, dst, k, v, planes, local, ns[0], ws[0]):
                        candidates[k][tuple(items[0]["base"])] = items
                if k.startswith("hardware-h2-r3-m4x20") and ns:
                    continue
                washer = ws[0] if len(ws) == 1 and not ns else None
                for items in _cap(src, dst, k, v, planes, local, washer):
                    candidates[k][tuple(items[0]["base"])] = items
    for items in _clamped_post(local, planes, specs):
        candidates[items[0]["id"]][tuple(items[0]["base"])] = items

    def location(items):
        item = items[0]
        z = np.array(item["axis"])
        base = np.array(item["base"])
        length = specs[item["id"]]["length"]
        if specs[item["id"]]["shape"] == "dowel":
            length /= 2
        return tuple(np.round(base + z * length, 3))

    requests = []
    reasons = {}
    sites = set()
    options = defaultdict(set)
    for k, table in candidates.items():
        for items in table.values():
            options[location(items)].add(k)
    for key in sorted(candidates, key=lambda k: (len(candidates[k]), k)):
        choices = {p: items for p, items in candidates[key].items()
                   if not _occupied(items[0], specs[key], occupied)}
        if not choices:
            reasons[key] = "已装五金占据同一轴向区间，未重复放置。"
            continue
        if len(choices) > counts[key]:
            reasons[key] = f"可用孔位 {len(choices)} 多于剩余数量 {counts[key]}，缺少选孔依据。"
            continue
        for items in choices.values():
            if not all(counts[i["id"]] for i in items):
                continue
            site = location(items)
            if len(options[site]) > 1:
                reasons[key] = "同一装配位置匹配多项用料，未确认规格。"
                continue
            if site in sites:
                reasons[key] = "同一承压面已有紧固件。"
                continue
            sites.add(site)
            for row in items:
                counts[row["id"]] -= 1
                requests.append(row)
    for k, n in counts.items():
        if n and k == "precool-m6x20-clamp":
            reasons[k] = "PHC-32S 夹脚为连续长槽，缺母板对应锚孔与有效牙深，不能指定锁紧点。"
        if n and k in ("hardware-xbk-cbs2-5-lowhead", "hardware-iso4762-m2x5") and any(
                "ls35x" in h for h in local):
            reasons[k] = "LS35x 的配套底孔须有连续且足径的头部入口，缺沉孔或被遮挡的轴位保留待核。"
        if n:
            reasons.setdefault(k, "缺少可核验的同轴配合孔、承压面或适配长度。" if k in specs
                               else "无确认的装配尺寸。")
    return requests, dict(unresolved=reasons, manufacturing_released=False)
