"""Revision HX1. Mount the documented HX-30HM, retaining the mirror-side datum.

The local frame starts at the old shaft end. +X follows the 45 mm case towards
the far end, +Y crosses it and +Z points from the end of the output into the
case. Dimensions below are in mm, angles in degrees and volumes in mm³.
Only input from the pinned manufacturer's drawing and the old machined parts
is used. A fit report is never a release for manufacture.
"""

import math
from collections import Counter

import numpy as np
from hksop_language.core import check
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCone,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
)
from OCP.GC import GC_MakeArcOfCircle
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS

from hksop_creator import cad, envelope, kit_build

# engineering/assemblies/servo-registration.json. Keep these two datums tied
# to this exact STEP revision. A replacement vendor revision needs a new survey.
HX_SHA = "64c17dbf7908d6c366313953af0a575f27ebea98ee428cfb2405415b63ca2547"
SHAFT = np.array(
    [
        [
            -0.0003287165744817848,
            -0.0000024099917917226824,
            -0.9999999459698014,
            106.49508951087414,
        ],
        [2.331921277e-14, 0.999999999997096, -0.000002409991921935691, -63.972183338592195],
        [0.9999999459727054, -7.92227608319e-10, -0.0003287165744808301, -278.03517800066294],
        [0, 0, 0, 1],
    ]
)
MOUNT = np.array(
    [
        [0, -0.000002409991921928026, -0.999999999997096, 106.40368898593474],
        [0, 0.999999999997096, -0.000002409991921928026, -63.97218333858571],
        [1, 0, 0, -275.249991870767],
        [0, 0, 0, 1],
    ]
)
SHIFT = MOUNT @ np.linalg.inv(SHAFT)
RAISE = float(SHIFT[2, 3])
# Centres of the two rows in the contact plane, recovered from the front cover.
# The remote row is a clearance hole. Do not infer thread engagement there.
ROWS = ((7.5, 8.305522438893433, 10.25, 1.6), (32.5, 32.755522438896236, 10.0, 2.2))
PLANE = 4.5
SLOT_R = 1.2
VOL_TOL = 1.0e-6


def _matrix(values):
    return np.vstack((np.asarray(values).reshape(3, 4), [0, 0, 0, 1]))


def _move(shape, matrix):
    return kit_build._pose(shape, matrix[:3].ravel().tolist())


def _pt(frame, xyz):
    return (frame[:3, :3] @ xyz + frame[:3, 3]).tolist()


def _shift(x, y, z):
    t = np.eye(4)
    t[:3, 3] = x, y, z
    return t


def _cylinder(x, y, z, radius, height):
    a = gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(a, radius, height).Shape()


def _slab(lo, hi):
    return BRepPrimAPI_MakeBox(gp_Pnt(-4, -4, lo), 8.0, 8.0, hi - lo).Shape()


def _result(operation, simplify=False):
    check(operation.IsDone(), "HX1 boolean operation failed")
    if simplify:
        operation.SimplifyResult()
    return operation.Shape()


def _single(shape):
    pieces = list(cad.shapes(shape, TopAbs_SOLID))
    check(
        len(pieces) == 1 and cad.volume(pieces[0]) > 0 and BRepCheck_Analyzer(pieces[0]).IsValid(),
        "HX1 part is not a single valid solid",
    )
    return pieces[0]


def _stud(top):
    taper = 0.461 if top >= 4.0 else 0.0
    stud = _cylinder(0.0, 0.0, 0.0, 1.5, top - taper)
    if taper:
        end = BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(0.0, 0.0, top - taper), gp_Dir(0, 0, 1)),
            1.5,
            1.5 - taper * math.sqrt(3),
            taper,
        ).Shape()
        stud = _result(BRepAlgoAPI_Fuse(stud, end), True)
    return stud


def _extend(rod, shift=SHIFT):
    """Rebuild the collar in a new one-piece design. Never stretch the old hex."""
    low, top = np.asarray(envelope._bounds(rod))[[2, 5]]
    check(low < -1.01 and 3.59 <= top <= 5.1, "Unrecognized HX drive end")
    # Preserve the original tip, hex and thread-end chamfer. The shoulder
    # and M3 end follow the projection of the measured output axis. Keep the
    # very small supplier datum tilt explicit in the review results.
    bottom = _result(BRepAlgoAPI_Common(rod, _slab(low - 1.0, -0.5)))
    along = float(shift[2, 3])
    top = round(float(top), 3)
    roots = [
        h for h in _bores(rod) if abs(h[0]) + abs(h[1]) < 0.001 and h[2] == 2 and abs(h[4]) < 0.001
    ]
    check(bool(roots), "Missing shoulder cylinder")
    collar = -roots[0][3]
    # The H2 rods have a 60 degree chamfer. The nominal diameter is kept
    # over the threaded length, including when a prior proxy showed the root.
    stud = _stud(top)
    base = next(
        BRepAdaptor_Surface(TopoDS.Face(f)).Cylinder()
        for f in cad.shapes(rod, TopAbs_FACE)
        if BRepAdaptor_Surface(TopoDS.Face(f)).GetType() == GeomAbs_Cylinder
        and abs(BRepAdaptor_Surface(TopoDS.Face(f)).Cylinder().Radius() - 2.0) < 1.0e-6
    )
    x, y, _ = base.Axis().Location().Coord()
    sleeve = _cylinder(x, y, -0.5, 2.0, along + 1.0)
    sleeve = _result(BRepAlgoAPI_Cut(sleeve, _move(_slab(0.0, 2.0), shift)))
    body = _result(BRepAlgoAPI_Fuse(bottom, sleeve), True)
    result = _single(_result(BRepAlgoAPI_Fuse(body, _move(stud, shift)), True))
    new_low, new_top = np.asarray(envelope._bounds(result))[[2, 5]]
    check(abs(new_low - low) < 1.0e-5 and abs(new_top - top - along) < 0.003, "Drive datum lost")
    return result, dict(
        previous_length_mm=float(top - low),
        length_mm=float(top - low + along),
        axial_extent_mm=float(new_top - new_low),
        m3_projection_mm=float(top),
        hex_tip_z_mm=float(low),
        hex_endpoint_change_mm=float(new_low - low),
        shoulder_to_shoulder_extension_mm=along,
        collar_diameter_mm=4.0,
        collar_length_mm=collar + along,
        m3_axis_tilt_deg=math.degrees(math.acos(SHIFT[2, 2])),
        hex_clocking_changed=False,
    )


def _slot(a, b, radius, z, height):
    """An exact tangent capsule. The two given points are end-arc centres."""
    delta = np.subtract(b, a)
    check(np.linalg.norm(delta) > 1.0e-5, "Degenerate slot")
    u = delta * (radius / np.linalg.norm(delta))
    v = np.array([-u[1], u[0]])
    points = [gp_Pnt(float(x), float(y), z) for x, y in (a + v, b + v, b + u, b - v, a - v, a - u)]
    p, q, r, s, t, w = points
    wire = BRepBuilderAPI_MakeWire()
    for edge in (
        BRepBuilderAPI_MakeEdge(p, q),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(q, r, s).Value()),
        BRepBuilderAPI_MakeEdge(s, t),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(t, w, p).Value()),
    ):
        wire.Add(edge.Edge())
    f = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, height)).Shape()


def _bores(shape):
    """Find axial cylindrical interfaces after placing a source in a motor frame."""
    for f in cad.shapes(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face(f))
        if surface.GetType() != GeomAbs_Cylinder:
            continue
        cylinder = surface.Cylinder()
        a = cylinder.Axis()
        if abs(a.Direction().Z()) < 0.999999:
            continue
        x, y, _ = a.Location().Coord()
        if abs(y) > 10.1 or not (-0.1 < x < 0.1 or abs(x - 7.5) < 0.1 or abs(x - 32.5) < 0.1):
            continue
        bounds = envelope._bounds(f)
        yield (
            round(x, 4),
            round(y, 4),
            round(cylinder.Radius(), 4),
            round(bounds[2], 4),
            round(bounds[5], 4),
        )


def _interfaces(shapes, names, to_local):
    plates, screws, rods = {}, {}, []
    for label in names:
        s = _move(shapes[label], to_local)
        x, y, z, xx, yy, zz = envelope._bounds(s)
        if x > 34 or y > 11 or z > 4.6 or xx < -0.1 or yy < -11 or zz < 3.8:
            continue
        holes = set(_bores(s))
        if any(x == 0.0 and y == 0.0 and r == 2.0 and b == 0.0 for x, y, r, a, b in holes) and any(
            abs(a) + abs(b) < 0.001 and r in (1.5, 1.245) and abs(low) < 0.001 and 3.3 < h < 5.1
            for a, b, r, low, h in holes
        ):
            rods.append(label)
        for a, b, r, low, h in holes:
            if abs(abs(b) - 10) > 0.001 or a not in (7.5, 32.5):
                continue
            pos = (a, b)
            if 1.05 <= r <= 1.21 and h in (4.5, 4.2) and 2.4 < h - low <= 7.1:
                check(pos not in plates or plates[pos][0] == label, "Ambiguous plate")
                plates[pos] = (label, low, r, h)
            if 0.7 <= r <= 1.01 and h > PLANE + 1 and low < PLANE - 2.0 and zz - z < 16:
                screws[pos] = label
    return plates, screws, rods


def _distance(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    check(d.IsDone(), "Distance unavailable")
    return float(d.Value())


def _ligament(s, a, b, lo, hi):
    # Distance of the swept slot centreline to uncut lateral faces. Ignore
    # only the old passage itself and the flat surfaces on its end planes.
    poly = BRepBuilderAPI_MakePolygon()
    for point, z in ((a, lo + 0.0005), (b, lo + 0.0005), (b, hi - 0.0005), (a, hi - 0.0005)):
        poly.Add(gp_Pnt(*point, z))
    poly.Close()
    core = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    best = math.inf
    for f in cad.shapes(s, TopAbs_FACE):
        x, y, z, xx, yy, zz = envelope._bounds(f)
        if (
            zz <= lo + 0.0001
            or z >= hi - 0.0001
            or max(
                x - max(a[0], b[0]), y - max(a[1], b[1]), min(a[0], b[0]) - xx, min(a[1], b[1]) - yy
            )
            > best
        ):
            continue
        surf = BRepAdaptor_Surface(TopoDS.Face(f))
        if surf.GetType() == GeomAbs_Cylinder:
            cy = surf.Cylinder()
            if (
                abs(cy.Axis().Direction().Z()) > 0.999999
                and cy.Radius() <= SLOT_R + 0.001
                and math.dist(cy.Axis().Location().Coord()[:2], a) < 0.001
            ):
                continue
        best = min(best, _distance(core, f))
    check(math.isfinite(best), "No lateral boundary")
    return float(best - SLOT_R)


def _bridge_frame(shape):
    """Make a local rigid copy only if composed STEP locations fail BRep checks."""
    if BRepCheck_Analyzer(shape).IsValid():
        return shape
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.TopLoc import TopLoc_Location

    transform = shape.Location().Transformation()
    source = shape.Located(TopLoc_Location())
    check(BRepCheck_Analyzer(source).IsValid(), "Invalid original bridge")
    result = _single(BRepBuilderAPI_Transform(source, transform, True).Shape())
    check(
        max(abs(a - b) for a, b in zip(envelope._bounds(result), envelope._bounds(shape))) < 0.00001
        and abs(cad.volume(result) - cad.volume(shape)) < 0.0001,
        "Bridge registration changed",
    )
    return result


def _cut_slot(shape, a, b, lo, hi, frame, *, counter=False, rear=False, double_chamfer=False):
    # Preserve the seat and every existing counterbore. A circular screw
    # head is tested against the actual material immediately above the seat.
    shape = _bridge_frame(shape)
    margin = _ligament(shape, a, b, lo, hi)
    pad = margin < 1.0 or hi < PLANE - 0.01 or counter
    if double_chamfer:
        # R4 and LC2M-B: the measured straight bore excludes 0.30 at EACH
        # end. The screw lands on the outer face, not the chamfer boundary.
        # Rebuild the rim and sweep the slot through the full five mm.
        check((lo, hi) == (-0.2, 4.2) and not counter, "Unexpected chamfered M2 bore")
        lo = PLANE - 5.0
    if counter:
        check(lo == 2.0 and hi == 4.5, "Unknown counterbore shoulder")
        # Restore 0.5 of the original shoulder. M2 x 8 then projects 5 mm,
        # exactly the housing pilot drawing depth, not 5.5 mm.
        lo = 1.5
    if pad:
        # A new bridge, not an instruction to weld a ring onto an existing one.
        # Restore material beside a chamfer before forming the slot.
        ring = _slot(a, b, SLOT_R + 1.05, lo, PLANE - lo)
        shape = _single(_result(BRepAlgoAPI_Fuse(shape, ring), True))
    cut = _slot(a, b, SLOT_R, lo - 0.05, PLANE - lo + 0.1)
    result = _single(_result(BRepAlgoAPI_Cut(shape, cut), True))
    # The cover mould line at y=-11.6 sits slightly proud of the mounting plane.
    # Relieve only its narrow peripheral strip. Never cut the manufacturer solid.
    if counter:
        pocket = _slot(a, b, 2.2, -0.55, lo + 0.55)
        result = _single(_result(BRepAlgoAPI_Cut(result, pocket), True))
    relief = not rear and a[0] == 32.5 and envelope._bounds(result)[1] < -11.5
    if relief:
        skim = BRepPrimAPI_MakeBox(gp_Pnt(8.5, -12.6, PLANE - 0.10), 25.0, 1.10, 0.15).Shape()
        result = _single(_result(BRepAlgoAPI_Cut(result, skim), True))
    head = _cylinder(*b, lo + 0.005, 1.9, 0.05)
    area = cad.volume(_result(BRepAlgoAPI_Common(head, result))) / 0.05
    delta = b - a
    return result, dict(
        old_xy_mm=a.tolist(),
        new_xy_mm=b.tolist(),
        slot_width_mm=2 * SLOT_R,
        slot_length_mm=2 * SLOT_R + float(np.linalg.norm(delta)),
        slot_angle_deg=math.degrees(math.atan2(delta[1], delta[0])),
        slot_axis_world=(frame[:3, :2] @ (delta / np.linalg.norm(delta))).tolist(),
        local_seat_z_mm=lo,
        clamp_mm=PLANE - lo,
        edge_web_mm=1.05 if pad else margin,
        previous_slot_web_mm=margin,
        rebuilt_rim=pad,
        head_seat_area_mm2=area,
        head_diameter_mm=3.8,
        counterbore_mm=dict(width=4.4, depth=2.0, length=4.4 + float(np.linalg.norm(delta)))
        if counter
        else None,
        cover_relief_mm=[8.5, -12.6, 25.0, 1.10, 0.10] if relief else None,
        tangency_plane_mm=PLANE,
        old_passage_top_mm=hi,
    )


def _both(first, second, thread=None):
    """Compare in both orders. Limit thread evidence to the actual common body."""
    values = []
    outside = []
    for a, b in ((first, second), (second, first)):
        common = _result(BRepAlgoAPI_Common(a, b))
        v = sum(abs(cad.volume(s)) for s in cad.shapes(common, TopAbs_SOLID))
        values.append(v)
        if thread is not None and v > VOL_TOL:
            remainder = _result(BRepAlgoAPI_Cut(common, thread))
            outside.append(sum(abs(cad.volume(s)) for s in cad.shapes(remainder, TopAbs_SOLID)))
    excess = max(outside, default=0.0) if thread is not None else max(values)
    return dict(
        volumes_mm3=values,
        outside_thread_mm3=excess,
        order_sensitive=abs(values[0] - values[1]) > max(VOL_TOL, 1.0e-5 * max(values)),
        blocked=excess > VOL_TOL,
    )


def _screw_id(remaining, specs, web):
    options = []
    for k, n in remaining.items():
        if (
            n <= 0
            or k not in specs
            or not (
                any(t in k for t in ("h2", "servo", "motor", "pbs", "v7"))
                or (web == 3.0 and k == "hardware-iso4762-m2x8")
            )
        ):
            continue
        spec = specs[k]
        if spec.get("diameter") != 2 or spec.get("head_diameter", 0) > 3.8:
            continue
        projection = spec.get("length", 0) - web
        if 2.0 <= projection <= 5.5:
            options.append((abs(projection - 5.0), k))
    return min(options)[1] if options else None


def _add_bolt(
    label, bolts, new, changed, hosts, requests, counts, specs, slot, pos, xy, frame, motor
):
    if pos in bolts:
        key = bolts[pos]
        delta = list(xy - np.array(pos)) + [0.0]
        changed[key] = _move(new[key], frame @ _shift(*delta) @ np.linalg.inv(frame))
        slot["moved_screw"] = key
        return
    k = _screw_id(counts, specs, slot["clamp_mm"])
    if not k:
        slot["screw"] = "no_matching_unbound_M2"
        return
    counts[k] -= 1
    top = slot["local_seat_z_mm"] + specs[k]["length"]
    requests.append(
        dict(
            id=k,
            base=_pt(frame, [*xy, top]),
            axis=(-frame[:3, 2]).tolist(),
            hosts=[label, *hosts],
            note=f"HX1 {motor} M2. Rear through-hole retention unconfirmed.",
        )
    )
    slot["screw"] = k
    slot["projection_mm"] = top - slot["clamp_mm"] - slot["local_seat_z_mm"]


# Canonical, drawing-specific check, shared among repetitions in this process.
# The pinning and the round-trip check on the shaft plane are mandatory.
_THREAD_CHECKS = {}


def _thread_check(shaft, projection, shift):
    # In shaft coordinates: the entire old hex and new shoulder occupy
    # z <= 0. The only material above this plane is the unchanged M3 profile
    # constructed by _stud(). Thus the same measured shaft and identical
    # thread profile have the same nominal overlap at all rigid placements.
    aligned = _move(shaft, np.linalg.inv(shift))
    bounds = np.array(envelope._bounds(aligned))
    check(abs(bounds[2]) < 0.0001, "Output shaft datum outside calibration")
    key = (HX_SHA, projection)
    if key not in _THREAD_CHECKS:
        zone = _cylinder(0, 0, -0.00001, 1.50001, projection + 0.00002)
        result = _both(aligned, _stud(projection), zone)
        result.update(
            thread_radius_mm=1.5,
            thread_projection_mm=projection,
            basis="identical_m3_profile_in_output_frame",
            shaft_bounds_mm=bounds.tolist(),
        )
        _THREAD_CHECKS[key] = result
    result = _THREAD_CHECKS[key]
    check(np.max(abs(bounds - result["shaft_bounds_mm"])) < 0.0001, "Output geometry changed")
    return dict(result)


def _clearance(shapes, frame, labels, rodname, brackets, shift, projection):
    # Pinned HX STEP: solid 2 front cover, solid 3 output shaft.
    local = np.linalg.inv(frame)
    case = _move(shapes[labels[2]], local)
    shaft = _move(shapes[labels[3]], local)
    rod = _move(shapes[rodname], local)
    thread = _thread_check(shaft, projection, shift)
    thread.update(first=labels[3], second=rodname)
    out = [thread]

    def pair(a, b, n1, n2):
        lo = np.asarray(envelope._bounds(a))
        hi = np.asarray(envelope._bounds(b))
        gap = float(np.linalg.norm(np.maximum(0, np.maximum(lo[:3] - hi[3:], hi[:3] - lo[3:]))))
        if gap > 0.0001:
            row = dict(
                outside_thread_mm3=0.0,
                blocked=False,
                distance_lower_bound_mm=gap,
                basis="separated_bounds",
            )
        else:
            row = _both(a, b)
            row["distance_mm"] = _distance(a, b)
        row.update(first=n1, second=n2)
        out.append(row)

    pair(case, rod, labels[2], rodname)
    for bracket in sorted(brackets):
        plate = _move(shapes[bracket], local)
        pair(case, plate, labels[2], bracket)
        pair(shaft, plate, labels[3], bracket)
        pair(rod, plate, rodname, bracket)
    return out


def _datum_projection(plate):
    """Use the machined mating plane when the old assembly pose has angular drift."""
    candidates = []
    for f in cad.shapes(plate, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face(f))
        if surface.GetType() != GeomAbs_Plane:
            continue
        plane = surface.Plane()
        normal = np.asarray(plane.Axis().Direction().Coord())
        point = np.asarray(plane.Location().Coord())
        if abs(normal[2]) < 0.999999 or abs(point[2] - PLANE) > 0.001:
            continue
        if normal[2] < 0:
            normal = -normal
        bounds = envelope._bounds(f)
        candidates.append(((bounds[3] - bounds[0]) * (bounds[4] - bounds[1]), normal, point))
    if not candidates:
        return np.eye(4)
    _, normal, point = max(candidates, key=lambda row: row[0])
    if np.linalg.norm(normal[:2]) < 1.0e-9:
        return np.eye(4)
    # Keep X and Y on the old shaft line, solve the plate offset along Z.
    y = np.cross(normal, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    adjust = np.eye(4)
    adjust[:3, :3] = np.column_stack([np.cross(y, normal), y, normal])
    adjust[2, 3] = (normal @ point - PLANE) / normal[2]
    check(
        abs(adjust[2, 3]) < 0.001 and np.linalg.norm(normal[:2]) < 0.00001,
        "Motor datum outside registration uncertainty",
    )
    return adjust


def _back_plate(parts, names, keys, frame, counts, specs, motor, record):
    """Bridge 21 joins the front of one motor and the back of its neighbour."""
    rear = frame @ np.array(
        [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 41.0], [0.0, 0.0, 0.0, 1.0]]
    )
    inv = np.linalg.inv(rear)
    candidates = []
    for name in names:
        if "_motor-bracket-21_" not in name:
            continue
        local = _move(parts[name], inv)
        if any(
            abs(x - 32.5) < 0.001
            and abs(y - 10.0) < 0.001
            and abs(r - 1.2) < 0.001
            and abs(lo + 0.5) < 0.001
            and abs(hi - PLANE) < 0.001
            for x, y, r, lo, hi in _bores(local)
        ):
            candidates.append((name, local))
    if not candidates:
        return {}, []
    check(len(candidates) == 1, "Rear bridge not unique")
    name, stock = candidates[0]
    # Back cover #0. A recessed rib of the case protrudes 1.9 above its
    # mounting face. Preserve at least 0.3 of relief past the local rib.
    rib = BRepPrimAPI_MakeBox(gp_Pnt(17.0, 7.0, 2.3), 12.9, 2.65, 2.3).Shape()
    stock = _single(_result(BRepAlgoAPI_Cut(stock, rib), True))
    # Rear and front rows differ. The near-side hole of this bridge lands
    # on the other motor, so only this ONE bore is cut in this frame.
    pos = (32.5, 10.0)
    xy = np.array([32.75552243735, 10.25])
    final, slot = _cut_slot(stock, np.array(pos), xy, -0.5, PLANE, rear, rear=True)
    slot.update(
        part=name,
        side="rear",
        old_bore_diameter_mm=2.4,
        cover_bore_mm=1.6,
        fastening="unverified_M2_pilot",
        local_to_world=rear[:3].ravel().tolist(),
        rib_relief_min_max_mm=[17.0, 7.0, 2.3, 29.9, 9.65, 4.5],
    )
    case = _move(parts[keys[0]], inv)
    contact = _both(case, final)
    contact.update(first=keys[0], second=name, distance_mm=_distance(case, final))
    record["contacts"].append(contact)
    record["slots"].append(slot)
    pending = []
    changed = {name: _move(final, rear)}
    _add_bolt(
        name, {}, parts, changed, [keys[0]], pending, counts, specs, slot, pos, xy, rear, motor
    )
    return changed, pending


def _lc2m_cut(source):
    """Extend the open relief in the top corner without lowering its floor."""
    tool = _slot(np.array([-24.0, -36.9]), np.array([-19.9, -36.9]), 2.5, 107.57, 4.1)
    revised = _single(_result(BRepAlgoAPI_Cut(source, tool), True))
    removed = cad.volume(source) - cad.volume(revised)
    check(0.0 < removed < 40.0, "Unexpected side relief volume")
    return revised, removed


def _lc2m_relief(doc, parts, slots, checks):
    """Only the LC2M side wall adjoining the lower face of bridge B-R1."""
    for item in doc["occurrences"]:
        if item["id"] != "custom-lc2m-s-r1":
            continue
        check(
            item["sha256"] == "9a7a4fec116fad94a6c1d94c5cf7395f9e54223448931f72cd408217d76ad1d4",
            "Unrecognized LC2M side wall",
        )
        position = item["poses"][0]
        i, j = position["pairs"][0]
        label = f"{j:04d}_{item['id']}_{item['instance']}_{i}"
        check(label in parts, "Missing LC2M side wall")
        tr = _matrix(position["transform"])
        inv = np.linalg.inv(tr)
        wall = _move(parts[label], inv)
        # Identify the screw geometrically, independent of assembly order.
        cx, cy, cz = -19.9, -36.9, 111.57
        candidates = []
        for s in slots:
            if "moved_screw" not in s:
                continue
            head = _move(parts[s["moved_screw"]], inv)
            if any(
                abs(r - 1.9) < 0.0001 and abs(b - cz) < 0.001 and math.hypot(x - cx, y - cy) < 0.03
                for x, y, r, _, b in _bores_at_head(head)
            ):
                candidates.append((s, head))
        if not candidates:
            continue
        check(len(candidates) == 1, "LC2M mounting axis ambiguous")
        target, head = candidates[0]
        screw = target["moved_screw"]
        revised, removed = _lc2m_cut(wall)
        pair = _both(head, revised)
        gap = _distance(head, revised)
        check(gap > 0.55 and not pair["blocked"], "Insufficient M2 head clearance on LC2M")
        pair.update(first=screw, second=label, distance_mm=gap)
        checks.append(pair)
        target["side_relief"] = dict(
            part=label,
            datum="LC2M-S-R1 STEP, opening at minimum X",
            end_center_xy_mm=[cx, cy],
            top_mm=cz,
            floor_mm=107.57,
            width_mm=5.0,
            depth_mm=4.0,
            edge_to_end_center_mm=1.1,
            back_wall_mm=6.0,
            m3_counter_edge_clearance_min_mm=math.hypot(4.9, 5.35) - 2.5 - 1.45,
            removed_mm3=removed,
            head_clearance_mm=gap,
            installation="Seat the M2 screws on the bridge before fastening the side wall. "
            "Detach the wall for straight driver access. Strength and torque unverified.",
        )
        return {label: _move(revised, tr)}
    return {}


def _bores_at_head(solid):
    for f in cad.shapes(solid, TopAbs_FACE):
        surf = BRepAdaptor_Surface(TopoDS.Face(f))
        if surf.GetType() == GeomAbs_Cylinder:
            c = surf.Cylinder()
            if abs(c.Axis().Direction().Z()) > 0.99999:
                x, y, _ = c.Axis().Location().Coord()
                bounds = envelope._bounds(f)
                yield x, y, c.Radius(), bounds[2], bounds[5]


def upgrade(doc, parts, remaining, specs):
    """Return edited solids, requests for unbound fasteners and a JSON review."""
    changed, requests = {}, []
    counts = Counter(remaining)
    report = dict(
        revision="HX1",
        motors={},
        manufacturing_released=False,
        placement_allowed=False,
        retention="unknown",
        status="review",
    )
    names = [
        n
        for n in parts
        if "_review_" not in n
        and any(
            k in n for k in ("custom-", "motor-", "llf1-", "ks1-", "_nominal", "hardware-", "v7-")
        )
    ]
    for index, row in doc.get("substitutions", {}).items():
        if row.get("id") != "hiwonder-hx-30hm":
            continue
        rec = report["motors"][index] = dict(scope=row["scope"], status="blocked", slots=[])
        edited = {}
        ask = []
        left = counts.copy()
        try:
            check(
                row["sha256"] == HX_SHA and row["source_solids"] == 14, "Unqualified motor revision"
            )
            keys = [f"{int(index):04d}_review_hiwonder-hx-30hm_{i}" for i in range(14)]
            check(all(k in parts for k in keys), "Missing original HX-30HM")
            source = _matrix(row["matrix"])
            frame = source @ np.linalg.inv(SHAFT)
            inverse = np.linalg.inv(frame)
            current = parts | changed
            plates, bolts, rods = _interfaces(current, names, inverse)
            check(bool(plates), "No verified support interface")
            check(len(rods) == 1, "No unique retained drive")
            check(len({v[3] for v in plates.values()}) == 1, "Different motor contact planes")
            hi = next(iter(plates.values()))[3]
            bridge = next(iter(plates.values()))[0]
            adjust = np.eye(4)
            if "_custom-motor-h2d2-b-r3_" in bridge:
                adjust = _datum_projection(_move(current[bridge], inverse))
            slot_frame = frame @ adjust
            shift = adjust @ SHIFT
            tx = frame @ shift @ inverse
            for name in keys:
                edited[name] = _move(parts[name], tx)
            key = rods[0]
            revised, meta = _extend(_move(current[key], inverse), shift)
            edited[key] = _move(revised, frame)
            rec.update(
                rod=key,
                drive=meta,
                mount_z_mm=PLANE,
                legacy_local_to_world=frame[:3].ravel().tolist(),
                slot_local_to_world=slot_frame[:3].ravel().tolist(),
                bridge_normal_local=adjust[:3, 2].tolist(),
                datum_offset_mm=float(adjust[2, 3]),
                supplier_to_world=(tx @ source)[:3].ravel().tolist(),
            )
            brackets = set()
            for pos, (label, lo, r, _) in sorted(plates.items()):
                brackets.add(label)
                _, x, y, diameter = ROWS[int(pos[0] > 10)]
                xy = np.array([x, math.copysign(y, pos[1])])
                stage = _move(edited.get(label, current[label]), np.linalg.inv(slot_frame))
                plate, data = _cut_slot(
                    stage,
                    np.array(pos),
                    xy,
                    lo,
                    hi,
                    slot_frame,
                    counter="_custom-fz-" in label and lo == 2.0,
                    double_chamfer=(
                        "_custom-motor-h2d2-b-r4_" in label or "_custom-lc2m-b-r1_" in label
                    ),
                )
                edited[label] = _move(plate, slot_frame)
                data.update(
                    part=label,
                    old_bore_diameter_mm=2 * r,
                    cover_bore_mm=diameter,
                    fastening="unverified_M2_pilot"
                    if diameter < 2
                    else "unverified_clearance_hole",
                )
                _add_bolt(
                    label,
                    bolts,
                    current,
                    edited,
                    [keys[2]],
                    ask,
                    left,
                    specs,
                    data,
                    pos,
                    xy,
                    slot_frame,
                    index,
                )
                rec["slots"].append(data)
            checks = _clearance(
                current | edited, frame, keys, key, brackets, shift, meta["m3_projection_mm"]
            )
            rec.update(contacts=checks, status="review")
            extra, pending = _back_plate(
                current | edited, names, keys, frame, left, specs, index, rec
            )
            edited.update(extra)
            edited.update(_lc2m_relief(doc, current | edited, rec["slots"], checks))
            ask.extend(pending)
            rec["changed"] = sorted(edited)
            if any(test["blocked"] for test in checks):
                rec["status"] = "blocked"
            changed.update(edited)
            requests.extend(ask)
            counts = left
        except (ValueError, RuntimeError, ArithmeticError) as e:
            rec.update(error=str(e), changed=[], status="blocked")
    if any(r["status"] == "blocked" for r in report["motors"].values()):
        report["status"] = "blocked"
    return changed, requests, report
