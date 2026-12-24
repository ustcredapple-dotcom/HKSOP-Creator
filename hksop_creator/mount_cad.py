"""A manual preset assembly built from separate solids. Static design review only."""

import math
from itertools import combinations

from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString as Text
from OCP.TDataStd import TDataStd_Name as Name

try:
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
except ImportError:
    from OCP.TDF import TDF_LabelSequence
from hksop_language.core import check
from hksop_library import mounts
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

from hksop_creator import cad

_face = getattr(TopoDS, "Face", None) or TopoDS.Face_s
X = (1, 0, 0)
Y = (0, 1, 0)
Z = (0, 0, 1)


def _cyl(p, r, h, d=Z):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p), gp_Dir(*d)), r, h).Shape()


def _box(x, y, z, w, d, h):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), w, d, h).Shape()


def _boolean(a, b, op):
    job = op(a, b)
    check(job.IsDone(), "Block boolean failed")
    return job.Shape()


def _cut(a, *rest):
    for b in rest:
        a = _boolean(a, b, BRepAlgoAPI_Cut)
    return a


def _add(a, *rest):
    for b in rest:
        a = _boolean(a, b, BRepAlgoAPI_Fuse)
    return a


def _pose(shape, p=(0, 0, 0), az=0, pitch=0):
    # Rotation about the front surface first, then about the vertical spindle.
    a = gp_Trsf()
    a.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(*X)), math.radians(pitch))
    b = gp_Trsf()
    b.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(*Z)), math.radians(az))
    b.Multiply(a)
    b.SetTranslationPart(gp_Vec(*p))
    return BRepBuilderAPI_Transform(shape, b, True).Shape()


def _screw(p, r, head, stem, cap):
    h = _add(_cyl((0, 0, -stem), r, stem), _cyl((0, 0, 0), head, cap))
    return _pose(_cut(h, _cyl((0, 0, cap * 0.5), head * 0.45, cap)), p)


def _slot(y, r, z, h):
    return _add(_box(-7, y - r, z, 14, 2 * r, h), *[_cyl((a, y, z), r, h) for a in (-7, 7)])


def _spindle(p, half):
    # Thread and bearing lands are cylindrical envelopes. The larger retaining
    # collar and recessed drive head carry axial force at the two shoulders.
    rod = _add(
        _cyl((-half, 0, 0), 1.5, 2 * half, X),
        _cyl((-half - 1.2, 0, 0), 2.3, 1.2, X),
        _cyl((half, 0, 0), 2.5, 3, X),
    )
    return _pose(_cut(rod, _cyl((half + 1.4, 0, 0), 1.12, 2, X)), p)


def _slide(parts, previous, x, y, z, block):
    axis = block["axis"]
    travel = float(block["drive"]["feed_mm"])
    name = block["id"]
    angle = 0 if axis == "x" else 90
    # A threaded boss fixed to the lower deck enters the underside pocket.
    # Captive spindle and two locking slots translate with the carriage.
    nut = _cut(_box(-3, 3.2, -0.1, 6, 5.4, 6.3), _cyl((-4, 5.9, 3.4), 1.6, 8, X))
    parts[previous] = _add(parts[previous], _pose(nut, (x, y, z), angle))
    local = _cut(
        _box(-22, -19, 0, 44, 38, 8),
        _box(-10.4, 3, -1, 20.8, 5.8, 7.4),
        _cyl((-23, 5.9, 3.4), 1.6, 46, X),
    )
    for j, t in enumerate((-13, 13)):
        local = _cut(local, _slot(t, 2.25, -1, 10), _slot(t, 3.9, 3.8, 5))
        pos = (x + (0 if axis == "x" else -t), y + (t if axis == "x" else 0))
        parts[previous] = _cut(parts[previous], _cyl((*pos, z - 4.1), 2.05, 5))
        parts[f"{name}_clamp{j}"] = _screw((*pos, z + 3.8), 1.95, 3.5, 7.7, 3.8)
    x += travel if axis == "x" else 0
    y += travel if axis == "y" else 0
    parts[name] = _pose(local, (x, y, z), angle)
    parts[name + "_feed"] = _pose(_spindle((0, 5.9, 3.4), 22), (x, y, z), angle)
    return name, x, y, z + 8


def _turn(parts, previous, x, y, z, home, block):
    # Tangential screw. The nut pin engages a radial slot in the rotor.
    feed = float(block["drive"]["feed_mm"])
    angle = home - math.degrees(math.atan2(feed, 12))
    p = (x, y, z)
    parts[previous] = _cut(parts[previous], _cyl((x, y, z - 4.25), 2.55, 5))
    stator = _add(_cyl((0, 0, 0), 18, 2), *[_box(u, 9.6, 1.9, 3, 4.8, 5.8) for u in (-11.6, 8.6)])
    parts["Turn10_base"] = _pose(
        _cut(stator, _cyl((0, 0, -1), 2.7, 4), _cyl((-13, 12, 4.9), 1.6, 26, X)), p, home
    )
    parts["Turn10_feed"] = _pose(_spindle((0, 12, 4.9), 11.6), p, home)
    nut = _add(_box(-2.4, 9.6, 2, 4.8, 4.8, 5.7), _cyl((0, 12, 7.6), 1.45, 3.9))
    nut = _cut(nut, _cyl((-3, 12, 4.9), 1.6, 6, X))
    parts["Turn10_nut"] = _pose(_pose(nut, (feed, 0, 0)), p, home)
    drum = _cut(
        _cyl((0, 0, 2), 16, 10),
        _cyl((0, 0, 0), 2.7, 13),
        _cyl((0, 0, 6.6), 4.55, 6),
        _box(-17, 5.55, 0, 34, 12, 8.1),
        _box(-1.55, 9, 8, 3.1, 6, 5),
    )
    parts["Turn10"] = _pose(drum, p, angle)
    parts["Turn10_clamp"] = _screw((x, y, z + 6.6), 2.45, 4.3, 10.6, 5)
    return "Turn10", x, y, z + 12


def _tilt_drive(parts, foot, cradle, p, angle, feed):
    # Outboard linear drive. A transverse pin crosses a window in the stationary
    # arm, then follows a radial slot below the optical centre in the moving ear.
    frame = _add(
        foot,
        _box(17.5, -9.5, -16, 4.5, 19, 8),
        *[_box(21.9, j, -14.8, 5.8, 3.5, 5.6) for j in (-9.5, 6)],
    )
    frame = _cut(frame, _box(17, -3.8, -13.8, 6, 7.6, 3.6), _cyl((24.8, -10, -12), 1.6, 20, Y))
    vane = _cut(_box(14.5, -2.6, -16, 2.5, 5.2, 13), _box(14, -1.55, -15, 4, 3.1, 6))
    cradle = _add(cradle, vane)
    traveler = _add(_box(22, -2.4, -14.4, 5.6, 4.8, 4.8), _cyl((15, 0, -12), 1.45, 7.2, X))
    traveler = _cut(traveler, _cyl((24.8, -3, -12), 1.6, 6, Y))
    parts["Tilt8_nut"] = _pose(_pose(traveler, (0, feed, 0)), p, angle)
    shaft = _pose(_spindle((0, 0, 0), 9.5), (24.8, 0, -12), 90)
    parts["Tilt8_feed"] = _pose(shaft, p, angle)
    return frame, cradle


def _head(parts, previous, x, y, z, top, angle, tilt):
    origin = (x, y, top)
    foot = _box(-22, -10, z - top, 44, 20, 6)
    # With no rotary plate, the datum is a fixed build angle. No yaw travel is credited.
    for j, u in enumerate((-9, 9) if previous == "Turn10" else (0,)):
        hole = _pose(_cyl((u, 0, -4.2), 1.55, 5), (x, y, z), angle)
        parts[previous] = _cut(parts[previous], hole)
        foot = _cut(foot, _cyl((u, 0, z - top - 1), 1.8, 8), _cyl((u, 0, z - top + 2.7), 3, 4))
        parts["Fork_clamp" + str(j)] = _pose(
            _screw((u, 0, 2.7), 1.45, 2.8, 6.6, 3), (x, y, z), angle
        )
    cradle = _cut(
        _cyl((0, -9, 0), 15.5, 8.5, Y),
        _cyl((0, -10, 0), 10.5, 11, Y),
        _cyl((0, -6, 0), 12.85, 7, Y),
    )
    for i, s in enumerate((-1, 1)):
        arm = _box(17.5 if s > 0 else -22, -9, z - top + 5.5, 4.5, 13, top - z - 0.5)
        foot = _add(foot, arm)
        ear = _box(13 if s > 0 else -17, -7, -4, 4, 10, 8)
        cradle = _add(cradle, ear)
        if tilt:
            # Fixed journals with two friction caps, nominal clearance to the bored ears.
            shaft = _add(
                _cyl((13 * s, 0, 0), 1.95, 9, (s, 0, 0)), _cyl((22 * s, 0, 0), 3.5, 3, (s, 0, 0))
            )
            shaft = _cut(shaft, _cyl((23.5 * s, 0, 0), 1.5, 2, (s, 0, 0)))
            parts["Tilt8_pin" + str(i)] = _pose(shaft, origin, angle)
            ring = _cut(
                _cyl((17 * s, 0, 0), 2.85, 0.5, (s, 0, 0)),
                _cyl((16.9 * s, 0, 0), 2.10, 0.7, (s, 0, 0)),
            )
            parts["Tilt8_shim" + str(i)] = _pose(ring, origin, angle)
        else:
            cradle = _add(cradle, _box(16.8 if s > 0 else -18, -6, -3, 1.2, 7, 6))
    if tilt:
        hole = _cyl((-26, 0, 0), 2.05, 52, X)
        foot = _cut(foot, hole)
        # Stop at the cradle ears. The mirror blank must remain uncut.
        for s in (-1, 1):
            cradle = _cut(cradle, _cyl((12.95 * s, 0, 0), 2.05, 6, (s, 0, 0)))
        feed = float(tilt["drive"]["feed_mm"])
        pitch = math.degrees(math.atan2(feed, 12))
        foot, cradle = _tilt_drive(parts, foot, cradle, origin, angle, feed)
        parts["Trunnion"] = _pose(foot, origin, angle)
        parts["Tilt8"] = _pose(cradle, origin, angle, pitch)
    else:
        pitch = 0
        parts["RigidSeat"] = _pose(_add(foot, cradle), origin, angle)
    parts["Front25"] = _pose(_cyl((0, -6, 0), 12.7, 6, Y), origin, angle, pitch)


def assemble(mount):
    w = mount["wish"]
    s = mount["solution"]
    controls = s["settings"]
    foot = _box(-33, -33, 0, 66, 66, 8)
    for x, y in mounts.HOLES:
        foot = _cut(
            foot, _cyl((x, y, -1), float(mounts.FOOT_BORE) / 2, 10), _cyl((x, y, 3.5), 5.7, 5)
        )
    parts = {"Foot50": foot}
    current = ("Foot50", 0.0, 0.0, 8.0)
    angle = float(w["normal_az_deg"] + controls["yaw"]) - 90
    tilt = False
    for block in s["blocks"]:
        if block.get("axis") in ("x", "y"):
            current = _slide(parts, *current, block)
        elif block.get("axis") == "yaw":
            current = _turn(parts, *current, float(w["normal_az_deg"]) - 90, block)
        elif block.get("axis") == "pitch":
            tilt = block
    _head(parts, *current, float(w["target_mm"][2]), angle, tilt)
    if w["kind"] != "mirror":
        parts["Blank25"] = parts.pop("Front25")
    check(parts.keys() == mounts.part_names(s), "Unexpected parts in Creator assembly")
    return parts


def _document():
    doc = TDocStd_Document(Text("MDTV-XCAF"))
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def write(path, parts, *, title="AdjustableMount"):
    doc, tool = _document()
    root = tool.NewShape()
    Name.Set_s(root, Text(title))
    for name, shape in parts.items():
        tag = tool.NewShape()
        tool.SetShape(tag, shape.Located(TopLoc_Location()))
        Name.Set_s(tag, Text(name))
        child = tool.AddComponent(root, tag, shape.Location())
        Name.Set_s(child, Text(name))
    tool.UpdateAssemblies()
    with cad._quiet():
        writer = STEPCAFControl_Writer()
        writer.SetNameMode(True)
        check(
            writer.Transfer(doc, STEPControl_AsIs) and writer.Write(str(path)) == IFSelect_RetDone,
            "Cannot write mount STEP",
        )


def read(path, *, nested=False):
    doc, tool = _document()
    with cad._quiet():
        reader = STEPCAFControl_Reader()
        reader.SetNameMode(True)
        check(
            reader.ReadFile(str(path)) == IFSelect_RetDone and reader.Transfer(doc),
            "Cannot read mount assembly",
        )
    roots, children = TDF_LabelSequence(), TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    check(
        roots.Length() == 1 and XCAFDoc_ShapeTool.GetComponents_s(roots.Value(1), children),
        "Expected one named assembly",
    )
    output = {}

    def collect(labels, parent, depth):
        check(depth <= 6, "Unexpected depth in original assembly")
        for j in range(1, labels.Length() + 1):
            item = labels.Value(j)
            shape = XCAFDoc_ShapeTool.GetShape_s(item).Moved(parent)
            if nested:
                ref = TDF_Label()
                group = TDF_LabelSequence()
                if XCAFDoc_ShapeTool.GetReferredShape_s(
                    item, ref
                ) and XCAFDoc_ShapeTool.GetComponents_s(ref, group):
                    collect(group, shape.Location(), depth + 1)
                    continue
            name = Name()
            check(item.FindAttribute(Name.GetID_s(), name), "Missing mount part name")
            key = name.Get().ToExtString()
            check(
                key and key not in output and len(list(cad.shapes(shape, TopAbs_SOLID))) == 1,
                "Every mount part must be one named solid",
            )
            output[key] = shape

    collect(children, TopLoc_Location(), 0)
    return output


def _bounds(s):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(s, box, False, False)
    return list(box.CornerMin().Coord()) + list(box.CornerMax().Coord())


def _optical_face(part, expected):
    # Recover the actual front from the cylindrical blank and its oriented end planes.
    faces = []
    for s in cad.shapes(part, TopAbs_FACE):
        face = _face(s)
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() != GeomAbs_Plane:
            continue
        n = surface.Plane().Axis().Direction().Coord()
        if face.Orientation() == TopAbs_REVERSED:
            n = tuple(-v for v in n)
        prop = cad.GProp_GProps()
        cad.BRepGProp.SurfaceProperties_s(face, prop)
        if abs(prop.Mass() - math.pi * 12.7**2) < 1e-5:
            faces.append((n, prop.CentreOfMass().Coord()))
    check(len(faces) == 2, "Expected two full mirror faces")
    return min(faces, key=lambda pair: math.dist(pair[0], expected))


def _holes(foot):
    pts = []
    for s in cad.shapes(foot, TopAbs_FACE):
        surf = BRepAdaptor_Surface(_face(s))
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        c = surf.Cylinder()
        if (
            abs(c.Radius() - float(mounts.FOOT_BORE) / 2) > 1e-6
            or abs(c.Axis().Direction().Z()) < 0.999999
        ):
            continue
        p = c.Location()
        pts.append([round(p.X(), 5), round(p.Y(), 5)])
    check(sorted(pts) == mounts.HOLES, "Foot hole mismatch")
    return sorted(pts)


def _bounds_touch(a, b):
    return all(a[i] <= b[i + 3] + 1e-5 and b[i] <= a[i + 3] + 1e-5 for i in range(3))


def inspect(path, mount, reference=None):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

    w = mount["wish"]
    s = mount["solution"]
    solids = read(path)
    if reference is None:
        reference = assemble(mount)
    check(solids.keys() == reference.keys(), "Mount subassembly changed")
    boxes = {k: _bounds(x) for k, x in solids.items()}
    for key, x in solids.items():
        ideal = reference[key]
        check(
            math.dist(boxes[key], _bounds(ideal)) < 1e-5
            and abs(cad.volume(x) - cad.volume(ideal)) < 1e-4,
            f"Unexpected extent or volume of {key}",
        )
    holes = _holes(solids["Foot50"])
    optic = "Front25" if w["kind"] == "mirror" else "Blank25"
    normal, pt = _optical_face(solids[optic], s["normal"])
    world = [pt[0] + float(w["anchor_mm"][0]), pt[1] + float(w["anchor_mm"][1]), pt[2]]
    check(
        math.dist(world, w["target_mm"]) < 1e-6 and math.dist(normal, s["normal"]) < 1e-8,
        "Optical datum changed in STEP",
    )
    incident = mounts.direction(w["incident"])
    reflected = mounts.reflect(incident, normal) if optic == "Front25" else incident
    check(math.dist(reflected, w["outgoing"]) < 1e-8, "STEP reflection mismatch")
    touches = []
    for i, j in combinations(solids, 2):
        if not _bounds_touch(boxes[i], boxes[j]):
            continue
        dist = BRepExtrema_DistShapeShape(solids[i], solids[j])
        check(dist.IsDone(), "Cannot classify assembly distance")
        if dist.Value() > 1e-6:
            continue
        interference = cad.volume(_boolean(solids[i], solids[j], BRepAlgoAPI_Common))
        check(abs(interference) < 1e-6, f"Static interference {i} / {j}: {interference:g} mm3")
        touches.append([i, j])
    attached = {"Foot50"}
    for _ in range(len(solids)):
        n = len(attached)
        for i, j in touches:
            if i in attached or j in attached:
                attached.update((i, j))
        if len(attached) == n:
            break
    check(attached == solids.keys(), "Isolated parts in returned module")
    readback = mounts.demand(mounts.exact(dict(w, target_mm=world, outgoing=reflected)))
    check(
        all(abs(readback[k] - v) < 1e-6 for k, v in s["settings"].items()),
        "STEP does not recover the preset",
    )
    probes = []
    for key, sign in (("incident", -1), ("outgoing", 1)):
        k = mounts.direction(w[key])
        far = [a + sign * 300 * b for a, b in zip(pt, k, strict=True)]
        ray = BRepBuilderAPI_MakeEdge(gp_Pnt(*pt), gp_Pnt(*far)).Edge()
        results = []
        for name, part in solids.items():
            if name == optic:
                continue
            d = BRepExtrema_DistShapeShape(ray, part)
            check(d.IsDone() and d.NbSolution() > 0, "Cannot determine optical clearance")
            results.append((d.Value(), name))
        gap, limit = min(results)
        remaining = gap - float(w["radius_mm"])
        check(remaining > 1e-6, f"Beam envelope meets {limit} on {key} side")
        probes.append(dict(ray=key, nearest=limit, axis_clearance_mm=gap, margin_mm=remaining))
    return dict(
        parts=list(solids),
        mounting_offsets_mm=holes,
        front_center_mm=world,
        normal=normal,
        outgoing=reflected,
        beam_clearance=probes,
        settings_readback=readback,
        static_pairs=len(solids) * (len(solids) - 1) // 2,
        contacts=touches,
        scope="Reopened B-reps at the requested preset. Touching parts, range under load, motion sweeps and external parts need review.",
        manufacturing_released=False,
    )
