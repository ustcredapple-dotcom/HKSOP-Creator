"""Rigid placement of digest-pinned HKsop occurrences. This path never draws a part."""

import math
from itertools import combinations

from hksop_language.core import check
from hksop_library import controls as c
from hksop_library import mounts, review
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Trsf
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID

from hksop_creator import cad
from hksop_creator import mount_cad as step

try:
    from OCP.collections import List_TopoDS_Shape as ShapeList
except ImportError:  # Open CASCADE 7
    from OCP.TopTools import TopTools_ListOfShape as ShapeList

MIRROR = "MIRROR_D25p4_T6_NOMINAL"
UPRIGHT = {"UMA1-R10-S5", "M4x14-UMA1", "D2x8-1", "D2x8-2", "M3x8-FLAT", "M3x10-FLAT"}
AXIAL = {"M4x30-CENTER", "M4x18-CENTER"}
FIXED_ARM = {"L50-R0", "AI21C-L", "ARC_M4x14", "H12p5-B4-R3"}


def _payload(key):
    return key.startswith(("S5-", "S5_")) or key == MIRROR


def _post25(path):
    # The registered H25 library-to-post-top transform. No scaled H12 proxy.
    shape = cad.read(path)
    t = gp_Trsf()
    t.SetValues(1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, -21)
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


class Assembly:
    def __init__(self, plan, root):
        self.plan = plan
        self.cfg = plan["configuration"]
        self.revision, paths = review.assets(plan, root)
        self.parts = {}
        self.members = {}
        self.assets = {}
        for key, path in paths.items():
            self.assets[key] = (
                {"H25": _post25(path)} if key == c.POST25 else step.read(path, nested=True)
            )
        self.ids = {r["record_id"]: r["pose"] for r in plan["source_records"] if "pose" in r}
        self.skus = {b["id"]: b["record_id"] for b in plan["blocks"]}
        self.skus.update({c.C0: "ai21c-r0", c.C1: "ai21c-r1", c.H25: c.POST25})
        s = plan["settings"]
        self.x, self.y = float(s["x"]), float(s["y"])
        self.z = float(self.cfg["post_mm"])
        self.clock = float(self.cfg["clock_deg"])

    def get(self, sku):
        return self.assets[self.skus[sku]]

    def add(self, sku, key, part, name=None):
        label = name or key
        check(label not in self.parts, "Duplicate occurrence " + label)
        source = self.skus[sku]
        self.parts[label] = part
        self.members[label] = dict(record_id=source, pose=self.ids[source], member=key)

    def slide(self):
        t = self.cfg["translation"]
        # Registered forward STEP is at x=7. The reverse reference is at
        # x=8 on a post at x=12.5. The top and payload keep their orientation.
        reverse = t["reversed"]
        origin = 12.5 if reverse else 0
        shift = -float(t["reading_mm"]) + 4.5 if reverse else float(t["reading_mm"]) - 7
        moving = {"slide", "left", "right", "uma", "attach1", "attach2", "pinU1", "pinU2"}
        for key, part in self.get(c.LX).items():
            if key in {"uma", "attach1", "attach2", "pinU1", "pinU2"} and (
                self.cfg["yaw"] or self.cfg["pitch"]
            ):
                continue
            part = step._pose(part, (-origin + (shift if key in moving else 0), 0, self.z))
            self.add(c.LX, key, step._pose(part, az=t["carrier_clock_deg"]), "LX7_" + key)
        self.z += 12.5

    def upright(self, sku):
        # Only the stock references supply the original control plates.
        cfg = self.cfg
        datum = cfg["datum"]
        zero = datum["coarse_deg"]
        angle = zero + datum["fine_deg"]
        clock = datum.get("post_clock_deg", 0)
        direct = cfg["base"] == c.DIRECT
        source_angle = 22.5 if sku in (c.C1, c.D1) else 3.5
        source_zero = 45 if sku == c.C1 else 0
        p = (self.x, self.y, self.z)
        if cfg["base"] == c.H25:
            self.add(c.H25, "H25", step._pose(self.get(c.H25)["H25"], p, clock))
        if sku == c.INDEX:
            for k, part in self.get(sku).items():
                self.add(sku, k, step._pose(part, p, zero if k == "AI21-L" else angle))
        # The two-plate indexed STEP carries no UMA or mounting hardware.
        ref = c.C0 if sku == c.INDEX else sku
        for key, part in self.get(ref).items():
            if key == "BOARD-REFERENCE" or _payload(key):
                continue
            if sku == c.INDEX and key.startswith(("AI21", "M3", "D2x6")):
                continue
            q = p
            if key in ("H12p5", "POST-H12"):
                if cfg["slide"] or cfg["base"] == c.H25:
                    continue
                # C-R1 STEP uses the 135 degree pair and the 270 degree foot.
                rot = clock - (270 if sku == c.C1 else 0)
            elif key.startswith("M6x"):
                if cfg["slide"] or cfg["base"] == c.H25:
                    continue
                rot = zero if sku == c.D0 else 0
            elif key in AXIAL:
                rot = 0
                if cfg["pitch"]:
                    # L50's original counterbore seat is 0.3 mm higher than UMA.
                    q = (*p[:2], self.z + 0.3)
            elif key.startswith("M3x6-"):
                # D-R1: ON is at 157.5 and OFF at 22.5 in the 22.5 degree source.
                # Rotate the complete engaged/backed-out screws to the selected ports.
                live = datum["side_port_deg"]
                dest = live if key.endswith("-ON") else 180 - live
                rot = angle + dest - (180 if key.endswith("-ON") else 45)
            elif key in UPRIGHT or key.endswith("-U"):
                if cfg["pitch"] and key in ("UMA1-R10-S5", "M4x14-UMA1", "D2x8-1", "D2x8-2"):
                    continue
                rot = angle - source_angle
            elif key.endswith("-L") and direct:
                rot = zero if sku == c.D0 else 0
            elif key.endswith(("-L", "-SLOT")) or key.startswith("D2x6"):
                rot = zero - source_zero
            else:
                raise ValueError("Unclassified original control body " + key)
            self.add(ref, key, step._pose(part, q, rot), "Yaw_" + key)
        self.z += 12.5

    def arm(self, sku):
        # The bracket is registered relative to the board. The pitch axis at
        # (0,0,62.5) belongs to the moving half, not to the stationary L50.
        delta = float(self.cfg["tilt_deg"]) - (22.5 if sku == c.UP else 3.5)
        for key, part in self.get(sku).items():
            if key == "H12p5-B4-R3" and (self.cfg["slide"] or self.cfg["yaw"]):
                continue
            if self.cfg["yaw"] and key == "FOOT_M4_x14_1":
                continue  # replaced by the original through screw of the yaw mechanism
            if key not in FIXED_ARM and not key.startswith(("FOOT_", "WALL_")):
                part = step._pose(part, (0, 0, -62.5))
                part = step._pose(part, (0, 0, 62.5), pitch=delta)
            self.add(sku, key, step._pose(part, (self.x, self.y, self.z - 12.5), self.clock))

    def build(self):
        if self.cfg["slide"]:
            self.slide()
        if sku := self.cfg["yaw"]:
            self.upright(sku)
        if sku := self.cfg["pitch"]:
            self.arm(sku)
        else:
            # Extract only the S5 hardware and blank. Do not inherit a C-R1 base.
            ref = c.D1 if self.cfg["yaw"] == c.D1 else c.C1
            for key, part in self.get(ref).items():
                if _payload(key):
                    p = (self.x, self.y, self.z - 12.5)
                    self.add(ref, key, step._pose(part, p, self.clock - 22.5))
        check(sum(map(_payload, self.parts)) == 32, "Incomplete original S5 reference")
        return self


def _site_holes(parts):
    (key,) = [
        k
        for k in (
            "LX7_post",
            "Yaw_H12p5",
            "Yaw_POST-H12",
            "H25",
            "H12p5-B4-R3",
            "Yaw_AI21D-L",
            "Yaw_AI21-D-R1-L",
        )
        if k in parts
    ]
    shape = parts[key]
    check(abs(step._bounds(shape)[2]) < 1e-5, "Base is not seated on the board")
    holes = set()
    for f in cad.shapes(shape, TopAbs_FACE):
        s = BRepAdaptor_Surface(step._face(f))
        if s.GetType() != GeomAbs_Cylinder:
            continue
        cyl = s.Cylinder()
        if abs(cyl.Radius() - 3.2) < 1e-6 and abs(cyl.Axis().Direction().Z()) > 0.999999:
            holes.add(tuple(round(v, 5) for v in cyl.Location().Coord()[:2]))
    rows = [list(h) for h in sorted(holes)]
    check(rows == c.HOLES, "Unexpected M6 mounting datums")
    return rows


def _properties(shape):
    prop = cad.GProp_GProps()
    cad.BRepGProp.VolumeProperties_s(shape, prop)
    area = cad.GProp_GProps()
    cad.BRepGProp.SurfaceProperties_s(shape, area)
    return [prop.Mass(), *prop.CentreOfMass().Coord(), area.Mass(), *area.CentreOfMass().Coord()]


def _common(a, b):
    # Neither a previous pair nor reversing the operands should alter a source body.
    args, tools = ShapeList(), ShapeList()
    args.Append(a)
    tools.Append(b)
    common = BRepAlgoAPI_Common()
    common.SetArguments(args)
    common.SetTools(tools)
    common.SetNonDestructive(True)
    common.SetToFillHistory(False)
    common.Build()
    check(common.IsDone() and not common.Shape().IsNull(), "Solid intersection failed")
    return sum(abs(cad.volume(piece)) for piece in cad.shapes(common.Shape(), TopAbs_SOLID))


def _collisions(parts, boxes):
    contacts, internal, uncertain = [], [], []
    for a, b in combinations(parts, 2):
        if any(boxes[a][i + 3] <= boxes[b][i] or boxes[b][i + 3] <= boxes[a][i] for i in range(3)):
            continue
        volume = _common(parts[a], parts[b])
        reverse = _common(parts[b], parts[a])
        issue = review.intersection_issue(a, b, volume, reverse)
        if issue:
            uncertain.append(
                dict(parts=[a, b], forward_mm3=volume, reverse_mm3=reverse, reason=issue)
            )
        elif volume > 1e-6:
            target = internal if a.startswith("S5-") and b.startswith("S5-") else contacts
            target.append(dict(parts=[a, b], common_mm3=round(volume, 9)))
    return contacts, internal, uncertain


def _clearance(wish, pt, parts):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.gp import gp_Pnt

    checks = []
    for key, sign in (("incident", -1), ("outgoing", 1)):
        direction = mounts.direction(wish[key])
        end = [v + sign * 300 * k for v, k in zip(pt, direction, strict=True)]
        edge = BRepBuilderAPI_MakeEdge(gp_Pnt(*pt), gp_Pnt(*end)).Edge()
        distances = []
        for name, part in parts.items():
            if name == MIRROR:
                continue
            gap = BRepExtrema_DistShapeShape(edge, part)
            check(gap.IsDone() and gap.NbSolution() > 0, "Cannot check beam clearance")
            distances.append((gap.Value(), name))
        v, name = min(distances)
        checks.append(
            dict(ray=key, nearest=name, axis_clearance_mm=v, margin_mm=v - float(wish["radius_mm"]))
        )
    return checks


def inspect(path, wish, assembly):
    """Measure the exchanged STEP, independently of any previous verification."""
    solution = assembly.plan
    parts = step.read(path)
    check(parts.keys() == assembly.parts.keys(), "Original STEP occurrences changed")
    boxes = {}
    for key, shape in parts.items():
        ref = assembly.parts[key]
        bounds = boxes[key] = step._bounds(shape)
        check(BRepCheck_Analyzer(shape).IsValid() and cad.volume(shape) > 0, "Invalid solid " + key)
        check(
            math.dist(bounds, step._bounds(ref)) < 1e-5
            and all(
                math.isclose(a, b, abs_tol=1e-5, rel_tol=1e-7)
                for a, b in zip(_properties(shape), _properties(ref), strict=True)
            ),
            "Changed original body or pose: " + key,
        )
    holes = _site_holes(parts)
    normal, pt = step._optical_face(parts[MIRROR], solution["normal"])
    world = [pt[0] + float(wish["anchor_mm"][0]), pt[1] + float(wish["anchor_mm"][1]), pt[2]]
    reflected = mounts.reflect(mounts.direction(wish["incident"]), normal)
    check(
        math.dist(world, solution["center_mm"]) < 1e-6
        and math.dist(normal, solution["normal"]) < 1e-8
        and math.dist(reflected, wish["outgoing"]) < 1e-8,
        "Original control placement does not match the pose",
    )
    measured = mounts.demand(mounts.exact(dict(wish, target_mm=world, outgoing=reflected)))
    check(
        all(abs(measured[k] - v) < 1e-6 for k, v in solution["settings"].items()),
        "Control readback differs from requested offset or angle",
    )
    collisions, internal, uncertain = _collisions(parts, boxes)
    envelope = [
        [op(values[i] for values in boxes.values()) for i in ids]
        for op, ids in ((min, range(3)), (max, range(3, 6)))
    ]
    check(
        max(abs(x) for edge in envelope for x in edge[:2]) <= c.ENVELOPE[0] / 2,
        "Review exceeds reservation",
    )
    return dict(
        parts=assembly.members,
        solid_count=len(parts),
        bounds_mm=envelope,
        mounting_offsets_mm=holes,
        settings_readback=measured,
        front_center_mm=world,
        normal=normal,
        outgoing=reflected,
        height_error_mm=solution["height_error_mm"],
        static_pairs=math.comb(len(parts), 2),
        collisions=collisions,
        holder_internal_overlaps=internal,
        uncertain_contacts=uncertain,
        beam_clearance=_clearance(wish, pt, parts),
        scope="Original STEP body and pose check. Static review, no fit or travel approval.",
        model_verified=True,
        placement_allowed=False,
        manufacturing_released=False,
    )
