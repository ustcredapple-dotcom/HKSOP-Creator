"""Fasteners at measured plate / open-surface mount interfaces.

The receiving holder is not supplied as a closed solid. Only the design
datums and screw seat are known. Keep these assemblies explicitly partial.
"""

import math

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS

from hksop_creator import cad


def plan(doc, parts, remaining, specs):
    """Check the receiving pattern and transform the holes from the plate frame."""
    if doc["free_faces"] not in (633, 553, 556, 799):
        return [], {}
    out = []
    for item in doc["occurrences"]:
        plate = item["id"]
        # x, y, mounting plane, pin half pitch, pin projection, head seat above plane.
        if plate == "custom-uma1-r10":
            rx, ry, z, spacing, proj, head = 0.0, 0.0, 12.1, 5.0, 1.6, 7.0612
            key, pin = "M4x14", "hardware-dowel-d2x6"
        elif plate in ("custom-kungshu-33-dr-r1", "custom-kungshu-34-ll-r1"):
            rx, ry, z, spacing, proj, head = (
                (-15.0161 if "33-dr" in plate else -20.1808),
                0.0,
                12.1,
                5.0038,
                1.6,
                7.0612,
            )
            key, pin = "periscope-m4x14-screw", "new-hardware-d56c7b8035c3"
        elif plate in ("custom-uma2-r3", "custom-lc2-a-r1"):
            rx, ry, z, spacing, proj, head = 0.0, 0.0, 14.4, 5.0019, 1.6, 4.572
            if plate == "custom-lc2-a-r1":
                rx, z, spacing = -21.62621, 14.44, 5.0038
            key, pin = "new-hardware-1d23c1ca342d", "new-hardware-d56c7b8035c3"
        elif plate == "custom-hpb1-a":
            rx, ry, z, spacing, proj, head = 0.0, -19.5, 12.1, 5.0, 1.9, 6.0
            key, pin = "v7-iso4762-m4x12", "v7-pin-d2x6"
        else:
            continue
        matrix = np.array(item["poses"][0]["transform"]).reshape(3, 4)
        i, j = item["poses"][0]["pairs"][0]
        name = f"{j:04d}_{plate}_{item['instance']}_{i}"
        if name not in parts:
            continue
        zaxis = matrix[:, 2]
        bores = []
        for face in cad.shapes(parts[name], TopAbs_FACE):
            sf = BRepAdaptor_Surface(TopoDS.Face(face))
            if sf.GetType() != GeomAbs_Cylinder:
                continue
            c = sf.Cylinder()
            if abs(np.dot(c.Axis().Direction().Coord(), zaxis)) < 0.99999:
                continue
            p = matrix[:, :3].T @ (np.array(c.Location().Coord()) - matrix[:, 3])
            depths = [
                p[2] + np.dot(c.Axis().Direction().Coord(), zaxis) * t
                for t in (sf.FirstVParameter(), sf.LastVParameter())
            ]
            bores.append((p[:2], c.Radius(), min(depths), max(depths)))

        def hole(x, y, r, grip):
            return any(
                abs(h[1] - r) < 0.001
                and math.dist(h[0], (x, y)) < 0.001
                and h[2] < z - grip + 0.001
                and abs(h[3] - z) < 0.001
                for h in bores
            )

        def add(key, x, y, t, sign, note):
            out.append(
                dict(
                    id=key,
                    base=(matrix @ np.array([x, y, t, 1])).tolist(),
                    axis=(zaxis * sign).tolist(),
                    hosts=[name],
                    note=note,
                    interface_only=True,
                )
            )

        if remaining.get(key, 0) >= 1 and key in specs:
            depth = specs[key]["length"] - head
            if 3.5 <= depth <= 9 and hole(rx, ry, 1.65, depth):
                add(
                    key,
                    rx,
                    ry,
                    z - depth,
                    1,  # Axis runs from the threaded tip to the head seat.
                    f"镜架沉孔肩距安装面 {head:g} mm。板上 Ø3.3 孔，名义旋入 {depth:g} mm，须复核牙深和原架。",
                )
        if remaining.get(pin) == 2:
            pins = [
                (rx + d, ry) if plate in ("custom-uma1-r10", "custom-hpb1-a") else (rx, ry + d)
                for d in (-spacing, spacing)
            ]
            if all(hole(x, y, 1.005, 6 - proj) for x, y in pins):
                for x, y in pins:
                    add(
                        pin,
                        x,
                        y,
                        z - 6 + proj,
                        1,
                        f"板上双 Ø2.01 孔，向原架名义露出 {proj:g} mm。原架为曲面记录，配合待核。",
                    )
    return out, dict(registered=len(out), closed_holder_verified=False)
