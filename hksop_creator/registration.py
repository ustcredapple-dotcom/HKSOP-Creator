"""Measure local source geometry for rigid registration. Never distribute the input here."""

import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language.core import check
from OCP.BRep import BRep_Tool
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from hksop_creator import cad, envelope


def parts(shape):
    yield from cad.shapes(shape, TopAbs_SOLID)


def xyz(p):
    return [round(v, 8) for v in p.Coord()]


def measure(solid):
    mass = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, mass)
    center = xyz(mass.CentreOfMass())
    inertia = mass.MatrixOfInertia()
    faces = []
    for face in cad.shapes(solid, TopAbs_FACE):
        fp = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, fp)
        faces.append([round(fp.Mass(), 8), *xyz(fp.CentreOfMass())])
    points = dict.fromkeys(
        tuple(xyz(BRep_Tool.Pnt_s(TopoDS.Vertex(v)))) for v in cad.shapes(solid, TopAbs_VERTEX)
    )
    return dict(
        volume=round(mass.Mass(), 8),
        center=center,
        inertia=[[round(inertia.Value(i, j), 8) for j in (1, 2, 3)] for i in (1, 2, 3)],
        bounds=[round(v, 8) for v in envelope._bounds(solid)],
        faces=faces,
        points=list(points),
    )


def scan(source, dest):
    source, dest = Path(source), Path(dest)
    raw = source.read_bytes()
    digest = sha256(raw).hexdigest()
    if len(source.stem) == 64:
        check(digest == source.stem, "Wrong source digest")
    with TemporaryDirectory() as temp:
        path = Path(temp) / "input.step"
        path.write_bytes(raw)
        del raw
        shape = envelope._read(path)
    rows = [measure(solid) for solid in parts(shape)]
    free = TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID)
    count = 0
    while free.More():
        count += 1
        free.Next()
    result = dict(
        sha256=digest, solids=rows, free_faces=count, bounds=envelope._bounds(shape), units="mm"
    )
    with (dest / (digest + ".json")).open("x") as out:
        json.dump(result, out, allow_nan=False, separators=(",", ":"))
    return dict(sha256=digest, solids=len(rows), free_faces=count)
