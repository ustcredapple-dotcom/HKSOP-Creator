"""Anonymous, deliberately coarse occupied volumes for planning, never source solids."""

import math
from shutil import copyfileobj
from hashlib import file_digest
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language.core import check
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound

from hksop_creator import cad


def _hash(path):
    with path.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def _bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    check(not box.IsVoid() and not box.IsOpen(), "Expected bounded geometry")
    bounds = box.CornerMin().Coord() + box.CornerMax().Coord()
    check(all(math.isfinite(x) for x in bounds), "Nonfinite bounds")
    return bounds


def _read(path):
    with cad._quiet():
        reader = STEPControl_Reader()
        check(reader.ReadFile(str(path)) == IFSelect_RetDone, "Cannot read STEP")
        reader.SetSystemLengthUnit(1.0)
        count = reader.NbRootsForTransfer()
        check(count and reader.TransferRoots() == count, "Incomplete STEP transfer")
        shape = reader.OneShape()
        check(not shape.IsNull(), "Empty STEP")
        return shape


def _enclose(shape):
    # Round outwards on a 0.1 mm grid in each instance's own coordinate system.
    loc = shape.Location()
    bounds = _bounds(shape.Located(TopLoc_Location()))
    lo = [math.floor(x * 10) / 10 for x in bounds[:3]]
    lengths = [max(0.1, math.ceil(x * 10) / 10 - l) for x, l in zip(bounds[3:], lo)]
    return BRepPrimAPI_MakeBox(gp_Pnt(*lo), *lengths).Shape().Located(loc)


def measure(source):
    """Independent solid integrity and dimension check. No optical or fabrication claim."""
    shape = cad.read(source)
    parts = list(cad.shapes(shape, TopAbs_SOLID))
    check(parts and all(cad.volume(s) > 0 for s in parts), "Expected positive-volume solids")
    return dict(solids=len(parts), bounds_mm=list(_bounds(shape)), manufacturing_released=False)


def write(source, output):
    """Export new primitives only. Keep the original assembly frame, no names or faces."""
    source, output = Path(source), Path(output)
    digest = _hash(source)
    shape = _read(source)
    surface = TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID).More()
    parts = list(cad.shapes(shape, TopAbs_SOLID))
    check(surface or parts, "No faces or solids")
    # Free surfaces have no known thickness. A single overall envelope also covers them.
    whole = surface or len(parts) > 512
    builder, model = BRep_Builder(), TopoDS_Compound()
    builder.MakeCompound(model)
    for part in [shape] if whole else parts:
        builder.Add(model, _enclose(part))
    with TemporaryDirectory(dir=output.parent) as folder:
        path = Path(folder) / "reference.step"
        with cad._quiet():
            writer = STEPControl_Writer()
            check(writer.Transfer(model, STEPControl_AsIs) == IFSelect_RetDone, "Transfer failed")
            check(writer.Write(str(path)) == IFSelect_RetDone, "Cannot export envelope")
        info = measure(path)
        check(info["solids"] == (1 if whole else len(parts)), "Lost envelope instances")
        lo = _bounds(shape)
        result = info["bounds_mm"]
        check(all(result[i] <= lo[i] + 1e-4 and result[i + 3] >= lo[i + 3] - 1e-4
                  for i in range(3)), "Envelope does not cover the source bounds")
        check(_hash(source) == digest, "Input changed during export")
        with path.open("rb") as src, output.open("xb") as dst:
            copyfileobj(src, dst)
    return dict(info, source_sha256=digest, sha256=_hash(output), free_surfaces=surface,
                representation="overall_box" if whole else "instance_boxes",
                placement_allowed=False, source_solids=len(parts))
