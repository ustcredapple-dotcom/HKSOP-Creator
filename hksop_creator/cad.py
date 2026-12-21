"""STEP transfer checks and an original two-mirror demonstration fixture."""

from contextlib import contextmanager
from math import isfinite, sqrt
from threading import RLock

from hksop_language.core import check
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message, Message_PrinterOStream
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound

_LOCK = RLock()


@contextmanager
def _quiet():
    """Keep OCCT diagnostics away from the CLI's JSON channel."""
    with _LOCK:
        log = Message.DefaultMessenger_s()
        printers = [p for p in log.Printers() if isinstance(p, Message_PrinterOStream)]
        try:
            for p in printers:
                log.RemovePrinter(p)
            yield
        finally:
            for p in printers:
                log.AddPrinter(p)


def shapes(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def read(path):
    with _quiet():
        reader = STEPControl_Reader()
        check(reader.ReadFile(str(path)) == IFSelect_RetDone, "STEP read failed")
        reader.SetSystemLengthUnit(1.0)
        roots = reader.NbRootsForTransfer()
        check(roots > 0 and reader.TransferRoots() == roots, "Incomplete STEP transfer")
        shape = reader.OneShape()
    check(not shape.IsNull() and BRepCheck_Analyzer(shape).IsValid(), "Invalid STEP shape")
    check(not TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID).More(), "Surface outside a solid")
    check(all(BRep_Tool.IsClosed_s(s) for s in shapes(shape, TopAbs_SHELL)), "Unclosed shell")
    return shape


def volume(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return props.Mass()


def inspect(path, layout):
    shape = read(path)
    parts = list(shapes(shape, TopAbs_SOLID))
    check(parts and all(volume(p) > 0 for p in parts), "Expected positive-volume solids")
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    check(not box.IsVoid() and not box.IsOpen(), "Unbounded solid")
    lo, hi = box.CornerMin().Coord(), box.CornerMax().Coord()
    check(all(map(isfinite, lo + hi)), "Nonfinite dimensions")
    w, h = map(float, layout["size_mm"])
    eps = 1e-5
    check(
        max(abs(lo[0]), abs(hi[0])) <= w / 2 + eps and max(abs(lo[1]), abs(hi[1])) <= h / 2 + eps,
        "STEP exceeds declared XY envelope",
    )
    check(abs(lo[2]) <= eps, "Place the mounting datum at z=0")
    check(0 < float(layout["height_mm"]) <= hi[2] + eps, "Optical axis outside Z extent")
    return dict(
        solids=len(parts), bounds_mm=[list(lo), list(hi)], scope="solid_integrity_and_envelope"
    )


def demo(path, axis_height):
    """Two nominal front surfaces 100 mm apart. All distances are in mm."""
    z = float(axis_height)
    check(z in (62.5, 75.0), "Choose the 62.5 mm or 75 mm teaching module")
    base = BRepPrimAPI_MakeBox(gp_Pnt(-75, -25, 0), 150, 50, 8).Shape()

    def vertical(x, y, bottom, r, h):
        return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, bottom), gp_Dir(0, 0, 1)), r, h).Shape()

    for x in (-25, 25):
        for y in (-12.5, 12.5):
            base = BRepAlgoAPI_Cut(base, vertical(x, y, -1, 3.3, 10)).Shape()
    parts = [base]
    for sign in (1, -1):
        x = -50 * sign
        a = sign / sqrt(2)

        # n=(a,-a,0) points out of the reflecting surface. t lies in it.
        def plane(depth, t=0, dz=0, x=x, a=a):
            return gp_Pnt(x + a * (depth + t), a * (-depth + t), z + dz)

        def disk(depth, r, h, t=0, dz=0, plane=plane, a=a):
            return BRepPrimAPI_MakeCylinder(
                gp_Ax2(plane(depth, t, dz), gp_Dir(a, -a, 0)), r, h
            ).Shape()

        front = disk(-5, 12.7, 5)
        rim = BRepAlgoAPI_Cut(disk(-5, 15, 5), disk(-6, 12.7, 7)).Shape()
        # Local x is the horizontal tangent, y is vertical, z is the surface normal.
        frame = gp_Ax2(plane(-17, -17, -18), gp_Dir(a, -a, 0), gp_Dir(a, a, 0))
        block = BRepPrimAPI_MakeBox(frame, 34, 36, 12).Shape()
        post = vertical(x - 11 * a, 11 * a, 8, 6, z - 18 - 8)
        parts.extend([post, block, rim, front, disk(-21, 3, 4, -10, 9), disk(-21, 3, 4, 10, -9)])
    builder = BRep_Builder()
    assembly = TopoDS_Compound()
    builder.MakeCompound(assembly)
    for item in parts:
        builder.Add(assembly, item)
    with _quiet():
        writer = STEPControl_Writer()
        check(
            writer.Transfer(assembly, STEPControl_AsIs) == IFSelect_RetDone, "STEP transfer failed"
        )
        check(writer.Write(str(path)) == IFSelect_RetDone, "STEP write failed")
