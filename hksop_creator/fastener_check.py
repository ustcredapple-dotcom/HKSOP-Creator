"""Measure installed joints on a STEP read-back, separately from nominal thread contact."""

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from hksop_language.core import check
from hksop_library.kit_files import digest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from hksop_creator import cad, envelope, registration

EPS = 1e-6


def _intersect(a, b):
    op = BRepAlgoAPI_Common(a, b)
    check(op.IsDone(), "Indeterminate solid intersection")
    return op.Shape()


def _outside(shape, origin, axis, radius, length):
    axis = np.asarray(axis)
    frame = gp_Ax2(gp_Pnt(*(np.asarray(origin) - axis * 0.00002)), gp_Dir(*axis))
    mask = BRepPrimAPI_MakeCylinder(frame, radius + 0.00002, length + 0.00004).Shape()
    op = BRepAlgoAPI_Cut(shape, mask)
    check(op.IsDone(), "Indeterminate shaft contact")
    return abs(cad.volume(op.Shape()))


def check_kit(job):
    folder, specs, all_parts = job
    report = json.loads((folder / "report.json").read_text())
    path = folder / report["file"]
    check(path.parent == folder and not path.is_symlink(), "Unsafe STEP path")
    if path.suffix == ".zip":
        import zipfile
        from tempfile import TemporaryDirectory

        with TemporaryDirectory() as tmp, zipfile.ZipFile(path) as z:
            member = path.stem
            check(
                z.namelist() == [member]
                and z.getinfo(member).file_size <= 1024**3
                and digest(path) == report["archive_sha256"],
                "Invalid ZIP",
            )
            staged = Path(tmp) / "model.step"
            staged.write_bytes(z.read(member))
            check(digest(staged) == report["step_sha256"], "STEP identity mismatch")
            model = envelope._read(staged)
    else:
        check(digest(path) == report["step_sha256"], "STEP identity mismatch")
        model = envelope._read(path)
    shapes = dict(zip(report["bindings"], registration.parts(model), strict=True))
    sites = {r["label"]: r for r in report["fittings"]["hardware"]}
    drive = report["fittings"].get("drive") or {}
    relocated = [
        slot["moved_screw"]
        for motor in drive.get("motors", {}).values()
        for slot in motor["slots"]
        if "moved_screw" in slot
    ]
    check(len(set(relocated)) == len(relocated), "Reused servo fastener")
    check(set(relocated) <= shapes.keys() - sites.keys(), "Missing original servo fastener")
    bounds = {k: np.array(envelope._bounds(s)) for k, s in shapes.items()}
    result = dict(
        id=report["id"],
        pairs=0,
        added=len(sites),
        relocated=len(relocated),
        exceptions=[],
        overlap=[],
        unknown=[],
        manufacturing_released=False,
    )
    tested = set()

    def one(a, b, spec=None, req=None):
        key = tuple(sorted([a, b]))
        if a == b or key in tested:
            return
        tested.add(key)
        if (
            np.min(
                np.minimum(bounds[a][3:], bounds[b][3:]) - np.maximum(bounds[a][:3], bounds[b][:3])
            )
            <= 1e-7
        ):
            return
        try:
            left = _intersect(shapes[a], shapes[b])
            vol = abs(cad.volume(left))
            result["pairs"] += 1
            if vol < EPS:
                return
            rev = _intersect(shapes[b], shapes[a])
            vs = [vol, abs(cad.volume(rev))]
            row = dict(first=a, second=b, volumes_mm3=vs)
            if spec and b in req["hosts"] and spec.get("shape") in ("cap", "set"):
                outside = max(
                    _outside(obj, req["base"], req["axis"], spec["diameter"] / 2, spec["length"])
                    for obj in (left, rev)
                )
                row["outside_shank_mm3"] = outside
                if outside < EPS:
                    row["reason"] = "nominal_shank_in_declared_host_thread_not_verified"
                    result["exceptions"].append(row)
                    return
            result["overlap"].append(row)
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            result["unknown"].append(dict(first=a, second=b, reason=str(exc)))

    with cad._quiet():
        for a, req in sites.items():
            for b in shapes:
                if not all_parts and not (b in sites or req["category"] == "drive"):
                    continue
                one(a, b, specs[req["id"]], req)
        # Only the motor pilot can receive a moved M2. Its support is a
        # clearance slot. A collision with the support must always be reported.
        for index, motor in drive.get("motors", {}).items():
            for slot in motor["slots"]:
                a = slot.get("moved_screw")
                if not a:
                    continue
                stock_id = report["fittings"]["existing"].get(a)
                spec = req = None
                if stock_id in ("v7-source-m2x10", "hardware-h2-r3-m2x10"):
                    frame = motor.get("slot_local_to_world") or motor["legacy_local_to_world"]
                    frame = np.asarray(frame).reshape(3, 4)
                    end = slot["local_seat_z_mm"] + 10
                    spec = dict(shape="cap", diameter=2, length=10)
                    req = dict(
                        base=frame @ [*slot["new_xy_mm"], end, 1],
                        axis=-frame[:, 2],
                        hosts=[f"{int(index):04d}_review_hiwonder-hx-30hm_2"]
                        if slot["cover_bore_mm"] == 1.6
                        else [],
                    )
                for b in shapes:
                    one(a, b, spec, req)
    result["scope"] = (
        "Added hardware and relocated motor screws against assembly"
        if all_parts
        else "New hardware pairs and all revised motor screws"
    )
    return result


def audit(folder, ids, root, workers, all_parts):
    from hksop_library import fittings

    specs = {k: i["dim"] for k, i in fittings.stock(root).items() if "dim" in i}
    keys = ids or list(json.loads((folder / "index.json").read_text())["kits"])
    check(all(Path(k).name == k and k not in ("", ".", "..") for k in keys), "Invalid kit IDs")
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(check_kit, [(folder / k, specs, all_parts) for k in keys]))
