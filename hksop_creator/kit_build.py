"""Assemble pinned solid occurrences, then validate their locations on STEP read-back."""

import json
import math
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language.core import check
from hksop_library import fittings, kit_files


def _pose(shape, matrix):
    from OCP.gp import gp_Trsf
    from OCP.TopLoc import TopLoc_Location

    check(len(matrix) == 12 and all(math.isfinite(x) for x in matrix), "Invalid transform")
    tr = gp_Trsf()
    tr.SetValues(*matrix)
    check(
        not tr.IsNegative()
        and abs(tr.ScaleFactor() - 1) < 1e-8
        and all(
            abs(tr.Value(i + 1, j + 1) - matrix[4 * i + j]) < 1e-8
            for i in range(3)
            for j in range(4)
        ),
        "Non-rigid transform",
    )
    return shape.Moved(TopLoc_Location(tr))


def _blank(spec):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

    if "triangle_mm" in spec:
        poly = BRepBuilderAPI_MakePolygon()
        for point in spec["triangle_mm"]:
            poly.Add(gp_Pnt(*point))
        poly.Close()
        base = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
        return BRepPrimAPI_MakePrism(base, gp_Vec(*spec["vector_mm"])).Shape()
    axis = gp_Ax2(gp_Pnt(*spec["base"]), gp_Dir(*spec["axis"]))
    blank = BRepPrimAPI_MakeCylinder(axis, spec["radius_mm"], spec["length_mm"]).Shape()
    if "stem_radius_mm" in spec:
        shank = BRepPrimAPI_MakeCylinder(axis, spec["stem_radius_mm"], spec["total_mm"]).Shape()
        blank = BRepAlgoAPI_Fuse(blank, shank).Shape()
    return blank


@lru_cache(maxsize=12)
def _original(path, digest):
    from hksop_creator import envelope, registration

    check(kit_files.digest(path) == digest, "STEP changed after selection")
    return list(registration.parts(envelope._read(path)))


def _assemble(doc, paths):
    parts, bindings, failed = {}, {}, {}

    def add(idx, name, solid, original):
        check(name not in parts, "Repeated label")
        if original:
            check(idx not in bindings.values(), "Repeated occurrence")
        parts[name] = solid
        bindings[name] = idx if original else None

    for row in doc["occurrences"]:
        h = row["sha256"]
        if h not in paths:
            failed[h] = "Missing input"
            continue
        try:
            source = _original(paths[h], h)
            check(len(source) == row["source_solids"], "Supplier solid count changed")
            seen = set()
            for pose in row["poses"]:
                for i, j in pose["pairs"]:
                    check(
                        0 <= i < len(source) and i not in seen and 0 <= j < len(doc["targets"]),
                        "Invalid solid index",
                    )
                    seen.add(i)
                    name = f"{j:04d}_{row['id']}_{row['instance']}_{i}"
                    add(j, name, _pose(source[i], pose["transform"]), True)
        except (RuntimeError, ValueError, OSError) as exc:
            failed[h] = str(exc)
    for idx, spec in doc["cylinders"].items():
        add(int(idx), f"{int(idx):04d}_nominal", _blank(spec), True)
    for idx, row in doc.get("substitutions", {}).items():
        h = row["sha256"]
        if h not in paths:
            failed[h] = "Missing replacement"
            continue
        source = _original(paths[h], h)
        check(len(source) == row["source_solids"], "Replacement solid count changed")
        for i, solid in enumerate(source):
            add(
                int(idx),
                f"{int(idx):04d}_review_{row['id']}_{i}",
                _pose(solid, row["matrix"]),
                False,
            )
    return parts, bindings, failed


def _inspect(path, doc, bindings):
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    from hksop_creator import envelope, registration

    model = envelope._read(path)
    solids = list(registration.parts(model))
    check(len(solids) == len(bindings), "Lost solid on STEP round trip")
    invalid, errors = [], []
    peak = dict(center_mm=0.0, bounds_mm=0.0, volume_fraction=0.0, area_fraction=0.0)
    for solid, (label, i) in zip(solids, bindings.items(), strict=True):
        prop = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, prop)
        if not (prop.Mass() > 0 and BRepCheck_Analyzer(solid).IsValid()):
            invalid.append(label)
        exp = doc.get("revision_targets", {}).get(label)
        if exp is None:
            if i is None:
                continue
            exp = doc["targets"][i]
        surface = GProp_GProps()
        BRepGProp.SurfaceProperties_s(solid, surface)
        d = dict(
            center_mm=math.dist(prop.CentreOfMass().Coord(), exp["center_mm"]),
            bounds_mm=max(abs(x - y) for x, y in zip(envelope._bounds(solid), exp["bounds_mm"])),
            volume_fraction=abs(prop.Mass() - exp["volume_mm3"])
            / max(abs(exp["volume_mm3"]), 1e-5),
            area_fraction=abs(surface.Mass() - exp["area_mm2"]) / max(abs(exp["area_mm2"]), 1e-5),
        )
        for k, v in d.items():
            peak[k] = max(peak[k], v)
        if (
            d["center_mm"] > 0.05
            or d["bounds_mm"] > 0.05
            or d["volume_fraction"] > 0.01
            or d["area_fraction"] > 0.012
        ):
            errors.append(dict(solid=label, **d))
    return dict(
        readback_solids=len(solids),
        invalid=invalid,
        deviations=errors,
        maximum=peak,
        bounds_mm=list(envelope._bounds(model)),
    )


def _one(job):
    from hksop_creator import mount_cad

    doc, paths, output = job
    key = doc["id"]
    report = dict(
        id=key,
        revision_changes=doc.get("revision_changes", []),
        expected_solids=len(doc["targets"]),
        source_sha256=doc["source_sha256"],
        free_faces=doc["free_faces"],
        unregistered_bom=doc["unregistered_bom"],
        warnings=doc["warnings"],
        replacements=doc.get("substitutions", {}),
        manufacturing_released=False,
        placement_allowed=False,
        status="failed",
    )
    try:
        parts, bindings, failed = _assemble(doc, paths)
        if "fittings" in doc:
            from hksop_creator import hardware

            report["fittings"], report["unregistered_bom"] = hardware.apply_fittings(
                doc["engineering_root"], doc, parts, bindings
            )
        report["unavailable"] = failed
        missing = set(range(len(doc["targets"]))) - set(bindings.values())
        report["unmapped"] = sorted(missing - {int(j) for j in report["replacements"]})
        report["matched_solids"] = len(doc["targets"]) - len(missing)
        if parts:
            with TemporaryDirectory(dir=output) as tmp:
                path = Path(tmp) / "assembly.step"
                mount_cad.write(path, parts, title=key)
                report.update(_inspect(path, doc, bindings))
                if report["unmapped"] or doc["free_faces"] or failed:
                    status = "partial"
                elif (
                    report.get("fittings", {}).get("issues")
                    or report["warnings"]
                    or report["replacements"]
                    or report["invalid"]
                    or report["deviations"]
                ):
                    status = "review"
                else:
                    status = "reproduced"
                filename = {
                    "partial": "partial.step",
                    "review": "review.step",
                    "reproduced": "assembly.step",
                }[status]
                report.update(
                    file=filename,
                    step_sha256=kit_files.digest(path),
                    bindings=bindings,
                    status=status,
                )
                if doc.get("compress_step"):
                    import zipfile

                    report["file"] = filename + ".zip"
                    report["uncompressed_bytes"] = path.stat().st_size
                    packed = output / report["file"]
                    with zipfile.ZipFile(packed, "x", zipfile.ZIP_DEFLATED, compresslevel=4) as z:
                        z.write(path, filename)
                    report["archive_sha256"] = kit_files.digest(packed)
                else:
                    path.rename(output / filename)
        else:
            report.update(status="missing")
    except Exception as exc:
        report.update(status="failed", error=str(exc))
    (output / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    return {k: v for k, v in report.items() if k not in ("bindings", "replacements")}


def build(
    root,
    output,
    ids,
    cache,
    *,
    offline=False,
    workers=2,
    downloads=6,
    supplied=None,
    compress_step=False,
):
    from collections import Counter

    check(1 <= workers <= 8, "Expected 1–8 CAD workers")
    docs, sources = kit_files.select(root, ids)
    output = Path(output)
    output.mkdir()
    paths, errors = kit_files.resolve(
        root, sources, cache, offline=offline, workers=downloads, supplied=supplied
    )
    report = dict(
        format="HKSOP-KitBuild/1",
        manufacturing_released=False,
        files=len(paths),
        all_kits=not ids,
        compress_step=compress_step,
        index_sha256=kit_files.digest(Path(root) / "assemblies" / "index.json"),
        supplier_files=sum(v["kind"] == "vendor" for v in sources.values()),
        unavailable=errors,
        kits={},
    )
    revised, digest = fittings.read(root, docs)
    report["fittings_index"] = digest
    jobs = []
    for key, doc in docs.items():
        folder = output / key
        folder.mkdir()
        doc["warnings"] = kit_files.warnings(doc, sources)
        doc["compress_step"] = compress_step
        doc["engineering_root"] = Path(root)
        doc["fittings"] = revised[key]
        jobs.append((doc, paths, folder))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for row in pool.map(_one, jobs):
            report["kits"][row["id"]] = row
            import sys

            print(
                len(report["kits"]),
                "/",
                len(jobs),
                row["id"],
                row["status"],
                file=sys.stderr,
                flush=True,
            )
    counts = dict(Counter(r["status"] for r in report["kits"].values()))
    report["counts"] = counts
    (output / "index.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    return dict(counts=counts, unavailable=errors, manufacturing_released=False)
