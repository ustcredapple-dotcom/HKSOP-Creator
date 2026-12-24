"""Fit nominal hardware in part coordinates. Keep BOM quantities and evidence per occurrence."""

import json
import math
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np
from hksop_language.core import check
from hksop_library import fittings, kit_files
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopAbs import TopAbs_SOLID

from hksop_creator import cad, envelope, kit_build


def _fact(solid):
    prop = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, prop)
    surface = GProp_GProps()
    BRepGProp.SurfaceProperties_s(solid, surface)
    return dict(
        volume_mm3=prop.Mass(),
        area_mm2=surface.Mass(),
        center_mm=list(prop.CentreOfMass().Coord()),
        bounds_mm=list(envelope._bounds(solid)),
    )


def _frame(base, axis, x_dir=None):
    z = np.asarray(axis, dtype=float)
    check(z.shape == (3,) and abs(np.linalg.norm(z) - 1) < 1e-5, "Expected unit axis")
    z = z / np.linalg.norm(z)
    x = np.asarray(
        x_dir if x_dir is not None else ([1, 0, 0] if abs(z[0]) < 0.8 else [0, 1, 0]), dtype=float
    )
    x = x - z * (z @ x)
    check(np.linalg.norm(x) > 1e-6, "Invalid clocking direction")
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z, base)).flatten().tolist()


def _matrix(tr):
    return [tr.Value(i, j) for i in range(1, 4) for j in range(1, 5)]


def _save(solid, path):
    check(BRepCheck_Analyzer(solid).IsValid() and cad.volume(solid) > 0, "Invalid custom solid")
    with cad._quiet():
        writer = STEPControl_Writer()
        check(writer.Transfer(solid, STEPControl_AsIs) == IFSelect_RetDone, "Part transfer failed")
        check(writer.Write(str(path)) == IFSelect_RetDone, "Part write failed")
    actual = cad.read(path)
    check(len(list(cad.shapes(actual, TopAbs_SOLID))) == 1, "Disconnected design part")
    check(
        abs(cad.volume(actual) - cad.volume(solid)) <= max(0.0001, cad.volume(solid) * 1e-5),
        "Lost volume on readback",
    )
    return kit_files.digest(path)


def _cap(d):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

    length = d["length"]
    stem = BRepPrimAPI_MakeCylinder(d["diameter"] / 2, length).Shape()
    head = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(0, 0, length), gp_Dir(0, 0, 1)), d["head_diameter"] / 2, d["head_height"]
    ).Shape()
    s = BRepAlgoAPI_Fuse(stem, head).Shape()
    if "socket_af" in d:
        end = length + d["head_height"]
        poly = BRepBuilderAPI_MakePolygon()
        for i in range(6):
            a = math.pi * i / 3
            r = d["socket_af"] / math.sqrt(3)
            poly.Add(gp_Pnt(r * math.cos(a), r * math.sin(a), end - d["socket_depth"]))
        poly.Close()
        face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
        tool = BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, d["socket_depth"] + 1)).Shape()
        s = BRepAlgoAPI_Cut(s, tool).Shape()
    return s


@lru_cache(maxsize=100)
def _stock_part(root, key):
    entries = fittings.stock(root)
    info = entries[key]
    if "file" not in info:
        return _cap(info["dim"])
    path = Path(root) / "fasteners" / info["file"]
    check(kit_files.digest(path) == info["sha256"] and not path.is_symlink(), "Wrong fastener")
    return cad.read(path)


def _apply(parts, req, root):
    frame = _frame(req["base"], req["axis"], req.get("x_dir"))
    return kit_build._pose(_stock_part(root, req["id"]), frame)


def _encode_change(name, part, source, doc, folder):
    if source.IsPartner(part):
        diff = (
            part.Location()
            .Transformation()
            .Multiplied(source.Location().Transformation().Inverted())
        )
        return dict(kind="move", matrix=_matrix(diff))
    prefix = name.partition("_")[0]
    check(prefix.isdigit() and "_review_" not in name, "Cannot export a vendor revision")
    idx = int(prefix)
    ref = next(
        (
            row
            for row in doc["occurrences"]
            if any(j == idx for grp in row["poses"] for i, j in grp["pairs"])
        ),
        None,
    )
    check(ref is not None and ref["sha256"] in doc["custom_files"], "Expected a custom source")
    frame = next(grp["transform"] for grp in ref["poses"] if any(j == idx for _, j in grp["pairs"]))
    m = np.array(frame).reshape(3, 4)
    local = np.column_stack((m[:, :3].T, -m[:, :3].T @ m[:, 3])).flatten().tolist()
    file = folder / (name + ".step")
    h = _save(kit_build._pose(part, local), file)
    return dict(
        kind="design",
        id=ref["id"],
        original=ref["sha256"],
        matrix=frame,
        sha256=h,
        source_name=file.name,
        volume_mm3=cad.volume(part),
    )


def _json(v):
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, np.generic):
        return v.item()
    raise TypeError(type(v).__name__)


def _compile(job):
    doc, paths, root, folder, counts, stock, motor, prior = job
    key = doc["id"]
    try:
        from hksop_creator import holder_datums, joint_hardware, post_hardware

        parts, bindings, failed = kit_build._assemble(doc, paths)
        existing, remaining = fittings.existing(doc, counts)
        check(set(existing) <= parts.keys(), "Existing hardware absent")
        remaining = Counter(remaining)
        specs = {k: stock[k]["dim"] for k in counts if "dim" in stock[k]}
        plan = dict(
            format=fittings.FORMAT,
            id=key,
            assembly_sha256=doc["source_sha256"],
            bom=counts,
            existing=existing,
            added=[],
            changes={},
            steps={},
            manufacturing_released=False,
        )
        positions = set()

        def place(requests, category):
            for req in requests:
                k = req["id"]
                check(k in specs and remaining[k] > 0, f"Unlisted or exhausted fastener {k}")
                base = [float(x) for x in req["base"]]
                axis = np.array(req["axis"], dtype=float)
                check(
                    len(base) == 3
                    and np.isfinite(base).all()
                    and abs(np.linalg.norm(axis) - 1) < 0.0001,
                    "Bad mounting vector",
                )
                check(req["hosts"] and all(h in parts for h in req["hosts"]), "Unknown mating part")
                site = tuple(round(v, 4) for v in base + list(axis))
                check(site not in positions, "Coincident fastener poses")
                positions.add(site)
                name = f"HW_{k}_{counts[k] - remaining[k] + 1:02d}"
                item = dict(
                    req,
                    label=name,
                    base=base,
                    axis=(axis / np.linalg.norm(axis)).tolist(),
                    basis=stock[k]["basis"],
                    category=category,
                )
                parts[name] = _apply(parts, item, root)
                plan["added"].append(item)
                remaining[k] -= 1

        if prior and doc["substitutions"] and motor:
            import shutil

            source = prior / key
            old = fittings.validate(json.loads((source / "fittings.json").read_text()), doc, counts)
            old_drive = old["steps"]["drive"]
            check(
                all(v.get("changed") for v in old_drive["motors"].values()),
                "Incomplete drive revision",
            )
            for n, ch in old["changes"].items():
                base = parts[n]
                if ch["kind"] == "design":
                    file = source / (n + ".step")
                    check(
                        ch["source_name"] == file.name
                        and not file.is_symlink()
                        and kit_files.digest(file) == ch["sha256"],
                        "Mismatched drive input",
                    )
                    shutil.copyfile(file, folder / file.name)
                    base = cad.read(file)
                parts[n] = kit_build._pose(base, ch["matrix"])
            plan["changes"] = old["changes"]
            plan["steps"]["drive"] = old_drive
            place([req for req in old["added"] if req["category"] == "drive"], "drive")
        elif doc["substitutions"] and motor:
            from hksop_creator import hx_mount

            changed, reqs, meta = hx_mount.upgrade(doc, parts.copy(), dict(+remaining), specs)
            for name, shape in changed.items():
                plan["changes"][name] = _encode_change(name, shape, parts[name], doc, folder)
            parts.update(changed)
            plan["steps"]["drive"] = meta
            place(reqs, "drive")
        for item in doc["occurrences"]:
            if item["id"] not in ("custom-fc-kz-r3-a", "custom-fc-mft-r3-a"):
                continue
            k = "new-hardware-f0579b934c7c"
            group = item["poses"][0]
            i, j = group["pairs"][0]
            host = f"{j:04d}_{item['id']}_{item['instance']}_{i}"
            if host in parts and remaining[k] == 1:
                m = np.array(group["transform"]).reshape(3, 4)
                place(
                    [
                        dict(
                            id=k,
                            base=(m @ [0, 8, 14, 1]).tolist(),
                            axis=(-m[:, 2]).tolist(),
                            hosts=[host],
                            interface_only=True,
                            note="R3 转接板底部 M4×10。夹厚 6 mm，向上旋入 4 mm，接收孔及原件待核。",
                        )
                    ],
                    "holder",
                )
                plan["steps"]["constraints"] = {k: "CS30-XY1D 为曲面，未核原件接合。"}
        for name, module in [
            ("post", post_hardware),
            ("holder", holder_datums),
            ("joint", joint_hardware),
        ]:
            if not +remaining:
                break
            active = {k: s for k, s in specs.items() if k not in fittings.BOARD_TRIAL}
            reqs, meta = module.plan(doc, parts.copy(), dict(+remaining), active)
            plan["steps"][name] = meta
            place(reqs, name)
        candidates = plan["steps"].get("post", {}).get("board_candidates", [])
        keys = [k for k in remaining if remaining[k] and k in fittings.BOARD_TRIAL]
        if len(keys) == 1 and len(candidates) == remaining[keys[0]]:
            k = keys[0]
            if all(abs(b["grip_mm"] - fittings.BOARD_TRIAL[k]) < 0.001 for b in candidates):
                for b in candidates:
                    axis = np.array(b["axis"])
                    place(
                        [
                            dict(
                                id=k,
                                base=(np.array(b["point"]) - 6 * axis).tolist(),
                                axis=axis.tolist(),
                                hosts=[b["host"]],
                                candidate=True,
                                note=f"试装 M6×{fittings.BOARD_TRIAL[k] + 6}，板下伸出 6 mm。母板孔和有效牙深未核，不能作为订货长度。",
                            )
                        ],
                        "board_trial",
                    )
                for b in candidates:
                    b["condition"] = "仅按 6 mm 名义伸入量配试装螺钉，实板待核。"
                plan["steps"].setdefault("constraints", {})[k] = "未定长度，按母板复核后替换。"
        supplemental = json.loads((root / "fasteners" / "fixed-joints.json").read_text()).get(
            key, []
        )
        if supplemental:
            place(supplemental, "specified")
            for req in supplemental:
                if req.get("interface_only"):
                    plan["steps"].setdefault("constraints", {})[req["id"]] = (
                        "仅有安装接口，接收原件待核。"
                    )
        plan["pending"] = dict(+remaining)
        plan["unavailable"] = sorted(failed)
        fittings.validate(plan, doc, counts)
        (folder / "fittings.json").write_text(
            json.dumps(plan, indent=2, ensure_ascii=False, allow_nan=False, default=_json) + "\n"
        )
        return dict(
            id=key,
            bom=sum(counts.values()),
            existing=len(existing),
            added=len(plan["added"]),
            pending=remaining.total(),
            changed=len(plan["changes"]),
        )
    except Exception as exc:
        import traceback

        (folder / "error.log").write_text(traceback.format_exc())
        return dict(id=key, error=str(exc))


def plan(root, output, ids, cache, *, workers=2, offline=False, motor=True, prior=None):
    import sys

    docs, sources = kit_files.select(root, ids)
    paths, errors = kit_files.resolve(root, sources, cache, offline=offline, workers=6)
    check(
        not any(sources[k]["kind"] != "supplied" for k in errors),
        "Missing required reference source",
    )
    stock = fittings.stock(root)
    bom = fittings.bom_lines(root, stock)
    output.mkdir()
    jobs = []
    for key, doc in docs.items():
        folder = output / key
        folder.mkdir()
        doc["custom_files"] = {
            h for h, val in sources.items() if val["kind"] in ("part", "revision")
        }
        jobs.append(
            (doc, paths, root, folder, bom[key], {k: stock[k] for k in bom[key]}, motor, prior)
        )
    result = {}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for r in pool.map(_compile, jobs):
            result[r["id"]] = r
            print(len(result), len(jobs), r, file=sys.stderr, flush=True)
    (output / "index.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    return dict(
        records=len(result),
        errors=sum("error" in v for v in result.values()),
        manufacturing_released=False,
    )


def apply_fittings(root, doc, parts, bindings):
    """Build the revision from verified local designs and fresh manufacturer solids."""
    plan = doc["fittings"]
    updated = {}
    for name, change in plan["changes"].items():
        if name not in parts:
            continue
        if change["kind"] == "design":
            h = change["sha256"]
            path = root / "fittings" / "parts" / (h + ".step")
            new = kit_build._original(path, h)
            check(
                len(new) == 1
                and abs(cad.volume(new[0]) - change["volume_mm3"])
                < max(0.0002, change["volume_mm3"] * 0.00001),
                "Wrong revised shape",
            )
            solid = new[0]
        else:
            solid = parts[name]
        parts[name] = kit_build._pose(solid, change["matrix"])
        updated[name] = _fact(parts[name])
    for item in plan["added"]:
        if not all(n in parts for n in item["hosts"]):
            continue
        key = item["label"]
        check(key not in parts, "Repeated hardware")
        parts[key] = _apply(parts, item, root)
        bindings[key] = None
        updated[key] = _fact(parts[key])
    doc["revision_targets"] = updated
    return fittings.summary(doc, plan, bindings)


def pack(root, folders, out):
    """Freeze a reviewed selection of per-kit plans. No downloaded geometry is copied."""
    import shutil

    docs, sources = kit_files.select(root, [])
    stock = fittings.stock(root)
    counts = fittings.bom_lines(root, stock)
    plans, parts = out / "plans", out / "parts"
    out.mkdir()
    plans.mkdir()
    parts.mkdir()
    idx = dict(
        format=fittings.FORMAT,
        manufacturing_released=False,
        bindings={
            n: kit_files.digest(root / n)
            for n in ("library.json", "assemblies/index.json", "fasteners/manifest.json")
        },
        kits={},
    )
    for k, doc in docs.items():
        file = next(
            (p / k / "fittings.json" for p in folders if (p / k / "fittings.json").is_file()), None
        )
        check(file is not None, f"Missing registration {k}")
        plan = fittings.validate(json.loads(file.read_text()), doc, counts[k])
        for name, spec in plan["changes"].items():
            if spec["kind"] == "design":
                h = spec["sha256"]
                path = file.parent / spec.pop("source_name")
                check(
                    path.name == name + ".step"
                    and path.parent == file.parent
                    and not path.is_symlink(),
                    "Invalid part name",
                )
                check(kit_files.digest(path) == h, "Changed STEP")
                check(
                    spec["original"] in sources
                    and sources[spec["original"]]["kind"] in ("part", "revision"),
                    "Not a project part",
                )
                dest = parts / (h + ".step")
                if not dest.exists():
                    shutil.copyfile(path, dest)
            else:
                check(spec["kind"] == "move", "Invalid design action")
        dest = plans / (k + ".json")
        dest.write_text(json.dumps(plan, ensure_ascii=False, allow_nan=False, indent=1) + "\n")
        idx["kits"][k] = dict(
            sha256=kit_files.digest(dest),
            hardware=sum(plan["bom"].values()),
            existing=len(plan["existing"]),
            added=len(plan["added"]),
            pending=sum(plan["pending"].values()),
            revised=len(plan["changes"]),
        )
    (out / "index.json").write_text(json.dumps(idx, ensure_ascii=False, indent=2) + "\n")
    return dict(kits=len(docs), parts=len(list(parts.glob("*.step"))), manufacturing_released=False)
