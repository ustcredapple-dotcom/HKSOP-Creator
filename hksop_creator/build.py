"""A module is one complete STEP file paired with one ordinary mapping request."""

import shutil
from importlib.resources import files
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language import core, matrix
from hksop_library import module, mounts


def _geometry():
    try:
        from hksop_creator import cad
    except ImportError as exc:
        raise core.Unknown("STEP operations require installation with the cad extra") from exc
    return cad


def _inspect(step, meta):
    report = _geometry().inspect(step, meta["layout"])
    if mounts.is_mount(meta):
        from hksop_creator import mount_cad

        report["mount"] = mount_cad.inspect(step, meta["mount"])
    return report


def _create(recipe, output, write):
    core.keys(recipe, "mapping layout revision evidence models")
    target = Path(output)
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Output already exists: {target}")
    doc = matrix.document(recipe["mapping"])
    meta = doc.setdefault("meta", {})
    core.check(
        not {"layout", "step", "module", "resolution"} & meta.keys(),
        "Use an unbound source mapping",
    )
    meta["module"] = dict(
        format=module.FORMAT, id=doc["id"], revision=recipe["revision"], evidence=recipe["evidence"]
    )
    meta["layout"] = recipe["layout"]
    meta["manufacturing_released"] = False
    module.validate_layout(doc, meta["layout"])
    request = dict(document=doc, models=recipe["models"])
    target.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=target.parent) as temp:
        folder = Path(temp) / "package"
        folder.mkdir()
        step = folder / module.STEP_NAME
        write(step)
        meta["step"] = module.step_info(step)
        report = _inspect(step, meta)
        (folder / module.MAP_NAME).write_text(core.dumps(request) + "\n", encoding="utf-8")
        module.read(folder)
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        folder.rename(target)
    return dict(
        module=meta["module"], step=meta["step"], geometry=report, manufacturing_released=False
    )


def pack(recipe, step, output):
    path = Path(step)
    core.check(path.is_file() and not path.is_symlink(), "Expected a local STEP file")
    return _create(core.loads(core.dumps(recipe)), output, lambda dst: shutil.copyfile(path, dst))


def verify(folder, *, library=None):
    from hksop_library import review

    if (Path(folder) / review.REPORT).exists():
        from hksop_creator import compose

        return compose.verify(folder, library=library)
    doc = module.read(folder)["document"]
    check = _inspect(Path(folder) / module.STEP_NAME, doc["meta"])
    return dict(module=doc["meta"]["module"], geometry=check, manufacturing_released=False)


def demo(output, height="62.5"):
    data = core.loads(files("hksop_creator").joinpath("pair.json").read_text(encoding="utf-8"))
    value = {"62.5": core.loads("62.5"), "75": 75}[height]
    data["layout"]["height_mm"] = value
    data["mapping"]["id"] = "Pair625" if height == "62.5" else "Pair750"
    return _create(data, output, lambda dst: _geometry().demo(dst, value))
