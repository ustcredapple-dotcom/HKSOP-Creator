"""Resolve one outstanding station at a time, leaving unchanged requests reusable."""

from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language import core
from hksop_library import controls, mounts, review

from hksop_creator import build


def select(source, station=None):
    """Accept a standalone wish or the unchanged result of a Layer layout."""
    if source.get("format") in (mounts.WISH, controls.WISH):
        core.check(station in (None, source["station"]), "Wrong station")
        return source
    core.check(
        source.get("state") != "fail", "Resolve the layout conflict before composing a module"
    )
    wishes = source.get("wishes")
    core.check(isinstance(wishes, dict) and wishes, "No outstanding mount wish")
    if station is None:
        core.check(len(wishes) == 1, "Choose a station with --station")
        station = next(iter(wishes))
    core.check(station in wishes and wishes[station]["station"] == station, "Unknown mount station")
    wish = wishes[station]
    core.check(
        source.get("source_sha256") == wish.get("project_sha256"), "Project and station disagree"
    )
    return wish


def compose(source, output, station=None, *, library=None):
    """Make a review from the original registered STEP poses or leave the wish open."""
    wish = mounts.exact(select(source, station))
    plan = controls.solve(wish)
    result = dict(plan, station=wish["station"], written=False)
    if "configuration" not in plan:
        return result
    target = Path(output)
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Output already exists: {target}")
    try:
        root = review.attached(library)
        build._geometry()
        from hksop_creator import original_cad

        assembly = original_cad.Assembly(plan, root).build()
    except core.Unknown as exc:
        return dict(result, state="unknown", reason=str(exc))
    target.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=target.parent) as temp:
        folder = Path(temp) / "preset"
        folder.mkdir()
        path = folder / review.STEP
        original_cad.step.write(path, assembly.parts)
        doc = review.document(wish, assembly.revision, review.step_info(path))
        geometry = original_cad.inspect(path, wish, assembly)
        (folder / review.REPORT).write_text(core.dumps(doc) + "\n", encoding="utf-8")
        review.read(folder)
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        folder.rename(target)
    return dict(
        result,
        written=True,
        step=doc["step"],
        library_revision=assembly.revision,
        geometry=geometry,
    )


def verify(folder, *, library=None):
    """Reconstruct original poses and measure the actual exchange, never trust a cached result."""
    doc = review.read(folder)
    build._geometry()
    from hksop_creator import original_cad

    assembly = original_cad.Assembly(doc["solution"], library).build()
    geometry = original_cad.inspect(Path(folder) / review.STEP, doc["wish"], assembly)
    return dict(
        doc["solution"],
        station=doc["wish"]["station"],
        step=doc["step"],
        geometry=geometry,
        library_revision=assembly.revision,
    )
