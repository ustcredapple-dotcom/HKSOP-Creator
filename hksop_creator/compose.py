"""Resolve one outstanding station at a time, leaving unchanged requests reusable."""

from hksop_language import core
from hksop_library import mounts

from hksop_creator import build


def select(source, station=None):
    """Accept a standalone wish or the unchanged result of a Layer layout."""
    if source.get("format") == mounts.WISH:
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


def compose(source, output, station=None):
    """Select the minimum set of compatible blocks and atomically make one module."""
    wish = select(source, station)
    plan = mounts.solve(wish)
    if plan["state"] != "candidate":
        return dict(plan, station=wish["station"], written=False)
    recipe = mounts.recipe(wish)
    build._geometry()
    from hksop_creator import mount_cad

    meta = recipe["mapping"]["meta"]["mount"]
    parts = mount_cad.assemble(meta)

    def writer(path):
        mount_cad.write(path, parts)

    result = build._create(recipe, output, writer)
    return dict(
        result,
        state="candidate",
        station=wish["station"],
        written=True,
        settings=plan["settings"],
        blocks=plan["blocks"],
        unverified=plan["unverified"],
    )
