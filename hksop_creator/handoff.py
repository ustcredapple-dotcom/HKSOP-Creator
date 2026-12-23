"""Batch creation and independent readback of original-control review models."""

import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language import core
from hksop_library import controls, handoff, mounts, review

from hksop_creator import compose


def _one(folder, wish, library, *, replay):
    if "configuration" not in controls.solve(wish):
        return handoff.outcome(wish), None
    mapping, step = (folder / k for k in handoff.names(wish))
    with TemporaryDirectory() as temp:
        root = Path(temp) / "preset"
        if replay and (step.exists() or mapping.exists()):
            root.mkdir()
            for src, name in ((mapping, review.REPORT), (step, review.STEP)):
                core.check(
                    src.is_file() and not src.is_symlink() and src.stat().st_nlink == 1,
                    "Unsafe or missing Creator model",
                )
                shutil.copyfile(src, root / name)
            doc = review.read(root)
            core.check(doc["wish_sha256"] == mounts.fingerprint(wish), "Wrong review binding")
            result = compose.verify(root, library=library)
        else:
            # One unavailable library, invalid solid or out-of-range payload
            # must not discard work for any of the other stations.
            try:
                result = compose.compose(wish, root, library=library)
            except (
                OSError,
                RuntimeError,
                ValueError,
                ArithmeticError,
                KeyError,
                TypeError,
                ImportError,
                IndexError,
                AttributeError,
            ) as exc:
                msg = "Original CAD check failed: " + (str(exc) or type(exc).__name__)
                return handoff.outcome(wish, unavailable=msg), None
            if not result["written"]:
                return handoff.outcome(wish, unavailable=result["reason"]), None
            core.check(not replay, "Missing previously returned model")
            doc = review.read(root)
            for name, dst in ((review.REPORT, mapping), (review.STEP, step)):
                shutil.copyfile(root / name, dst)
        geometry = result["geometry"]
        core.check(
            geometry["model_verified"] and not geometry["placement_allowed"],
            "Original STEP readback missing",
        )
        return handoff.outcome(wish, report=doc, solid_count=geometry["solid_count"]), doc


def _process(request, folder, library, *, replay):
    jobs, reports = {}, {}
    for key, wish in request["wishes"].items():
        jobs[key], report = _one(folder, wish, library, replay=replay)
        if report is not None:
            reports[key] = report
    answer = handoff.receipt(request, jobs)
    return handoff.check_receipt(request, answer, reports)


def create(request, output, *, library=None):
    """Publish a fresh receipt, including explicit replies for non-mirror work."""
    request = handoff.validate(request)
    target = Path(output)
    if target.exists() or target.is_symlink():
        raise FileExistsError(target)
    target.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=target.parent) as temp:
        folder = Path(temp) / "batch"
        folder.mkdir()
        answer = _process(request, folder, library, replay=False)
        for name, data in ((handoff.QUEUE, request), (handoff.ANSWER, answer)):
            (folder / name).write_text(core.dumps(data) + "\n", encoding="utf-8")
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        folder.rename(target)
    return answer


def verify(request, folder, *, library=None):
    """Read each actual STEP and compare decisions to a fresh, external request."""
    folder = Path(folder)
    request = handoff.validate(request)
    core.check(folder.is_dir() and not folder.is_symlink(), "Expected a Creator batch")
    for f in folder.iterdir():
        core.check(
            f.is_file() and not f.is_symlink() and f.stat().st_nlink == 1,
            "Expected regular Creator files",
        )
    original = core.loads((folder / handoff.QUEUE).read_text(encoding="utf-8"))
    core.check(mounts.fingerprint(original) == mounts.fingerprint(request), "Foreign batch")
    expected = _process(request, folder, library, replay=True)
    names = {handoff.QUEUE, handoff.ANSWER}
    for key, row in expected["jobs"].items():
        if row["state"] == "review_blocked":
            names.update(handoff.names(request["wishes"][key]))
    core.check({f.name for f in folder.iterdir()} == names, "Wrong Creator file set")
    answer = core.loads((folder / handoff.ANSWER).read_text(encoding="utf-8"))
    core.check(mounts.fingerprint(answer) == mounts.fingerprint(expected), "Creator replay differs")
    return expected
