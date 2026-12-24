"""Build one STEP and one HKSOP mapping. No library or remote state is changed."""

import argparse
from pathlib import Path

from hksop_language import core

from hksop_creator import build, compose, handoff


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cmds = cli.add_subparsers(dest="action", required=True)
    d = cmds.add_parser("demo")
    d.add_argument("output")
    d.add_argument("--height", choices=["62.5", "75"], default="62.5")
    p = cmds.add_parser("pack")
    p.add_argument("recipe", type=Path)
    p.add_argument("step")
    p.add_argument("output")
    c = cmds.add_parser(
        "compose",
        aliases=["create-customize"],
        help="Model a Layer preset for review, using original Library STEP only",
    )
    c.add_argument("input", type=Path)
    c.add_argument("output")
    c.add_argument("--station")
    c.add_argument("--library", type=Path, help="Attached original Library directory")
    batch = cmds.add_parser("handoff", help="Process every outstanding station in a Layer batch")
    batch.add_argument("input", type=Path)
    batch.add_argument("output", type=Path)
    batch.add_argument("--library", type=Path)
    batch.add_argument(
        "--replay", action="store_true", help="Reopen and check all returned STEP files"
    )
    v = cmds.add_parser("verify")
    v.add_argument("folder")
    v.add_argument("--library", type=Path)
    e = cmds.add_parser("envelope", help="Build review-only STEP box envelopes")
    e.add_argument("output", type=Path, help="New directory for digest-named reference files")
    e.add_argument("sources", nargs="+", type=Path)
    e = cmds.add_parser("inspect-step", help="Check unbundled STEP solids and dimensions")
    e.add_argument("sources", nargs="+", type=Path)
    scan = cmds.add_parser("measure-parts", help="Measure STEP occurrences for registration")
    scan.add_argument("output", type=Path)
    scan.add_argument("sources", nargs="+", type=Path)
    reg = cmds.add_parser("register-kit", help="Recover rigid assembly poses for review")
    reg.add_argument("root", type=Path)
    reg.add_argument("measurements", type=Path)
    reg.add_argument("output", type=Path)
    reg.add_argument("ids", nargs="*")
    kits = cmds.add_parser("assemble-kits", help="Reconstruct named 3D assemblies")
    kits.add_argument("output", type=Path)
    kits.add_argument("ids", nargs="*")
    kits.add_argument("--root", type=Path, required=True)
    kits.add_argument("--cache", type=Path, required=True)
    kits.add_argument("--supplied", type=Path, help="Optional user-owned originals by digest")
    kits.add_argument("--compress-step", action="store_true", help="One lossless ZIP per STEP")
    kits.add_argument("--offline", action="store_true")
    kits.add_argument("--all", action="store_true")
    kits.add_argument("--workers", type=int, default=2)
    kits.add_argument("--downloads", type=int, default=6)
    fit = cmds.add_parser("plan-fittings", help="Compile HX mounting changes and BOM poses")
    fit.add_argument("output", type=Path)
    fit.add_argument("ids", nargs="*")
    fit.add_argument("--root", type=Path, required=True)
    fit.add_argument("--cache", type=Path, required=True)
    fit.add_argument("--offline", action="store_true")
    fit.add_argument("--prior-drive", type=Path)
    fit.add_argument("--without-drive", action="store_true")
    fit.add_argument("--workers", type=int, default=2)
    pack = cmds.add_parser("pack-fittings", help="Freeze audited part and hardware plans")
    pack.add_argument("output", type=Path)
    pack.add_argument("folders", nargs="+", type=Path)
    pack.add_argument("--root", type=Path, required=True)
    audit = cmds.add_parser("check-fittings", help="Check added hardware and moved motor screws")
    audit.add_argument("folder", type=Path)
    audit.add_argument("ids", nargs="*")
    audit.add_argument("--root", type=Path, required=True)
    audit.add_argument("--all-parts", action="store_true")
    audit.add_argument("--workers", type=int, default=2)
    args = cli.parse_args()
    try:
        if args.action == "check-fittings":
            from hksop_creator import fastener_check

            rows = fastener_check.audit(
                args.folder, args.ids, args.root, args.workers, args.all_parts
            )
            print(core.dumps(rows))
            return int(any(r["unknown"] or r["overlap"] for r in rows))
        if args.action == "pack-fittings":
            from hksop_creator import hardware

            print(core.dumps(hardware.pack(args.root, args.folders, args.output)))
            return 0
        if args.action == "plan-fittings":
            from hksop_creator import hardware

            result = hardware.plan(
                args.root,
                args.output,
                args.ids,
                args.cache,
                workers=args.workers,
                offline=args.offline,
                motor=not args.without_drive,
                prior=args.prior_drive,
            )
            print(core.dumps(result))
            return int(bool(result["errors"]))
        if args.action == "assemble-kits":
            from hksop_creator import kit_build

            core.check(bool(args.ids) != args.all, "Provide kit IDs or --all")
            result = kit_build.build(
                args.root,
                args.output,
                args.ids,
                args.cache,
                offline=args.offline,
                workers=args.workers,
                downloads=args.downloads,
                supplied=args.supplied,
                compress_step=args.compress_step,
            )
            print(core.dumps(result))
            return int(set(result["counts"]) != {"reproduced"})
        elif args.action == "register-kit":
            from hksop_creator import fit

            fit.batch(args.root, args.measurements, args.output, args.ids)
            return 0
        elif args.action == "measure-parts":
            from hksop_creator import registration

            args.output.mkdir(exist_ok=True)
            failed = False
            for source in args.sources:
                try:
                    print(core.dumps(registration.scan(source, args.output)), flush=True)
                except (RuntimeError, ValueError, ArithmeticError, OSError) as exc:
                    failed = True
                    print(core.dumps(dict(source=source.name, error=str(exc))), flush=True)
            return int(failed)
        elif args.action in ("envelope", "inspect-step"):
            from hksop_creator import envelope

            if args.action == "envelope":
                args.output.mkdir()
            r = []
            for source in args.sources:
                try:
                    if args.action == "envelope":
                        digest = envelope._hash(source)
                        target = args.output / (digest + ".step")
                        report = envelope.write(source, target)
                        core.check(report["source_sha256"] == digest, "Input changed")
                    else:
                        report = envelope.measure(source)
                    r.append(dict(source=source.name, **report))
                except (ValueError, OSError, RuntimeError, ArithmeticError) as exc:
                    r.append(dict(source=source.name, error=str(exc)))
            print(core.dumps(r))
            return int(any("error" in item for item in r))
        elif args.action == "handoff":
            fn = handoff.verify if args.replay else handoff.create
            r = fn(
                core.loads(args.input.read_text(encoding="utf-8")),
                args.output,
                library=args.library,
            )
        elif args.action == "demo":
            r = build.demo(args.output, args.height)
        elif args.action == "pack":
            r = build.pack(
                core.loads(args.recipe.read_text(encoding="utf-8")), args.step, args.output
            )
        elif args.action in ("compose", "create-customize"):
            r = compose.compose(
                core.loads(args.input.read_text(encoding="utf-8")),
                args.output,
                args.station,
                library=args.library,
            )
        else:
            r = build.verify(args.folder, library=args.library)
    except (
        ValueError,
        RuntimeError,
        AttributeError,
        OSError,
        KeyError,
        ArithmeticError,
        TypeError,
        IndexError,
    ) as exc:
        cli.error(str(exc))
    print(core.dumps(r))
    return int(args.action in ("compose", "create-customize") and not r["written"])


if __name__ == "__main__":
    raise SystemExit(main())
