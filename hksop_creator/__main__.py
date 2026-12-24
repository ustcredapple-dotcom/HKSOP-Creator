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
    args = cli.parse_args()
    try:
        if args.action in ("envelope", "inspect-step"):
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
