"""Build one STEP and one HKSOP mapping. No library or remote state is changed."""

import argparse
from pathlib import Path

from hksop_language import core

from hksop_creator import build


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
    cmds.add_parser("verify").add_argument("folder")
    args = cli.parse_args()
    try:
        if args.action == "demo":
            r = build.demo(args.output, args.height)
        elif args.action == "pack":
            r = build.pack(
                core.loads(args.recipe.read_text(encoding="utf-8")), args.step, args.output
            )
        else:
            r = build.verify(args.folder)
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
