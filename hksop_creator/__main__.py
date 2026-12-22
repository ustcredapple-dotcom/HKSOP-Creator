"""Build one STEP and one HKSOP mapping. No library or remote state is changed."""

import argparse
from pathlib import Path

from hksop_language import core

from hksop_creator import build, compose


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
    c = cmds.add_parser("compose", help="Turn a Layer mount wish into a new, verified preset")
    c.add_argument("input", type=Path)
    c.add_argument("output")
    c.add_argument("--station")
    cmds.add_parser("verify").add_argument("folder")
    args = cli.parse_args()
    try:
        if args.action == "demo":
            r = build.demo(args.output, args.height)
        elif args.action == "pack":
            r = build.pack(
                core.loads(args.recipe.read_text(encoding="utf-8")), args.step, args.output
            )
        elif args.action == "compose":
            r = compose.compose(
                core.loads(args.input.read_text(encoding="utf-8")), args.output, args.station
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
    return int(args.action == "compose" and not r["written"])


if __name__ == "__main__":
    raise SystemExit(main())
