#!/usr/bin/env python3
"""
vendor_svj_migrate.py - copy the SVJ suspension migration into svj_migrate/
==========================================================================

The converter writes the unified suspension (SVJ spec section 25) with the SVJ
standard's own migration tool. This script copies that tool (and the three
small modules it needs) from the unpacked specification into the repository,
so conversion works without the specification folder. Run it again whenever
the standard's migration changes:

    python vendor_svj_migrate.py            # from svj_spec/SVJ-standard-vehicle-json-main/svj-py/svj
    python vendor_svj_migrate.py <spec root>

Source: https://github.com/RFloEng/SVJ-standard-vehicle-json (Apache-2.0).
"""
import ast
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEST = HERE / "svj_migrate"
DEFAULT_ROOT = HERE / "svj_spec" / "SVJ-standard-vehicle-json-main"
HEADER = '"""{what}\nVendored from RFloEng/SVJ-standard-vehicle-json svj-py/svj/ (Apache-2.0); regenerate with vendor_svj_migrate.py."""\n'


def naming_module(src: str) -> str:
    """The part-name vocabulary (constraints_check.py): tables and canonical_part_id()."""
    lines = src.splitlines()
    tree = ast.parse(src)
    start = next(i for i, l in enumerate(lines) if l.startswith("_SIDE_SUFFIX"))
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "canonical_part_id")
    body = "\n".join(lines[start:fn.end_lineno])
    return HEADER.format(what="Part-name vocabulary of the SVJ standard (spec 24.2).") + "import re\n\n" + body + "\n"


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_ROOT
    lib = root / "svj-py" / "svj"
    if not (lib / "migrate_suspension.py").is_file():
        sys.exit(f"svj-py/svj/migrate_suspension.py not found under {root}")
    DEST.mkdir(exist_ok=True)

    (DEST / "naming.py").write_text(naming_module((lib / "constraints.py").read_text(encoding="utf-8")), encoding="utf-8")

    mig = (lib / "migrate_suspension.py").read_text(encoding="utf-8")
    old = ("from svj import constraints as cc\n"
           "from svj.multibody import infer_joint_types\n"
           "from svj.suspension_view import")
    if old not in mig:
        sys.exit("migrate_suspension.py: import block not recognised")
    mig = mig.replace(old, "from . import naming as cc\nfrom .multibody import infer_joint_types\nfrom .suspension_view import", 1)
    (DEST / "migrate_suspension.py").write_text(mig, encoding="utf-8")

    view = (lib / "suspension_view.py").read_text(encoding="utf-8")
    if "from svj.multibody import infer_joint_types" not in view:
        sys.exit("suspension_view.py: import block not recognised")
    (DEST / "suspension_view.py").write_text(
        view.replace("from svj.multibody import infer_joint_types", "from .multibody import infer_joint_types"), encoding="utf-8")

    (DEST / "multibody.py").write_text((lib / "multibody.py").read_text(encoding="utf-8"), encoding="utf-8")
    (DEST / "frame.py").write_text(
        HEADER.format(what="SAE J670 <-> ISO 8855 conversion of an SVJ document (spec 2.1, v0.109).")
        + (lib / "frame.py").read_text(encoding="utf-8").split("\n", 1)[1], encoding="utf-8")
    (DEST / "__init__.py").write_text(
        HEADER.format(what="The SVJ standard's suspension migration (corner section -> bodies, joints, elements).")
        + "from .migrate_suspension import migrate\n\n__all__ = [\"migrate\"]\n", encoding="utf-8")
    print(f"svj_migrate/ written from {lib}")


if __name__ == "__main__":
    main()
