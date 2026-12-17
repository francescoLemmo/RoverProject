#!/usr/bin/env python3
"""Export the three separate exam deliverable packages (RTSA, EDC, AES).

Aligned with ICD v5.0 and Traccia §5 (separate source/doc packages generated
from the unified development repository without build artifacts or vendor SDKs).

Copyright (C) 2026 Team MiniRover (RTSA / EDC / AES)
SPDX-License-Identifier: GPL-2.0-or-later
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

IGNORE_PATTERNS = shutil.ignore_patterns(
    "Debug",
    "Release",
    "build",
    ".pio",
    "ws_cube",
    "reference_st",
    "__pycache__",
    "*.o",
    "*.d",
    "*.exe",
    "*.out",
    "*.asv",
    "*.slxc",
    "slprj",
    "doxygen",
    "dist_deliverables",
    ".gitkeep",
)

DELIVERABLES: dict[str, list[str]] = {
    "minirover-rtsa": [
        "LICENSE",
        "docs/ICD_MiniRover_V5.md",
        "docs/minirover.dbc",
        "docs/official/Relazione_RTSA.md",
        "firmware/common",
        "firmware/stm32h7_supervisor",
        "firmware/stm32g4_supervisor",
        "firmware/stm32g0_motors",
    ],
    "minirover-edc": [
        "LICENSE",
        "docs/ICD_MiniRover_V5.md",
        "docs/official/Relazione_EDC.md",
        "matlab_edc",
        "tests/unit_edc",
    ],
    "minirover-aes": [
        "LICENSE",
        "README.md",
        "Doxyfile",
        "docs/ICD_MiniRover_V5.md",
        "docs/minirover.dbc",
        "docs/template_header.h",
        "docs/official/Relazione_AES.md",
        "firmware",
        "models_aes",
        "tests",
    ],
}


def copy_entry(src: Path, dst: Path, dry_run: bool) -> None:
    if not src.exists():
        print(f"  [SKIP optional/not yet created] {src}")
        return
    if dry_run:
        kind = "DIR " if src.is_dir() else "FILE"
        print(f"  [{kind}] {src} -> {dst}")
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    if src.is_dir():
        shutil.copytree(src, dst, ignore=IGNORE_PATTERNS, dirs_exist_ok=True)
    else:
        shutil.copy2(src, dst)


def export_all(repo_root: Path, out_dir: Path, dry_run: bool) -> None:
    for pkg_name, entries in DELIVERABLES.items():
        pkg_root = out_dir / pkg_name
        print(f"\n=== {pkg_name} ({pkg_root}) ===")
        if not dry_run and pkg_root.exists():
            shutil.rmtree(pkg_root)
        for rel in entries:
            copy_entry(repo_root / rel, pkg_root / rel, dry_run=dry_run)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Stage clean deliverable folders for RTSA, EDC, and AES (ICD v5.0)."
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("dist_deliverables"),
        help="Destination folder (default: dist_deliverables)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned copies without writing files.",
    )
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    out_dir = args.out if args.out.is_absolute() else (repo_root / args.out)
    export_all(repo_root, out_dir, dry_run=args.dry_run)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
