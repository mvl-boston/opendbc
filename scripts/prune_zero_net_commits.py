#!/usr/bin/env python3
"""Drop branch commits whose removal does not change impact-path tree at HEAD."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BASE = "9f06a399733e0532778ba18fa7b9e34360f95d9f"


def run(*args: str, check: bool = True) -> str:
    p = subprocess.run(args, cwd=REPO, text=True, capture_output=True)
    if check and p.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{p.stdout}\n{p.stderr}")
    return p.stdout


def impact_paths() -> list[str]:
    p = Path("/tmp/delta_files.txt")
    return [ln for ln in p.read_text().splitlines() if ln and not ln.startswith(".github/")]


def main() -> int:
    paths = impact_paths()
    path_args = ["--", *paths] if paths else []
    total_dropped = 0
    while True:
        commits = [
            c
            for c in run("git", "rev-list", "--reverse", f"{BASE}..HEAD").splitlines()
            if c
        ]
        dropped_this_round = 0
        for c in commits:
            parent = run("git", "rev-parse", f"{c}^").strip()
            old_tip = run("git", "rev-parse", "HEAD").strip()
            p = subprocess.run(
                ["git", "rebase", "--onto", parent, c, "HEAD"],
                cwd=REPO,
                capture_output=True,
                text=True,
            )
            if p.returncode != 0:
                subprocess.run(["git", "rebase", "--abort"], cwd=REPO, capture_output=True)
                run("git", "checkout", "-B", "cursor/shared-history-delete-spbase-b944", old_tip, check=False)
                continue
            new_tip = run("git", "rev-parse", "HEAD").strip()
            diff = run("git", "diff", old_tip, new_tip, *path_args, check=False).strip()
            if not diff:
                total_dropped += 1
                dropped_this_round += 1
                print(f"DROPPED {c[:9]} kept_tip={new_tip[:9]}", flush=True)
            else:
                run("git", "checkout", "-B", "cursor/shared-history-delete-spbase-b944", old_tip)
        if not dropped_this_round:
            break
    n = run("git", "rev-list", "--count", f"{BASE}..HEAD").strip()
    print(f"DONE dropped={total_dropped} commits={n}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())