#!/usr/bin/env python3
"""List delete-spbase sub-commits inside each branch integration squash, by category."""
from __future__ import annotations

import re
import subprocess
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BASE = "9f06a399733e0532778ba18fa7b9e34360f95d9f"
DEL = "origin/delete-spbase"
INV = Path("/opt/cursor/artifacts/delete-spbase_cherry_picks_by_category.txt")
OUT = Path("/opt/cursor/artifacts/delete-spbase-integration-squash-inventory.md")
OUT_BY_CAT = Path("/opt/cursor/artifacts/delete-spbase-integration-by-category.md")

INTERNAL = ("mvl-boston", "Cursor Agent", "cursoragent@cursor.com", "composer")
SQUASH_RE = re.compile(
    r"delete-spbase integration \((\d+) commits? through ([0-9a-f]{7})\)", re.I
)


def run(*args: str) -> str:
    return subprocess.check_output(args, cwd=REPO, text=True)


def is_internal(author: str) -> bool:
    low = author.lower()
    return any(x.lower() in low for x in INTERNAL)


def load_categories() -> dict[str, str]:
    cats: dict[str, str] = {}
    cur = "UNCATEGORIZED"
    for line in INV.read_text().splitlines():
        m = re.match(r"^## ([A-Z0-9_]+)", line)
        if m:
            cur = m.group(1)
            continue
        if re.match(r"^[0-9a-f]{9}\s", line):
            cats[line.split()[0]] = cur
    return cats


def paths_for(sha: str) -> list[str]:
    return run("git", "diff-tree", "--no-commit-id", "--name-only", "-r", sha).splitlines()


def path_category(paths: list[str]) -> str:
    if not paths:
        return "UNCATEGORIZED"
    if all(p.startswith("opendbc/sunnypilot/car/honda/") for p in paths):
        return "SP_HONDA"
    if any(p.startswith("opendbc/sunnypilot/car/") for p in paths):
        return "SP_PLATFORM"
    if any(p.startswith("opendbc/car/honda/") or p == "opendbc/car/disable_ecu.py" for p in paths):
        return "HONDA_CORE_DEL"
    if any(p.startswith("opendbc/safety/") for p in paths):
        return "SAFETY_DEL"
    if any(p.startswith("opendbc/dbc/generator/honda/") for p in paths):
        return "DBC_HONDA_DEL"
    return "OTHER_DELTA"


def likely_error_fix(subj: str) -> bool:
    sl = subj.lower()
    return any(
        k in sl
        for k in (
            "fix ",
            "typo",
            "syntax",
            "revert ",
            "coverage",
            "mutation",
            "cppcheck",
            "whoops",
            "mistake",
            "indent",
            "parentheses",
            "sort",
            "trailing line",
            "remove last line",
            "carlist typo",
        )
    )


def main() -> None:
    delta = [
        ln
        for ln in Path("/tmp/delta_files.txt").read_text().splitlines()
        if ln and not ln.startswith(".github/")
    ]
    internal_queue: list[tuple[str, str, str]] = []
    for line in run(
        "git", "log", "--reverse", "--format=%H|%an", f"{BASE}..{DEL}", "--", *delta
    ).splitlines():
        sha, author = line.split("|", 1)
        if is_internal(author):
            subj = run("git", "log", "-1", "--format=%s", sha).strip()
            internal_queue.append((sha, author, subj))

    squashes = []
    for line in run(
        "git",
        "log",
        "--reverse",
        "--format=%H|%h|%s",
        f"{BASE}..HEAD",
        "--grep=delete-spbase integration",
    ).splitlines():
        bh, short, subj = line.split("|", 2)
        m = SQUASH_RE.search(subj)
        if not m:
            continue
        n, through7 = int(m.group(1)), m.group(2)
        batch = internal_queue[:n]
        internal_queue = internal_queue[n:]
        squashes.append(
            {"branch": bh, "short": short, "subj": subj, "n": n, "through7": through7, "batch": batch}
        )

    noop_internal = list(internal_queue)

    cats = load_categories()
    lines = [
        "# Integration squash sub-commit inventory",
        "",
        "Each section is one **`mvl-boston: delete-spbase integration`** commit on",
        "`cursor/shared-history-delete-spbase-b944`. Sub-commits are the original",
        "**delete-spbase** SHAs (mvl-boston / Cursor only) folded into that squash.",
        "",
        f"**Squash commits on branch:** {len(squashes)}  ",
        f"**Sub-commits listed:** {sum(s['n'] for s in squashes)}",
        "",
        "Full file: same content grouped by category at",
        "`/opt/cursor/artifacts/delete-spbase-integration-by-category.md`.",
        "",
    ]

    by_cat_all: dict[str, list[str]] = defaultdict(list)

    for i, sq in enumerate(squashes, 1):
        lines.append(f"## {i}. `{sq['short']}` ({sq['n']} commits → through `{sq['through7']}`)")
        lines.append(f"Branch SHA: `{sq['branch']}`")
        lines.append("")
        by_cat: dict[str, list[tuple[str, str, str]]] = defaultdict(list)
        for sha, author, subj in sq["batch"]:
            cat = cats.get(sha[:9], path_category(paths_for(sha)))
            by_cat[cat].append((sha, author, subj))
        for cat in sorted(by_cat.keys()):
            lines.append(f"### {cat}")
            for sha, author, subj in by_cat[cat]:
                tag = " `error/nit`" if likely_error_fix(subj) else ""
                line = f"- `{sha[:9]}` {author} — {subj}{tag}"
                lines.append(line)
                by_cat_all[cat].append(f"[{sq['short']}] `{sha[:9]}` {author} — {subj}{tag}")
            lines.append("")

    if noop_internal:
        lines.extend(
            [
                "---",
                f"## Absorbed internal commits (not in any integration squash): {len(noop_internal)}",
                "",
                "These mvl/Cursor delete-spbase commits were flushed with **empty tree diff** after",
                "op-honda-100-dev replay (effect already present). They are **not** on the branch as",
                "separate commits — only the squashed rows above exist.",
                "",
            ]
        )
        noop_cat: dict[str, int] = defaultdict(int)
        for sha, author, subj in noop_internal:
            cat = cats.get(sha[:9], path_category(paths_for(sha)))
            noop_cat[cat] += 1
        for cat, n in sorted(noop_cat.items(), key=lambda x: -x[1]):
            lines.append(f"- {cat}: {n}")
        noop_path = OUT.with_name("delete-spbase-integration-absorbed-noop.md")
        noop_lines = [f"# Absorbed noop internal commits ({len(noop_internal)})", ""]
        for sha, author, subj in noop_internal:
            cat = cats.get(sha[:9], path_category(paths_for(sha)))
            noop_lines.append(f"- `{sha[:9]}` **{cat}** {author} — {subj}")
        noop_path.write_text("\n".join(noop_lines))
        print(f"Also wrote {noop_path}")

    lines.extend(
        [
            "---",
            "## Category totals (inside all squashes)",
            "",
        ]
    )
    for cat in sorted(by_cat_all.keys(), key=lambda c: -len(by_cat_all[c])):
        lines.append(f"- **{cat}**: {len(by_cat_all[cat])}")

    lines.extend(
        [
            "",
            "## Minimal unsquash plan",
            "",
            "- **Do not resquash:** op-honda-100-dev replay + external-author commits (already individual on branch).",
            "- **Unsquash by category** (feature-sized): SP_HONDA, GAP_RUNTIME, HONDA_CORE_DEL functional ports.",
            "- **Keep batched** (error/nit tagged above): car_list typos, syntax/CI/safety test fixes, formatting.",
            "- **Merge commits** on delete-spbase: optional single synthetic commit per merge via `git diff M^1 M`.",
        ]
    )
    OUT.write_text("\n".join(lines))

    cat_lines = ["# Squashed sub-commits by category (all integration squashes)", ""]
    for cat in sorted(by_cat_all.keys(), key=lambda c: -len(by_cat_all[c])):
        cat_lines.append(f"## {cat} ({len(by_cat_all[cat])})")
        cat_lines.append("")
        cat_lines.extend(by_cat_all[cat])
        cat_lines.append("")
    OUT_BY_CAT.write_text("\n".join(cat_lines))

    print(f"Wrote {OUT} and {OUT_BY_CAT}")


if __name__ == "__main__":
    main()