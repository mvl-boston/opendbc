#!/usr/bin/env python3
"""Rewrite shared-history branch: base + 100-dev picks + delete-spbase by category (no squashes)."""
from __future__ import annotations

import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BASE = "9f06a399733e0532778ba18fa7b9e34360f95d9f"
DEL = "origin/delete-spbase"
DEV = "origin/op-honda-100-dev"
DEV_ROOT = "66b4002800e30b0ca28f91f73e7dd872da147c76"
INV = Path("/opt/cursor/artifacts/delete-spbase_cherry_picks_by_category.txt")
TSV = Path("/opt/cursor/artifacts/shared-history-commit-categories.tsv")
LOG = Path("/agent/repos/opendbc/rewrite-unsquashed.log")

CATEGORY_ORDER = (
    "GAP_RUNTIME",
    "SP_HONDA",
    "SP_PLATFORM",
    "HONDA_CORE_DEL",
    "SAFETY_DEL",
    "DBC_HONDA_DEL",
    "OTHER_DELTA",
    "UNCATEGORIZED",
)

DEV_PATH_PREFIXES = (
    "opendbc/car/honda/",
    "opendbc/car/disable_ecu.py",
    "opendbc/dbc/generator/honda/",
    "opendbc/safety/",
    "opendbc/car/tests/",
)


def run(*args: str, check: bool = True) -> str:
    p = subprocess.run(args, cwd=REPO, text=True, capture_output=True)
    if check and p.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{p.stdout}\n{p.stderr}")
    return p.stdout


def log(msg: str) -> None:
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a") as f:
        f.write(msg + "\n")
    print(msg, flush=True)


def head() -> str:
    return run("git", "rev-parse", "HEAD").strip()


def source_category_map() -> dict[str, str]:
    m: dict[str, str] = {}
    for cat, shas in load_inventory_by_category().items():
        for s in shas:
            m[s] = cat
    return m


def load_inventory_by_category() -> dict[str, list[str]]:
    """Resolve 9-char prefixes to full SHAs on delete-spbase."""
    by_cat: dict[str, list[str]] = defaultdict(list)
    cur = None
    for line in INV.read_text().splitlines():
        m = re.match(r"^## ([A-Z0-9_]+)", line)
        if m:
            name = m.group(1)
            cur = None if name == "FROM_100DEV_NOTE" else name
            continue
        if cur and re.match(r"^([0-9a-f]{9})\s", line):
            prefix = line.split()[0]
            full = run("git", "rev-parse", "--verify", prefix).strip()
            if full not in by_cat[cur]:
                by_cat[cur].append(full)
    return by_cat


def cherry_pick(sha: str) -> str:
    before = head()
    p = subprocess.run(
        ["git", "cherry-pick", "--empty=skip", "-x", sha],
        cwd=REPO,
        capture_output=True,
        text=True,
    )
    if p.returncode == 0:
        return "skip" if head() == before else "ok"
    subprocess.run(["git", "cherry-pick", "--abort"], cwd=REPO, capture_output=True)
    return "fail"


def touch_in_dev_scope(touched: list[str]) -> list[str]:
    return [
        p
        for p in touched
        if any(p == pref.rstrip("/") or p.startswith(pref) for pref in DEV_PATH_PREFIXES)
    ]


def materialize(sha: str, delta: list[str] | None) -> bool:
    touched = run("git", "diff-tree", "--no-commit-id", "--name-only", "-r", sha).splitlines()
    if delta is not None:
        touch = [p for p in touched if p in delta]
    else:
        touch = touch_in_dev_scope(touched)
    if not touch:
        return False
    for p in touch:
        if subprocess.run(["git", "cat-file", "-e", f"{sha}:{p}"], cwd=REPO).returncode == 0:
            run("git", "checkout", sha, "--", p)
            run("git", "add", "--", p)
        else:
            subprocess.run(["git", "rm", "-f", "--ignore-unmatch", p], cwd=REPO, capture_output=True)
    if subprocess.run(["git", "diff", "--cached", "--quiet"], cwd=REPO).returncode != 0:
        meta = run("git", "log", "-1", "--format=%an <%ae>%n%s", sha)
        author, subj = meta.splitlines()[:2]
        run("git", "commit", "-m", f"{subj}\n\n(cherry picked from commit {sha})", f"--author={author}")
        return True
    return False


def delta_paths() -> list[str]:
    p = Path("/tmp/delta_files.txt")
    return [ln for ln in p.read_text().splitlines() if ln and not ln.startswith(".github/")]


def sync_delta_to_del() -> None:
    paths = delta_paths()
    for p in paths:
        if subprocess.run(["git", "cat-file", "-e", f"{DEL}:{p}"], cwd=REPO).returncode == 0:
            run("git", "checkout", DEL, "--", p)
        else:
            subprocess.run(["git", "rm", "-f", "--ignore-unmatch", p], cwd=REPO, capture_output=True)
    run("git", "add", "-A")
    if subprocess.run(["git", "diff", "--cached", "--quiet"], cwd=REPO).returncode != 0:
        run(
            "git",
            "commit",
            "-m",
            "mvl-boston: align delta to delete-spbase tip (replay fixup)",
            "--author=mvl-boston <mvl-boston@users.noreply.github.com>",
        )


def apply_sha(sha: str, category: str, rows: list[tuple[str, str, str, str, str]]) -> None:
    meta = run("git", "log", "-1", "--format=%an|%s", sha).strip().split("|", 1)
    st = cherry_pick(sha)
    if st == "ok":
        rows.append((sha, category, head(), meta[0], meta[1]))
        log(f"  OK {category} {sha[:9]}")
        return
    if st == "skip":
        log(f"  SKIP empty {category} {sha[:9]}")
        return
    if materialize(sha, delta_paths()):
        rows.append((sha, category, head(), meta[0], meta[1]))
        log(f"  REPLAY {category} {sha[:9]}")
    else:
        log(f"  NOP {category} {sha[:9]}")


def applied_sources_on_branch() -> set[str]:
    out: set[str] = set()
    for body in run("git", "log", "--format=%B", f"{BASE}..HEAD").split("\n\n"):
        m = re.search(r"cherry picked from commit ([0-9a-f]{40})", body)
        if m:
            out.add(m.group(1))
        m2 = re.search(r"\(cherry picked from commit ([0-9a-f]{40})\)", body)
        if m2:
            out.add(m2.group(1))
    # git cherry-pick -x footer
    for body in run("git", "log", "--format=%B", f"{BASE}..HEAD").splitlines():
        m = re.search(r"cherry picked from commit ([0-9a-f]{7,40})", body)
        if m:
            try:
                out.add(run("git", "rev-parse", "--verify", m.group(1)).strip())
            except Exception:
                pass
    return out


def main() -> int:
    resume = "--resume" in sys.argv
    if not resume:
        LOG.write_text("")
        subprocess.run(["git", "reset", "--hard"], cwd=REPO, check=False)
        run("git", "checkout", "-B", "cursor/shared-history-delete-spbase-b944", BASE)
        run("git", "reset", "--hard", BASE)
    else:
        with LOG.open("a") as f:
            f.write("\n## RESUME\n")

    rows: list[tuple[str, str, str, str, str]] = []  # source_sha, category, branch_sha, author, subject
    applied = applied_sources_on_branch() if resume else set()
    dev_paths = [
        "opendbc/car/honda",
        "opendbc/car/disable_ecu.py",
        "opendbc/dbc/generator/honda",
        "opendbc/safety",
        "opendbc/car/tests",
    ]

    if not resume:
        log("## PHASE op-honda-100-dev")
    for sha in ([] if resume else run("git", "log", "--reverse", "--format=%H", f"{DEV_ROOT}..{DEV}", "--", *dev_paths).splitlines()):
        if not sha:
            continue
        if sha in applied:
            continue
        st = cherry_pick(sha)
        meta = run("git", "log", "-1", "--format=%an|%s", sha).strip().split("|", 1)
        cat = "FROM_OP_HONDA_100_DEV"
        if st == "ok":
            rows.append((sha, cat, head(), meta[0], meta[1]))
            log(f"  OK 100dev {sha[:9]}")
        elif st == "skip":
            log(f"  skip 100dev {sha[:9]}")
        else:
            if materialize(sha, None):
                rows.append((sha, cat, head(), meta[0], meta[1]))
                log(f"  replay 100dev {sha[:9]}")
            else:
                log(f"  nop 100dev {sha[:9]}")

    by_cat = load_inventory_by_category()
    log("## PHASE delete-spbase by category")
    for cat in CATEGORY_ORDER:
        shas = by_cat.get(cat, [])
        if not shas:
            continue
        log(f"### {cat} n={len(shas)}")
        for sha in shas:
            if sha in applied:
                continue
            apply_sha(sha, cat, rows)
            applied.add(sha)

    left = run("git", "diff", "--name-only", "HEAD", DEL, "--", *delta_paths(), check=False).strip()
    if left:
        log(f"FINAL align: {len(left.splitlines())} paths")
        sync_delta_to_del()

    tsv_lines = ["source_sha\tcategory\tsubject"]
    inv_map = source_category_map()
    src_to_cat: dict[str, str] = {src: cat for src, cat, *_ in rows}
    for bsha in run("git", "log", "--reverse", "--format=%H", f"{BASE}..HEAD").splitlines():
        if not bsha:
            continue
        body = run("git", "log", "-1", "--format=%B", bsha)
        src = bsha
        for pat in (
            r"\(cherry picked from commit ([0-9a-f]{40})\)",
            r"cherry picked from commit ([0-9a-f]{40})",
        ):
            m = re.search(pat, body)
            if m:
                src = m.group(1)
                break
        else:
            xm = re.search(r"cherry picked from commit ([0-9a-f]{7,40})", body, re.I)
            if xm:
                try:
                    src = run("git", "rev-parse", "--verify", xm.group(1)).strip()
                except Exception:
                    pass
        subj = run("git", "log", "-1", "--format=%s", bsha).strip()
        if "align delta" in subj.lower():
            cat = "FIXUP_ALIGN"
        elif src in src_to_cat:
            cat = src_to_cat[src]
        elif src in inv_map:
            cat = inv_map[src]
        elif (
            subprocess.run(["git", "merge-base", "--is-ancestor", DEV_ROOT, src], cwd=REPO).returncode == 0
            and subprocess.run(["git", "merge-base", "--is-ancestor", src, DEV], cwd=REPO).returncode == 0
        ):
            cat = "FROM_OP_HONDA_100_DEV"
        else:
            cat = "UNKNOWN"
        src_subj = run("git", "log", "-1", "--format=%s", src).strip().replace("\t", " ")
        tsv_lines.append(f"{src}\t{cat}\t{src_subj}")

    TSV.write_text("\n".join(tsv_lines) + "\n")
    n = run("git", "rev-list", "--count", f"{BASE}..HEAD")
    log(f"DONE commits={n} tsv_rows={len(tsv_lines)-1} diff_left={run('git','diff','--name-only','HEAD',DEL,'--',*delta_paths(),check=False).strip()!r}")
    return 0


if __name__ == "__main__":
    sys.exit(main())