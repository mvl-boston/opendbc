#!/usr/bin/env python3
"""Scale Honda/Acura LAT_ACCEL_FACTOR and FRICTION for branch vs master STEER_MAX.

latAccelFactor *= branch_steer_max / master_steer_max
friction     *= master_steer_max / branch_steer_max
MAX_LAT_ACCEL_MEASURED is unchanged (m/s^2).

Baseline torque triple is resolved like get_torque_params() on master. Keys that exist
only on this branch in override.toml are left unchanged when master has no baseline.
"""

from __future__ import annotations

import math
import subprocess
import sys
import tomllib
from pathlib import Path

from opendbc.car import structs
from opendbc.car.honda.values import CAR, CarControllerParams

TORQUE_DIR = Path(__file__).resolve().parent
REPO = TORQUE_DIR.parents[2]


def load_git_toml(rev: str, name: str) -> dict:
    raw = subprocess.check_output(["git", "show", f"{rev}:opendbc/car/torque_data/{name}"], cwd=REPO)
    return tomllib.loads(raw.decode())


def load_local_toml(name: str) -> dict:
    return tomllib.loads((TORQUE_DIR / name).read_text())


def master_torque_triple(
    candidate: str,
    master_params: dict,
    master_override: dict,
    master_sub: dict,
) -> list[float] | None:
    sub_cand = master_sub.get(candidate, candidate)
    if sub_cand in master_override:
        out = master_override[sub_cand]
    elif sub_cand in master_params:
        out = master_params[sub_cand]
    else:
        return None
    return [out[i] for i in range(3)]


def branch_steer_max(candidate: str) -> int:
    cp = structs.CarParams()
    cp.carFingerprint = candidate
    return CarControllerParams(cp).STEER_MAX


def master_steer_max(candidate: str) -> int:
    """STEER_MAX from comma master opendbc."""
    if candidate in ("HONDA_CRV", "HONDA_CRV_EU", "HONDA_CRV_SA", "ACURA_RDX"):
        return 1000
    if candidate in ("ACURA_ILX", "HONDA_CRV_5G", "ACURA_RDX_3G", "ACURA_TLX_2G_MMR", "ACURA_MDX_4G", "ACURA_ADX"):
        return 3840
    bosch_group = {
        "HONDA_CIVIC_BOSCH",
        "HONDA_CIVIC_BOSCH_DIESEL",
        "HONDA_CIVIC_2022",
        "HONDA_ACCORD",
        "HONDA_CRV_HYBRID",
        "HONDA_FIT",
        "HONDA_FREED",
        "HONDA_HRV",
        "HONDA_HRV_3G",
        "HONDA_ODYSSEY",
        "HONDA_PILOT",
        "HONDA_RIDGELINE",
        "HONDA_INSIGHT",
        "HONDA_NBOX_2G",
        "HONDA_E",
        "HONDA_E_ADVANCE",
        "HONDA_PRELUDE_6G",
    }
    if candidate in bosch_group:
        return 4096
    if candidate == "HONDA_ODYSSEY_TWN":
        return 32767
    if candidate == "HONDA_PILOT_4G_MMR":
        return 3628
    return 2560


def scale_triple(lat: float, max_la: float, fric: float, ratio: float) -> list[float]:
    return [lat * ratio, max_la, fric / ratio]


def fmt_num(x: float) -> str:
    if math.isnan(x):
        return "nan"
    if abs(x - round(x)) < 1e-8:
        return str(int(round(x)))
    return f"{x:.10f}".rstrip("0").rstrip(".")


def fmt_triple(t: list[float]) -> str:
    return f"[{fmt_num(t[0])}, {fmt_num(t[1])}, {fmt_num(t[2])}]"


def is_honda(name: str) -> bool:
    return name.startswith("HONDA_") or name.startswith("ACURA_")


def scaled_value(cand: str, master_params, master_override, master_sub) -> list[float] | None:
    triple = master_torque_triple(cand, master_params, master_override, master_sub)
    if triple is None:
        return None
    lat, max_la, fric = triple
    if isinstance(lat, float) and math.isnan(lat):
        return None
    ratio = branch_steer_max(cand) / master_steer_max(cand)
    return scale_triple(lat, max_la, fric, ratio)


def replace_assignment(line: str, cand: str, triple: list[float]) -> str:
    prefix = f'"{cand}" = '
    if line.strip().startswith(prefix):
        indent = line[: len(line) - len(line.lstrip())]
        return f"{indent}{prefix}{fmt_triple(triple)}"
    return line


def patch_toml_file(path: Path, updates: dict[str, list[float]]) -> int:
    lines = path.read_text().splitlines()
    pending = set(updates)
    out: list[str] = []
    for line in lines:
        for cand in list(pending):
            if line.strip().startswith(f'"{cand}" = '):
                out.append(replace_assignment(line, cand, updates[cand]))
                pending.remove(cand)
                break
        else:
            out.append(line)
    if pending:
        raise RuntimeError(f"{path}: missing keys {sorted(pending)}")
    path.write_text("\n".join(out) + "\n")
    return len(updates)


def main() -> int:
    master_params = load_git_toml("master", "params.toml")
    master_override = load_git_toml("master", "override.toml")
    master_sub = load_git_toml("master", "substitute.toml")

    branch_override = load_local_toml("override.toml")
    branch_params = load_local_toml("params.toml")

    override_updates: dict[str, list[float]] = {}
    params_updates: dict[str, list[float]] = {}

    for cand in sorted(m.name for m in CAR):
        scaled = scaled_value(cand, master_params, master_override, master_sub)
        if scaled is None:
            continue
        if cand in branch_override and cand not in branch_params:
            override_updates[cand] = scaled
        elif cand in branch_params and cand not in branch_override:
            params_updates[cand] = scaled
        elif cand in branch_override and cand in branch_params:
            raise RuntimeError(f"{cand} in both override and params")
        elif cand not in branch_override and cand not in branch_params:
            # substitute-only on branch; scale the resolved master sub candidate's storage key
            sub_cand = master_sub.get(cand, cand)
            if sub_cand in branch_params and sub_cand not in branch_override:
                params_updates[sub_cand] = scaled

    # de-dupe params updates (same key from multiple cars)
    n_override = patch_toml_file(TORQUE_DIR / "override.toml", override_updates) if override_updates else 0
    n_params = patch_toml_file(TORQUE_DIR / "params.toml", params_updates) if params_updates else 0
    print(f"override.toml: {n_override} rows; params.toml: {n_params} rows", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())