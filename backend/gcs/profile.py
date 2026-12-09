"""Drone profile: recommended configuration for this airframe, diffed against the live flight controller."""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

from .link import Link

ROOT = Path(__file__).resolve().parents[2]
PROFILE_PATH = ROOT / "profile" / "x500_v3115_6s.json"
BACKUP_DIR = ROOT / "profile" / "backups"
CHANGELOG = ROOT / "profile" / "changelog.jsonl"


def load_profile() -> dict:
    return json.loads(PROFILE_PATH.read_text())


def _same(a, b) -> bool:
    return a is not None and b is not None and math.isclose(float(a), float(b), rel_tol=1e-4, abs_tol=1e-5)


def plan(link: Link) -> dict:
    prof = load_profile()
    out = []
    for st in prof["stages"]:
        rows = []
        for p in st["params"]:
            cur = link.params.get(p["name"], {}).get("value") if link.params else None
            exists = p["name"] in link.params
            rows.append({**p, "current": cur, "exists": exists,
                         "status": "unknown" if not link.params else "missing" if not exists else "ok" if _same(cur, p["value"]) else "change"})
        out.append({"id": st["id"], "title": st["title"], "reboot_after": st.get("reboot_after", False), "params": rows})
    return {"profile": {k: prof[k] for k in ("id", "name", "firmware_tested", "hardware", "frame", "pending")}, "stages": out}


def apply_stage(link: Link, stage_id: str) -> dict:
    prof = load_profile()
    st = next((s for s in prof["stages"] if s["id"] == stage_id), None)
    if st is None:
        raise ValueError(f"no stage {stage_id}")
    if not link.params:
        link.fetch_params()
    report = []
    for p in st["params"]:
        name, val = p["name"], p["value"]
        if name not in link.params:
            report.append({"name": name, "result": "missing", "note": "parameter does not exist yet on this firmware/config (maybe needs the reboot from an earlier stage)"})
            continue
        old = link.params[name]["value"]
        if _same(old, val):
            report.append({"name": name, "result": "already", "old": old, "new": val})
            continue
        ok, now = link.set_param(name, val)
        report.append({"name": name, "result": "set" if ok else "FAILED", "old": old, "new": now})
        with CHANGELOG.open("a") as f:
            f.write(json.dumps({"t": time.time(), "stage": stage_id, "name": name, "old": old, "want": val, "got": now, "ok": ok}) + "\n")
    return {"stage": stage_id, "reboot_after": st.get("reboot_after", False), "report": report}


def save_backup(link: Link, label: str = "") -> str:
    if not link.params:
        link.fetch_params()
    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    name = f"{time.strftime('%Y%m%d-%H%M%S')}{'-' + label if label else ''}.param"
    path = BACKUP_DIR / name
    path.write_text("".join(f"{k},{v['value']:.9g}\n" for k, v in sorted(link.params.items())))
    return name


def list_backups() -> list[dict]:
    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    return [{"name": p.name, "size": p.stat().st_size, "mtime": p.stat().st_mtime}
            for p in sorted(BACKUP_DIR.glob("*.param"), reverse=True)]


def parse_param_text(text: str) -> dict[str, float]:
    """Mission Planner / QGC / our own comma or whitespace separated format."""
    out = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.replace(",", " ").replace("\t", " ").split()
        if len(parts) >= 2:
            try:
                out[parts[0]] = float(parts[1])
            except ValueError:
                pass
    return out
