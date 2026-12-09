from __future__ import annotations
import tomllib
from dataclasses import dataclass, field
from pathlib import Path


class Cfg:
    """Read-only attribute view over a TOML dict (cfg.mission.flight_height_m)."""

    def __init__(self, d: dict):
        self._d = d

    def __getattr__(self, k):
        try:
            v = self._d[k]
        except KeyError as e:
            raise AttributeError(k) from e
        if isinstance(v, dict):
            return Cfg(v)
        if isinstance(v, list) and v and isinstance(v[0], dict):
            return [Cfg(x) for x in v]
        return v

    def get(self, k, default=None):
        return self._d.get(k, default)

    def raw(self) -> dict:
        return self._d


def load(path: str | Path | None = None) -> Cfg:
    p = Path(path) if path else Path(__file__).resolve().parent.parent / "config.toml"
    with open(p, "rb") as f:
        return Cfg(tomllib.load(f))
