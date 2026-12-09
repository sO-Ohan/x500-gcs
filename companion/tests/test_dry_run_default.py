from x500c import config
from x500c.main import resolve_fly


class Fake:
    def __init__(self, enabled): self.safety = type("S", (), {"flight_enabled": enabled})()


def test_shipped_config_is_dry_run():
    cfg = config.load()
    assert cfg.safety.flight_enabled is False
    assert resolve_fly(True, cfg) is False and resolve_fly(False, cfg) is False


def test_both_switches_needed():
    assert resolve_fly(True, Fake(True)) is True
    assert resolve_fly(False, Fake(True)) is False
    assert resolve_fly(True, Fake(False)) is False


def test_service_file_never_flies():
    from pathlib import Path
    txt = (Path(__file__).resolve().parent.parent / "x500-companion.service").read_text()
    assert "--fly" not in [l for l in txt.splitlines() if l.startswith("ExecStart")][0]
