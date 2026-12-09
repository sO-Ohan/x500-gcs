"""The transmit lock must hold: with commands disabled NOTHING that moves or arms the drone may leave the Pi."""
import pytest
from x500c.fc import FlightController, CommandsLocked


class Sink:
    def __init__(self): self.sent = []
    def __getattr__(self, name):
        def f(*a, **k): self.sent.append(name)
        return f


def make(enabled):
    fc = FlightController.__new__(FlightController)
    import threading
    fc.commands_enabled, fc.blocked, fc._tx, fc.target, fc.land_id, fc.guided_id = enabled, [], threading.Lock(), (1, 1), 9, 4
    sink = Sink(); fc.m = type("M", (), {"mav": sink})()
    return fc, sink


@pytest.mark.parametrize("call", [lambda f: f.arm(), lambda f: f.set_mode(4), lambda f: f.takeoff(1.0), lambda f: f.land(),
                                  lambda f: f.send_velocity_ned(0.1, 0, 0, 0)])
def test_locked_blocks_everything(call):
    fc, sink = make(False)
    with pytest.raises(CommandsLocked):
        call(fc)
    assert sink.sent == [] and fc.blocked


def test_passive_allowed_when_locked():
    fc, sink = make(False)
    fc.statustext("hello"); fc.send_obstacle_distance([100] * 72)
    assert sink.sent == ["statustext_send", "obstacle_distance_send"]


def test_unlocked_sends():
    fc, sink = make(True)
    fc.arm(); fc.send_velocity_ned(0.1, 0, 0, 0)
    assert sink.sent == ["command_long_send", "set_position_target_local_ned_send"]
