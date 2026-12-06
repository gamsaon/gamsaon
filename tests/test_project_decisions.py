"""Regression cases for gripper replay and X-ARM motion tables."""
import pytest

from soft_gripper.replay import grip_state, replay
from xarm_paths.trace import layer_trace, pick_position


def test_gripper_checks_pressure_or_bend_and_timeout_first():
    assert grip_state([4, 4, 4, 4], 130, 59) == "closing"
    assert grip_state([0, 0, 4.01, 0], 0, 59) == "contact"
    assert grip_state([0] * 4, 130.1, 59) == "contact"
    assert grip_state([5] * 4, 131, 60) == "timeout"


def test_gripper_replay_keeps_channels_separate_and_stops_once():
    history = list(replay([[0]*5, [40, 0, 0, 0, 0], [40]*5]))
    assert [state for state, _ in history] == ["closing", "contact"]
    assert 4 < history[1][1][0] < 40 and history[1][1][1:] == (0, 0, 0, 0)
    assert len(list(replay([[0]*5]*100))) == 61


def test_xarm_slot_table_and_group_dispatch():
    assert [pick_position(i)[1] for i in range(1, 9)] == [930,880,830,780,280,230,180,130]
    assert [pick_position(i)[0] for i in (4,5)] == ["left", "right"]
    assert [t for t, _ in layer_trace(2)] == [0,3500,5000,6500]
    assert [t for t, _ in layer_trace(1)][:3] == [0,0,0]
    assert all(layer_trace(layer)[-1][1] == "release" for layer in range(1, 6))
    with pytest.raises(ValueError):
        pick_position(0)
    with pytest.raises(ValueError):
        layer_trace(True)
