"""Small regression cases for the portable project excerpts."""
import pytest

from forecast_evaluation.ranking import score_quarter, top_weights
from parcel_inspection.label_decision import confirm_label, route_parcel
from soft_gripper.replay import grip_state, replay
from xarm_paths.trace import layer_trace, pick_position


def test_parcel_requires_two_agreeing_confident_views():
    normal = {"N": .86, "H": .09, "F": .05}
    fragile = {"N": .02, "H": .05, "F": .93}
    weak = {"N": .50, "H": .47, "F": .03}
    def decide(pair, last=False):
        return confirm_label(pair, min_score=.8, min_margin=.2, final_attempt=last)
    assert decide([normal, normal]).label == "N"
    assert decide([normal, weak]).reason == "weak_or_ambiguous"
    assert decide([normal, fragile]).status == "retry"
    assert decide([None, normal], last=True).status == "hold"


def test_parcel_handoff_uses_class_and_available_site():
    sites = dict(floor_possible=True, stack_possible=True, buffer_possible=True, final_fragile_phase=False)
    assert route_parcel(None, **sites) == "hold_unclassified"
    assert route_parcel("H", **sites) == "place_floor"
    assert route_parcel("F", **sites) == "buffer"
    assert route_parcel("N", **sites) == "place_stack"
    assert route_parcel("H", **(sites | {"floor_possible": False})) == "wait_for_target"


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


def test_quarter_ties_share_the_cutoff_and_constant_rank_is_undefined():
    assert top_weights([2, 1, 1, 0], 2) == [1, .5, .5, 0]
    result = score_quarter([1, 1], [.03, -.03], 1)
    assert result == {"excess_pp": 0, "top_overlap": .5, "rank_correlation": None}
    assert score_quarter([1, 2, 3], [.02, 0, -.02], 1)["rank_correlation"] == pytest.approx(-1)
    with pytest.raises(ValueError):
        score_quarter([1, 2], [.1], 1)
