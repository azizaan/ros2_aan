import pytest

from robot_bridge.mission_fsm import MissionFSM, State


def test_start_freeze_resume_and_finish():
    seen = []
    fsm = MissionFSM(on_state=seen.append)
    fsm.reset()
    assert fsm.state is State.IDLE
    fsm.transition("RUNNING")
    assert fsm.freeze()
    assert fsm.state is State.PAUSED
    assert fsm.frozen
    assert fsm.resume()
    assert fsm.state is State.RUNNING
    assert not fsm.frozen
    assert fsm.finish()
    assert fsm.state is State.DONE
    fsm.transition("IDLE")
    assert seen[0] == "IDLE" and seen[-1] == "IDLE"


def test_invalid_transition_rejected():
    fsm = MissionFSM()
    with pytest.raises(ValueError):
        fsm.transition("DONE")
    fsm.transition("RUNNING")
    with pytest.raises(ValueError):
        fsm.transition("IDLE")
    assert fsm.recover()
    assert fsm.state is State.RECOVERY
    assert fsm.abort()
    assert fsm.state is State.ABORTED


def test_freeze_noop_when_not_running():
    fsm = MissionFSM()
    fsm.reset()
    assert not fsm.freeze()
    assert not fsm.resume()
    fsm.transition("RUNNING")
    fsm.transition("RECOVERY")
    assert fsm.freeze()
    assert fsm.state is State.PAUSED
    assert fsm.resume()
    assert fsm.state is State.RUNNING
