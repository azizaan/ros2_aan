from robot_bridge.mission_bt import (
    Action, Condition, Fallback, Retry, Sequence, Status, run_tree,
)


def test_sequence_and_fallback():
    log = []

    def act(name, result=True):
        def go(ctx):
            log.append(name)
            return result
        return Action(go, name)

    seq = Sequence([act("a"), act("b")])
    assert run_tree(seq) is Status.SUCCESS
    assert log == ["a", "b"]
    seq2 = Sequence([act("x", False), act("y")])
    assert run_tree(seq2) is Status.FAILURE
    assert log == ["a", "b", "x"]

    fb = Fallback([seq2, seq])
    log.clear()
    assert run_tree(fb) is Status.SUCCESS
    assert log == ["x", "a", "b"]


def test_retry_until_success_and_exhaustion():
    tries = {"n": 0}

    def flaky(ctx):
        tries["n"] += 1
        return tries["n"] >= 3

    retried = {"n": 0}

    def on_retry(ctx, n):
        retried["n"] += 1
        return True

    tree = Retry(Action(flaky), attempts=5, on_retry=on_retry)
    assert run_tree(tree) is Status.SUCCESS
    assert tries["n"] == 3 and retried["n"] == 2

    tree2 = Retry(Action(lambda ctx: False), attempts=2)
    assert run_tree(tree2) is Status.FAILURE

    fail_count = {"n": 0}

    def always_fail(ctx):
        fail_count["n"] += 1
        return False

    tree3 = Retry(Action(always_fail), attempts=2)
    assert run_tree(tree3) is Status.FAILURE
    assert fail_count["n"] == 2


def test_condition_and_exception_becomes_failure():
    assert run_tree(Condition(lambda ctx: True)) is Status.SUCCESS
    assert run_tree(Condition(lambda ctx: False)) is Status.FAILURE

    def boom(ctx):
        raise RuntimeError("boom")

    assert run_tree(Action(boom)) is Status.FAILURE
