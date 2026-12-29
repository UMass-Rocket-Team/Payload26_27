"""The stationary recorder must service revoke before a blocking snapshot."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from run_authority_sim import SimRig
from run_wheel_aid_gate import thread_snapshot


@pytest.mark.parametrize("defer,fail", [(False, False), (True, False), (True, True)])
def test_snapshot_order_and_failure_retention(defer, fail):
    events = []

    def request(operation):
        events.append(operation)
        if fail:
            raise AssertionError("expired or future control request")

    rig = SimpleNamespace(
        defer_shutdown_snapshot=defer, cleanup=[], processes=[], logs=[],
        native=Mock(), port=None, executor=Mock(), node=Mock(), context=Mock(),
        save=lambda: events.append("save"), call=request, pump=events.append,
    )
    SimRig.close(rig)
    if fail:
        assert events == ["revoke", "save", "save"]
        assert rig.cleanup == [{"revoke_error": "expired or future control request"}]
    elif defer:
        assert events == ["revoke", 1.2, "save", "save"]
    else:
        assert events == ["save", "revoke", 1.2, "save"]


def test_thread_exit_keeps_evidence_and_requires_complete_snapshot():
    proc = Mock(name="proc")
    proc.name = "25"
    leader = Mock()
    leader.name = proc.name
    leader.__truediv__ = Mock(side_effect=lambda key: Mock(read_text=lambda: key))
    vanished = Mock()
    vanished.name = "26"
    vanished.__truediv__ = Mock(side_effect=ProcessLookupError("exited"))
    listing = Mock()
    proc.__truediv__ = Mock(return_value=listing)
    listing.iterdir.side_effect = [[leader, vanished], [leader]]
    assert thread_snapshot(proc) == dict(
        thread_names={"25": "comm"}, threads={"25": "wchan"}, transient_task_errors=["exited"])
    listing.iterdir.side_effect = [[vanished]] * 3
    with pytest.raises(RuntimeError, match="incomplete task audit"):
        thread_snapshot(proc)


@pytest.mark.parametrize("prototype", [False, True])
@pytest.mark.parametrize("state,ack,rc", [
    ("unconfigured [1]", True, 0), ("inactive [2]", True, 0),
    ("unconfigured [1]", False, 0), ("unconfigured [1]", True, 1), ("Node not found", True, 1),
])
def test_lifecycle_probe_cannot_authorize_wrong_state_or_replace_ack(tmp_path, state, ack, rc, prototype):
    client = Mock()
    client.call_async.return_value.result.return_value.success = ack
    rig = SimpleNamespace(folder=tmp_path, env={}, track_clock_wait=True, lane_prototype=prototype, pump=Mock(),
                          lifecycle_clients={"controller_server": client},
                          until=lambda predicate, timeout, check: predicate())
    rig.check_unconfigured = lambda *args: SimRig.check_unconfigured(rig, *args)

    def query(command, **kwargs):
        if prototype:
            assert command[-2:] == ["--read-lifecycle-state", "controller_server"]
        else:
            assert command[:3] == ["ros2", "lifecycle", "get"]
        kwargs["stdout"].write(state)
        return Mock(returncode=rc, poll=lambda: rc)

    ready = state == "unconfigured [1]" and rc == 0
    with patch("run_authority_sim.subprocess.Popen", side_effect=query) as probe:
        if ready and ack:
            SimRig.transition(rig, "controller_server", 1)
        else:
            with pytest.raises(AssertionError):
                SimRig.transition(rig, "controller_server", 1)
        assert client.call_async.call_count == int(ready)
        probe.assert_called_once()
