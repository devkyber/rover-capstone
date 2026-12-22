import json
from types import SimpleNamespace
from unittest.mock import Mock
import pytest

from battery_shutdown import Cutoff, POWER_OFF, poweroff


def sample(v,age=0):
    return json.dumps(dict(status="ok",age_ms=age,battery=dict(cell_v=v)))


@pytest.mark.parametrize("v",[3.3,3.29,2.9])
def test_first_low_latches_through_rebound(v):
    c = Cutoff(3.3)
    c.feed(sample(v),10.)
    assert c.reason and not c.due(10.05)
    c.feed(sample(4.),10.1)
    c.feed(json.dumps(dict(estop=True,wheel_write=dict(moving=False))),10.2,True)
    assert c.due(10.2) and not c.due(10.3) and c.due(13.3)


@pytest.mark.parametrize("bad",[sample(3.31), sample(True), sample(None),sample(3.1,501),
                                sample(0.),sample(float("nan")),sample(3.1,-1),"{","null",
                                '{"status":"lost","age_ms":0,"battery":{"cell_v":3.1}}'])
def test_invalid_and_fresh_high_never_trip(bad):
    c = Cutoff(3.3)
    c.feed(bad,0.)
    assert c.reason is None and not c.due(200.)


def test_drive_cutoff_and_bounded_wait_for_stop():
    c = Cutoff(3.3)
    c.feed('{"battery_critical":true}',0.,True)
    assert not c.due(.9) and c.due(1.)


def test_only_fixed_noninteractive_commands():
    run = Mock(side_effect=[SimpleNamespace(returncode=1),SimpleNamespace(returncode=0)])
    assert poweroff(run)
    assert [c.args[0] for c in run.call_args_list] == [POWER_OFF,("/usr/bin/sudo","-n",*POWER_OFF)]
    assert not poweroff(Mock(side_effect=OSError()))


def test_shutdown_reason_is_appended(tmp_path):
    from battery_shutdown import record_trip
    path=tmp_path/"logs"/"battery_shutdown.jsonl"
    for reason in ("first","second"):
        record_trip(path,reason)
    assert [json.loads(s)["reason"] for s in path.read_text().splitlines()]==["first","second"]


def test_torque_off_all_eight_and_retry_unresponsive_servo():
    from battery_shutdown import torque_off
    bus=Mock()
    def read(motor,addr):
        if motor==4:
            raise RuntimeError("disconnected")
        return int(motor==5)
    bus.read1.side_effect=read
    assert torque_off(bus,range(1,9),64)==[4,5]
    assert [c.args for c in bus.write1.call_args_list]==[(i,64,0) for i in [1,2,3,4,5,6,7,8,4,5]]
    bus.read1.side_effect=None
    bus.read1.return_value=0
    assert torque_off(bus,range(1,9),64)==[]


def test_driver_stop_uses_exclusive_ownership():
    from battery_shutdown import stop_drivers
    def state(s):
        return SimpleNamespace(stdout=s)
    run=Mock(side_effect=[state("active"),None,state("inactive"),state("inactive")])
    assert stop_drivers(run)
    assert run.call_args_list[1].args[0]==("/usr/bin/systemctl","--user","stop","rover-long-run.service")
    run=Mock(side_effect=[state("inactive"),state("active"),None,state("active")])
    with pytest.raises(RuntimeError):
        stop_drivers(run)
    assert run.call_args_list[2].args[0]==("/usr/bin/sudo","-n","/usr/bin/systemctl","stop","rover-capstone.service")
