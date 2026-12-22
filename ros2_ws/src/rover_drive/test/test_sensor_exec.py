import os

from rover_drive import sensor_exec


def test_affinity_failure_still_attempts_nice(monkeypatch, capsys):
    calls = []
    def offline(pid, cpus):
        assert (pid, cpus) == (0, {5})
        raise OSError("offline")
    monkeypatch.setenv("ROVER_IMU_CPU", "5")
    monkeypatch.setenv("ROVER_SENSOR_NICE", "-5")
    monkeypatch.setattr(os, "sched_setaffinity", offline, raising=False)
    monkeypatch.setattr(os, "PRIO_PROCESS", 0, raising=False)
    monkeypatch.setattr(os, "setpriority", lambda *args: calls.append(args), raising=False)
    sensor_exec.configure("imu")
    assert calls == [(0, 0, -5)]
    assert "using inherited CPU affinity" in capsys.readouterr().err
