"""Host-only acceptance checks. Run beside the staged private copies with the review Python environment."""
import os
from pathlib import Path
import re
import subprocess
import sys
import pytest
ROOT=Path(__file__).resolve().parent
def probe(number,script):
    work=ROOT/f'single{number}'
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONUTF8='1')
    env['PYTHONPATH']=os.pathsep.join([str(f) for f in (work/'ros2_ws/src').iterdir() if f.is_dir()]+['C:/Users/tae06/CODE/PCB/.venv/Lib/site-packages'])
    return subprocess.check_output([sys.executable,'-B',script],cwd=work,env=env,text=True,encoding='utf8')
@pytest.fixture(scope='module')
def timeline():
    return probe(3,'motion.py')
def test_transient_wall_does_not_terminate_exploration():
    data=probe(3,'mission15.py')
    cases=[s for s in data.splitlines() if 'blocked True' in s]
    assert len(cases)==2
    assert all('after vacancy EXPLORE' in line for line in cases),cases
def test_no_accepted_retrace_stuck_beyond_stall_budget(timeline):
    assert 'frozen accepted retrace at 50.5s RETURN (0.0, 0.0, 0.0) 2 {4}' not in timeline
def test_retrace_survives_mission_restart(timeline):
    assert 'mission restart retrace home maintained True state FAILED' not in timeline
def test_precision_handover_and_linear_motion(timeline):
    assert timeline.count('terminal gap 0.0')==4
    assert timeline.count('stopped 0.0 jerk95 [0. 0. 0.] yaw 0.0')==3
def test_intermediate_and_followpath_latency(timeline):
    delays=re.findall(r'(?:intermediate gap|map cancellation -> FollowPath) ([0-9.]+)',timeline)
    assert len(delays)==4 and max(map(float,delays))<.1,delays
def test_estimator_restart_never_reverses_signs():
    counts=re.findall(r'(?:native|nav|teleop) wrong (\d+)',probe(17,'restart17.py'))
    assert len(counts)==6 and all(int(n)==0 for n in counts),counts
def test_explicit_manual_face_during_lost_estimator():
    count=re.search(r's17 .*Wrong signs (\d+)',probe(17,'manual17.py'))
    assert count and int(count[1])==0
def test_clear_world_has_zero_monitor_stops_on_both_faces():
    counts=re.findall(r'stop counts \[\s*(\d+)\s+(\d+)\]',probe(19,'audit_scan.py'))
    assert counts==[('0','0'),('0','0')],counts
def test_e4_monitor_has_no_added_stop_votes():
    data=probe(19,'paired.py')
    assert "'paired': 433" in data and "'added_stops': 0" in data,data[-300:]
