"""Run Astra's frozen S17 acceptance and historical assertions in Humble.

Historical fixture adapters supply source-time evidence and the current
Station transport. Test bodies and their wheel-write assertions are frozen.
The baseline class is the unmodified 265851a Python equivalence reference.
No ROS transport, hardware or actuator connection is used.
"""
import ast
import collections
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
from xml.etree import ElementTree

import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / 'astra'
SRC = HERE.parents[1]
sys.path[:0] = [str(HERE), str(SRC / 'rover_estimation/test'),
                *(str(p) for p in SRC.glob('rover_*'))]
import check_drive_equivalence as f
import check_face_replay as replay
import check_face_sources as producers
from test_face_provenance import station_handler
from rover_core.flip import FlipClassifier
from rover_core.swerve import body_twist, WheelMeasurement, Wheel
from rover_estimation.estimator import Estimator, EstimatorConfig, GRAVITY


def baseline():
    source = (FIXTURES / 'drive_node_265851a.py.txt').read_text(encoding='utf8')
    cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef)
               and n.name == 'DriveNode')
    module = ModuleType('drive_265851a')
    vars(module).update(vars(f.REFERENCE[0]))
    exec(compile(ast.Module([cls], type_ignores=[]), '265851a DriveNode', 'exec'), vars(module))
    old_manual = module.DriveNode._on_manual
    module.DriveNode._on_manual = lambda self, msg: old_manual(self, NS(data=msg.inverted))
    return module, *f.REFERENCE[1:]


def definitions(number, namespace):
    """Load original review functions without their host-only checkout setup."""
    path = FIXTURES / f'test_astra{number}.py.txt'
    tree = ast.parse(path.read_text(encoding='utf-8-sig'))
    tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
    exec(compile(tree, str(path), 'exec'), namespace)
    return namespace


def station_node():
    """Find Node in the image or the worktree's ignored test-runtime cache."""
    node = shutil.which('node') or shutil.which('nodejs')
    if node:
        return node
    for relative in ('s17h/node/bin/node', 's17g/node/bin/node', 's17g/node'):
        candidate = Path('/source/private/team') / relative
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    raise RuntimeError('Astra acceptance requires Node in the Humble image or ignored runtime cache')


def correction(click, recv, deliver, face):
    assert click <= recv <= deliver and recv - click < 5
    # Exercise the shipped callback, preserving click time across the bridge.
    return producers.correction(click, deliver, face)


def legacy19(events):
    # Astra 19's old Bool fixture describes an old .1 s Station click and a
    # retained .4 s estimator confirmation, delivered at .505/.55 seconds.
    for now, op, *args in events:
        if op == 'manual':
            yield now, 'correction', args[0], 100_000_000
        elif op == 'flip':
            yield now, 'face', *args, 400_000_000
        else:
            yield now, op, *args


def historical(number, exe, work):
    f.REFERENCE = f.load_reference()
    current, base = f.REFERENCE, baseline()
    original_reference = f.reference_trace
    original_native = f.native_trace

    def reference(config, events, sim=False):
        return original_reference(config, list(legacy19(events)) if number == '19' else events, sim)

    def native(build, config, events, sim=False):
        events = list(events)
        if number == '19':
            events = list(legacy19(events))
        if build == 'base':
            f.REFERENCE = base
            try:
                return original_reference(config, events, sim)
            finally:
                f.REFERENCE = current
        return original_native(exe, config, events, sim)

    f.reference_trace = reference
    config = yaml.safe_load((HERE.parent / 'config/rover.yaml').read_text(encoding='utf8'))['drive']['ros__parameters']
    config.update(port='sim')
    assert config['max_drive_raw'] == 70
    base_config = work / 'base/ros2_ws/src/rover_drive/config/rover.yaml'
    base_config.parent.mkdir(parents=True)
    shutil.copyfile(FIXTURES / 'rover_265851a.yaml', base_config)
    root = SRC.parents[1]
    if SRC.parent.name != 'ros2_ws':  # colcon's /ws/src layout
        (work / 'ros2_ws').mkdir()
        (work / 'ros2_ws/src').symlink_to(SRC, target_is_directory=True)
        root = work
    ns = dict(globals(), R=root, D=work, P=Path('ros2_ws/src/rover_drive'),
              cfg=config, builds=['base', 'candidate'], native=native)
    ns = definitions(number, ns)
    ns['native'] = native
    if number == '15':
        historical15(ns, config, native)
        return
    if number == '16':
        historical16(ns, exe, work, config, native)
        return
    if number == '19':
        def old_value(face):
            packet = producers.correction(.1, .1, not face)
            events = f.start(0.) + [packet, (.15, 'face', face, int(face), 150_000_000), (.15, 'cycle')]
            for build in ('base', 'candidate'):
                assert native(build, config, events)[-1][0]['inverted'] == face
            return packet[2]

        def stream(axis, mode):
            # Same 100 Hz motion and omitted 20 Hz settlement, now carrying the
            # confirmation stamp. Estimator C++ parity is a separate package test.
            return [(t - .5, *row) for t, *row in replay.reports(axis, mode)]

        ns.update(station_old_value=old_value, stream=stream)
        ns['test_no_wrong_writes_after_restart_or_omitted_settlement']()
        count = len(json.loads((work / 'results.json').read_text()))
        assert count == 48
    else:
        # The original aligned() uses test sensor time as source time. Inject
        # that clock explicitly now that production defaults to steady time.
        class SourceEstimator(Estimator):
            def add_imu(self, t, *args, **kwargs):
                return super().add_imu(t, *args, face_time=t, **kwargs)

        def params(build):
            return dict(config, max_drive_raw=135 if build == 'base' else 70)

        ns.update(Estimator=SourceEstimator, params=params, correction=correction)
        ns['test_no_regression']()
        count = len(json.loads((work / 'results.json').read_text()))
        assert count == 136  # Original 17 histories x both axes/sources/dynamics.
    results = json.loads((work / 'results.json').read_text())
    assert all(r['candidate']['wrong'] == r['candidate']['face_errors'] == r['candidate']['stops'] == 0
               for r in results.values())
    print(f'Astra {number}: original behavioral assertion PASS; {count} cases, {count * 50} moving cycles', flush=True)


def historical15(ns, config, native):
    recorded = json.loads((FIXTURES / 'G_imu.json').read_text(encoding='utf8'))

    def probe(number, script):
        assert number == 17
        lines = []
        if script == 'restart17.py':
            for restart in (2.03, 2.53):
                estimator = Estimator(EstimatorConfig(), [], config['wheel_radius'],
                                      imu_rpy=np.deg2rad(recorded['imu_rpy_deg']))
                samples = iter(s for s in recorded['samples'] if s[0] >= restart)
                item = next(samples, None)
                reports = [(.03, 'face', True, 1, 30_000_000)]
                last = -math.inf
                for j in range(1, 20):
                    now = restart + j*.05
                    while item and item[0] <= now:
                        last, stamp, gyro, accel, frame = item
                        estimator.add_imu(stamp, gyro, accel, frame, face_time=last)
                        item = next(samples, None)
                    status = estimator.flip_status
                    if status and now - last < .2:
                        stamp = None if status.confirmed_at is None else round(status.confirmed_at * 1e9)
                        state = ['UPRIGHT', 'INVERTED', 'ON_SIDE', 'TRANSITION'].index(status.state)
                        reports.append((round(now, 5), 'face', status.inverted, state, stamp))
                for source in ('nav', 'teleop'):
                    motion = [e for j in range(176) for e in (
                        f.command(round(.03 + .02*j, 5), vy=.02, source=source),
                        (round(.03 + .02*j, 5), 'cycle'))]
                    events = f.start(0.) + sorted(reports + motion, key=lambda e: e[0])
                    rows = native('candidate', config, events)[-176:]
                    python = f.reference_trace(config, events, False)[-176:]
                    truth = f.reference_trace(config, f.start(0.) + [(0., 'correction', True, 0)] + motion, False)[-176:]
                    assert len(rows) == len(python) == 176
                    assert all(f.equal(row[1:], ref[1:]) and f.equal(row[1:], target[1:])
                               for row, ref, target in zip(rows, python, truth))
                    wrong = sum(not row[0]['inverted'] for row in rows)
                    assert all(row[0]['wheel_write']['moving'] for row in rows)
                    lines.append(f'{source} wrong {wrong} of {len(rows)}')
                    if source == 'teleop':
                        lines.append(f'native wrong {wrong}')
        else:
            assert script == 'manual17.py'
            click = .13 - recorded['last_upright']
            begin = .15 - recorded['last_upright']
            motion = [e for j in range(50) for e in (
                f.command(begin + .02*j, source='teleop'), (begin + .02*j, 'cycle'))]
            events = f.start(0.) + [(.03, 'face', False, 0, 30_000_000),
                                     (click, 'correction', True, round(click * 1e9))] + motion
            rows = native('candidate', config, events)[-50:]
            python = f.reference_trace(config, events, False)[-50:]
            assert len(rows) == 50 and all(f.equal(row[1:], ref[1:]) for row, ref in zip(rows, python))
            assert all(row[0]['wheel_write']['moving'] for row in rows)
            lines.append(f's17 post-flip manual correction in outage. Wrong signs {sum(not row[0]["inverted"] for row in rows)}')
        print('\n'.join(lines), flush=True)
        return '\n'.join(lines)

    ns['probe'] = probe
    ns['test_estimator_restart_never_reverses_signs']()
    ns['test_explicit_manual_face_during_lost_estimator']()
    print('Astra 15: 2 original S17 assertions PASS; recorded G IMU restarts and offline manual correction', flush=True)


def historical16(ns, exe, work, config, native):
    # Regenerate files consumed by the two S17 review tests from live traces.
    # Both historical labels refer to this candidate; no unrelated stack patch
    # is introduced into an S17 qualification.
    counts, probes = [], {}
    acceptance = ast.parse((FIXTURES / 's17_acceptance.py.txt').read_text(encoding='utf8'))
    offsets = ast.literal_eval(next(n.value for n in acceptance.body if isinstance(n, ast.Assign)
                                   and any(isinstance(t, ast.Name) and t.id == 'G' for t in n.targets)))
    for axis, source in itertools.product(('roll', 'pitch'), ('nav', 'teleop')):
        cfg = dict(config, flip_axis=axis)
        incoming = next(reports for name, face, reports, _ in replay.scenarios(axis) if name == 'clean True')
        motion = [e for j in range(50) for e in (
            f.command(.56 + .02*j, vy=.02, source=source), (.56 + .02*j, 'cycle'))]
        events = sorted(f.start(0.) + incoming + motion, key=lambda e: e[0])
        oracle = f.start(0.) + [(0., 'correction', True, 0)] + motion
        for build in ('base', 'candidate'):
            rows, truth = (native(build, cfg, e)[-50:] for e in (events, oracle))
            assert all(f.equal(r[1:], t[1:]) for r, t in zip(rows, truth))
            assert len(rows) == 50 and all(r[0]['wheel_write']['moving'] for r in rows)
            assert all(r[0]['inverted'] for r in rows)
        counts.append(f'wrong {sum(not r[0]["inverted"] for r in rows)} of 50')
        for label, extra in (
            ('G dropout', []),
            ('restart ON_SIDE', [(1. + j*.05, 'face', False, 2, None) for j in range(25)]),
            ('restart TRANSITION', [(1. + j*.05, 'face', False, 3, None) for j in range(25)]),
            ('manual correction', [(2., 'correction', True, 2_000_000_000)])):
            begin = .03
            reports = [(.03 + t/1e6, 'face', True, 1, t*1000) for t in offsets
                       if not .53 <= .03 + t/1e6 < 2.53]
            if label == 'manual correction':
                reports = [(.03, 'face', False, 0, 30_000_000)]
                begin = 2.02
            moving = [e for j in range(151) for e in (
                f.command(begin + .02*j, vy=.02, source=source), (begin + .02*j, 'cycle'))]
            events = sorted(f.start(0.) + reports + extra + moving, key=lambda e: e[0])
            if Path(exe).name == 'portable_equivalence.exe':
                rows = native('candidate', cfg, events)[-151:]
                python = f.reference_trace(cfg, events, False)[-151:]
                assert all(f.equal(r[1:], p[1:]) for r, p in zip(rows, python))
            else:
                rows = f.compare(exe, label, cfg, events)[-151:]
            truth = f.reference_trace(cfg, f.start(0.) + [(0., 'correction', True, 0)] + moving, False)[-151:]
            assert len(rows) == 151
            assert all(f.equal(r[1:], t[1:]) for r, t in zip(rows, truth))
            probes[f'{axis} {source} {label}'] = dict(s17c=dict(
                wrong_face=sum(not r[0]['inverted'] for r in rows),
                stopped=sum(not r[0]['wheel_write']['moving'] for r in rows)))
    for label in ('base', '17', 'stack'):
        (work / f'{label}-slope.log').write_text('\n'.join(counts), encoding='utf8')
    for label in ('17', 'stack'):
        target = work / label / 'private/team/s17/s17c_result.json'
        target.parent.mkdir(parents=True)
        target.write_text(json.dumps(dict(probes=probes)), encoding='utf8')
    ns['R'] = work
    ns['test_drive_restart_with_live_inverted_classifier']()
    ns['test_estimator_restart_g_dropout_and_manual']()
    print('Astra 16: 2 original S17 assertions PASS; 4 cold-slope and 16 dropout/restart/correction cases', flush=True)


def main():
    number, exe = sys.argv[1:]
    manifest = json.loads((FIXTURES / 'sources.json').read_text(encoding='utf8'))
    for name, expected in manifest['sha256'].items():
        data = (FIXTURES / name).read_bytes().replace(b'\r\n', b'\n')
        assert hashlib.sha256(data).hexdigest() == expected, name
    with tempfile.TemporaryDirectory(prefix='s17-astra-') as temp:
        work = Path(temp)
        if number == 'acceptance':
            (work / 'ros2_ws').mkdir()
            (work / 'ros2_ws/src').symlink_to(SRC, target_is_directory=True)
            # The queue copies ros2_ws/src, not the Station tree. Keep the exact
            # Station sources used by Astra's unmodified linked acceptance.
            station = Path('/source/station')
            (work / 'station').symlink_to(station if station.is_dir() else FIXTURES / 'station', target_is_directory=True)
            node = station_node()
            result = Path(exe).resolve().parent / 'test_results/rover_drive/astra_acceptance_pytest.xml'
            result.parent.mkdir(parents=True, exist_ok=True)
            env = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path), PYTHONDONTWRITEBYTECODE='1',
                       PYTEST_ADDOPTS=os.environ.get('PYTEST_ADDOPTS', '') + f' --junitxml={result.as_posix()}')
            subprocess.run([sys.executable, str(FIXTURES / 's17_acceptance.py.txt'),
                            '--native', str(Path(exe).resolve()), '--node', node],
                           cwd=work, env=env, check=True)
            suites = ElementTree.parse(result).findall('testsuite')
            passed = sum(int(s.get('tests', 0)) for s in suites)
            assert passed == 26 and all(int(s.get(k, 0)) == 0 for s in suites
                                        for k in ('errors', 'failures', 'skipped'))
            print(f'Astra 24 linked acceptance: PASS; {passed}/26 Python assertions in Humble', flush=True)
        else:
            # Preserve the actual G cold-start slice used by Astra 19 and 22.
            review = work / 'review'
            review.mkdir()
            (work / 'a19review').mkdir()
            shutil.copyfile(FIXTURES / 'flips.json', review / 'flips.txt')
            shutil.copyfile(FIXTURES / 'flips.json', work / 'a19review/flips.txt')
            historical(number, exe, review)


if __name__ == '__main__':
    main()
