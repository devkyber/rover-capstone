"""Run Astra 25's unchanged Wi-Fi assertion using the Humble native drive.

Only checkout/executable locations are adapted; station.mjs, evaluate and
test_station are frozen reviewer inputs. The baseline is 265851a (its
Station and drive behavior match the review's earlier base).
"""
import ast
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
from types import SimpleNamespace as NS

import numpy as np
import yaml

import check_astra as a


def main(exe, node=None):
    node = node or a.station_node()
    import tempfile
    with tempfile.TemporaryDirectory(prefix='astra25-') as tmp:
        work = Path(tmp)
        station = Path('/source/station')
        station = station if station.is_dir() else a.FIXTURES / 'station'
        current, base = work / 'wti17', work / 'a22review/base'
        for root in (current, base):
            (root / 'ros2_ws/src/rover_drive/rover_drive').mkdir(parents=True)
            (root / 'station/web').mkdir(parents=True)
        for name in ('link.js', 'link_policy.js', 'main.js'):
            shutil.copyfile(station / 'web' / name, current / 'station/web' / name)
            shutil.copyfile(a.FIXTURES / 'base_station' / name, base / 'station/web' / name)
        bridge = 'ros2_ws/src/rover_drive/rover_drive/station_link.py'
        shutil.copyfile(a.HERE.parent / 'rover_drive/station_link.py', current / bridge)
        shutil.copyfile(a.FIXTURES / 'base_station/station_link.py', base / bridge)
        review = work / 'a25review'
        review.mkdir()
        shutil.copyfile(a.FIXTURES / 'station25.mjs', review / 'station.mjs')
        config = yaml.safe_load((a.HERE.parent / 'config/rover.yaml').read_text())['drive']['ros__parameters']
        before = yaml.safe_load((a.FIXTURES / 'rover_265851a.yaml').read_text())['drive']['ros__parameters']
        configs = [dict(before, port='sim'), dict(config, port='sim')]
        a.f.REFERENCE = a.f.load_reference()
        candidate = a.f.REFERENCE
        baseline = a.baseline()

        def native(i, events, cap=None):
            params = dict(configs[i], max_drive_raw=cap or configs[i]['max_drive_raw'])
            if i:
                return a.f.native_trace(exe, params, events, True)
            a.f.REFERENCE = baseline
            try:
                return a.f.reference_trace(params, events, True)
            finally:
                a.f.REFERENCE = candidate

        wheels = [a.Wheel(k, w['x'], w['y'], w['offset']) for k, w in configs[1]['wheels'].items()]
        def velocity(readings, inverted):
            twist = a.body_twist([a.WheelMeasurement(w.name, *readings[j*5:j*5+3])
                                 for j, w in enumerate(wheels)], wheels,
                                configs[1]['wheel_radius'], inverted, 'roll').twist
            return [twist.vx, twist.vy, twist.wz]
        def raw(row):
            return tuple(int(v) for v in next((s for s in row[2] if s.startswith('sync 104 ')), '').split()[3::2]) or (0, 0, 0, 0)
        # Run the exact reviewer functions. Supply Node through PATH so its
        # shutil.which lookup uses the same executable as the Node regressions.
        os.environ['PATH'] = str(Path(node).parent) + os.pathsep + os.environ.get('PATH', '')
        ns = dict(D=review, drv=Path('ros2_ws/src/rover_drive'), cfg=configs,
                  f=a.f, native=native, velocity=velocity, raw=raw, NS=NS,
                  ast=ast, threading=threading, math=math, subprocess=subprocess,
                  shutil=shutil, Path=Path, np=np, json=json)
        tree = ast.parse((a.FIXTURES / 'test_astra25.py.txt').read_text(encoding='utf-8-sig'))
        tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
        exec(compile(tree, 'Astra 25 unchanged assertions', 'exec'), ns)
        ns['test_station']()
        for script in ('test_face_clock.mjs', 'test_face_delivery.mjs'):
            subprocess.run([node, str(station / 'web' / script)], check=True)
        print('Astra 25 PASS: 16 paired cap/latency cases, 800 moving writes; queue/receipt regressions PASS', flush=True)


if __name__ == '__main__':
    main(*sys.argv[1:])
