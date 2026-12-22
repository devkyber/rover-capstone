"""Run Astra's original S3 reviews against the current build, including in colcon.

The queue copies only ros2_ws/src. Keep verbatim review inputs here and give
their original runners the workspace layout they expect in a temporary folder.
Each review runs in a separate interpreter so its transport doubles and module
names cannot hide failures in the ROS action tests or another review.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parent
SRC = PACKAGE.parent
S3_ASTRA15 = (
    'test_transient_wall_does_not_terminate_exploration',
    'test_no_accepted_retrace_stuck_beyond_stall_budget',
    'test_retrace_survives_mission_restart',
    'test_precision_handover_and_linear_motion',
    'test_intermediate_and_followpath_latency',
)


def workspace(root):
    """Use the build's source packages; never the review's old staged candidate."""
    target = root / 'ros2_ws/src'
    target.parent.mkdir(parents=True, exist_ok=True)
    if os.name == 'nt':
        shutil.copytree(SRC, target, ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'))
    else:
        target.symlink_to(SRC, target_is_directory=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', choices=('acceptance', 'astra15', 'astra17', 'astra21'))
    parser.add_argument('--junit', required=True, type=Path)
    args = parser.parse_args()
    for name, expected in json.loads((HERE / 'sources.json').read_text(encoding='utf-8')).items():
        data = (HERE / name).read_bytes().replace(b'\r\n', b'\n')
        if hashlib.sha256(data).hexdigest() != expected['lf_sha256']:
            raise RuntimeError('Astra review input changed: ' + name)
    result = args.junit.resolve()
    result.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONUTF8='1')
    env['PYTHONPATH'] = os.pathsep.join([
        str(PACKAGE / 'test'), *(str(p) for p in sorted(SRC.glob('rover_*'))),
        env.get('PYTHONPATH', ''),
    ])
    env['ROVER_PROBE_SOURCE'] = str(PACKAGE / 'rover_autonomy')
    with tempfile.TemporaryDirectory(prefix='s3-' + args.suite + '-') as folder:
        root = Path(folder)
        workspace(root)
        if args.suite == 'acceptance':
            command = [sys.executable, str(HERE / 'report_linked_acceptance.py'),
                       str(HERE / 'astra24/acceptance/s3_acceptance.py'), str(result)]
        else:
            review = root / args.suite
            shutil.copytree(HERE / args.suite, review)
            test = review / ('test_' + args.suite + '.py')
            selected = [str(test)]
            if args.suite == 'astra15':
                single = review / 'single3'
                single.mkdir()
                workspace(single)
                for name in ('mission15.py', 'motion.py'):
                    shutil.copyfile(review / name, single / name)
                baseline = review / 'base/ros2_ws/src/rover_autonomy/rover_autonomy'
                baseline.mkdir(parents=True)
                for name in ('mission_policy.py', 'mission_node.py'):
                    shutil.copyfile(HERE / 'astra15/base' / name, baseline / name)
                selected = [str(test) + '::' + name for name in S3_ASTRA15]
            command = [sys.executable, '-m', 'pytest', '-q', '--tb=short',
                       '-p', 'no:cacheprovider', '--confcutdir=' + str(root),
                       '--junitxml=' + str(result), *selected]
            env['PYTHONPATH'] = str(review) + os.pathsep + env['PYTHONPATH']
        return subprocess.call(command, cwd=root, env=env)


if __name__ == '__main__':
    raise SystemExit(main())
