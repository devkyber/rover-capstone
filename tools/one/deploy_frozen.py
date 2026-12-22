#!/usr/bin/env python3
"""S27 S11b deploy_frozen.py, adapted for Humble setup and read-only installs. No transport, service control, or vehicle commands.

PC: pack --repo . --commit <qualified SHA> --out release.tar
Copy that archive and its printed SHA256 using the operator's approved transfer.
Rover (operator, before test day): stage --archive release.tar --sha256 <PC hash>
    --root /home/taeholee/rover-releases
Then activate --root ... --release <printed ID>. The service must execute a
host-installed copy of this verifier with run --root ... before the launcher.
Stop/start and parked qualification
belong to the authorized operator. rollback switches to the verified previous
release; it never rebuilds. Mutable logs/HOME/calibration stay outside releases.

Archive bytes are reproducible for a commit; native build bytes are measured,
not claimed reproducible. Python 3.10+, standard library only.
"""
import argparse
from contextlib import contextmanager
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import tarfile
import uuid

SOURCE_MANIFEST = 'frozen-source.json'
RECEIPT = 'frozen-install.json'
ENTRYPOINT = 'run_frozen.sh'
TRANSACTION = '.deploy-transaction.json'
# Reviewed synthetic redaction input in the existing test. An edited blob is
# rescanned without this exception; paths alone can never suppress findings.
REVIEWED_FIXTURES = {
    ('ros2_ws/src/rover_drive/test/test_field_recording.py', 'assigned credential'):
        '81aaa415403a22389c6f2cc21810a39899a2f0ca3157279ed33d87973f1b8e1c',
}
BUILD_COMMAND = ['colcon', 'build', '--merge-install', '--parallel-workers', '2',
                 '--cmake-args', '-DBUILD_TESTING=OFF']
REQUIRED = ('setup.bash', 'share/rover_drive/launch/drive.launch.py',
            'share/rover_drive/launch/layer0.launch.py', 'share/rover_drive/config/rover.yaml',
            'lib/rover_drive/drive_node_cpp', 'lib/rover_imu/imu_node',
            'share/rover_autonomy/launch/autonomy.launch.py',
            'share/rover_autonomy/config/nav2.yaml')


class DeployError(RuntimeError):
    pass


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def encoded(value):
    return (json.dumps(value, sort_keys=True, separators=(',', ':')) + '\n').encode()


def safe_name(name):
    p = PurePosixPath(name)
    if (not name or '\\' in name or ':' in name or p.is_absolute()
            or any(x in ('', '.', '..') for x in name.split('/'))):
        raise DeployError(f'unsafe archive path: {name}')
    return p


def secret_scan(entries):
    """Scan raw bytes, including binary blobs. Report paths/rules, never values."""
    rules = {
        'private key': rb'-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----',
        'AWS access key': rb'\b(?:AKIA|ASIA)[A-Z0-9]{16}\b',
        'GitHub token': rb'\b(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,})',
        'credential URL': rb'(?i)\b(?:https?|ssh)://[^\s/:]+:[^\s/@]+@',
        'assigned credential': rb'''(?im)(?<![\w])(?:password|passwd|wifi_password|wifi_psk|psk|api_key|access_token|secret_key)["']?\s*[:=]\s*["']([^\s"'\r\n#;,}]{4,})''',
        'unquoted credential': rb'''(?im)^\s*(?:export\s+)?(?:password|passwd|wifi_password|wifi_psk|psk|api_key|access_token|secret_key)\s*=\s*([^\s"'\r\n#;,}]{4,})''',
        'Google API key': rb'\bAIza[0-9A-Za-z_-]{35}\b',
        'Slack token': rb'\bxox[baprs]-[0-9A-Za-z-]{20,}',
        'firmware Wi-Fi credential': rb'''\bWiFi\.begin\s*\(\s*"[^"\r\n]*"\s*,\s*"[^"\r\n]{4,}"''',
    }
    reviewed = []
    for name, (data, _) in entries.items():
        if (name.startswith('private/') or name.endswith('.local.md')
                or PurePosixPath(name).name in ('.env', 'id_rsa', 'id_ed25519')):
            raise DeployError(f'secret-bearing path in archive: {name}')
        for label, pattern in rules.items():
            for match in re.finditer(pattern, data):
                blob_hash = hashlib.sha256(data).hexdigest()
                if REVIEWED_FIXTURES.get((name, label)) == blob_hash:
                    reviewed.append({'path': name, 'rule': label, 'sha256': blob_hash,
                                     'reason': 'synthetic redaction test input, reviewed at S11b'})
                    continue
                # Explicit documentation placeholders carry no credentials.
                if label in ('assigned credential', 'unquoted credential') and (match[1].lower() in
                        (b'none', b'null', b'false', b'changeme', b'example', b'password')
                        or match[1].startswith((b'<', b'${', b'os.', b'str(', b'self.'))):
                    continue
                raise DeployError(f'secret scan: {label}: {name}')
    return {'rules': sorted(rules), 'files': len(entries), 'reviewed_fixtures': reviewed}


def pack(repo, commit, out):
    """Read only Git operations; uncommitted and ignored files cannot enter."""
    repo, out = Path(repo), Path(out)
    if not re.fullmatch(r'(?:[0-9a-f]{40}|[0-9a-f]{64})', commit):
        raise DeployError('pack requires a full commit SHA, never HEAD or a short ref')
    sha = subprocess.check_output(['git', '-C', str(repo), 'rev-parse', '--verify',
                                   f'{commit}^{{commit}}'], text=True).strip()
    if sha != commit:
        raise DeployError('commit must resolve to a full object ID')
    tree = subprocess.check_output(['git', '-C', str(repo), 'ls-tree', '-rz', sha])
    objects = {}
    for row in tree.split(b'\0'):
        if row:
            meta, name = row.split(b'\t', 1)
            mode, kind, oid = meta.split()
            objects[name.decode('utf-8')] = (mode, kind, oid)
    if any(kind != b'blob' for _, kind, _ in objects.values()):
        raise DeployError('submodules require vendoring before freeze')
    raw = subprocess.check_output(['git', '-C', str(repo), '-c', 'core.autocrlf=false',
                                   '-c', 'core.eol=lf', 'archive', '--format=tar', sha])
    entries = {}
    with tarfile.open(fileobj=io.BytesIO(raw)) as archive:
        for member in archive.getmembers():
            if member.isdir():
                continue
            safe_name(member.name)
            if not member.isfile() or member.name == SOURCE_MANIFEST:
                raise DeployError(f'unsupported source entry: {member.name}')
            data = archive.extractfile(member).read()
            entries[member.name] = (data, 0o755 if member.mode & 0o111 else 0o644)
    # Do not trust archive conversion settings or export-subst attributes. Obtain
    # the object bytes in one batch and compare every exported file to its blob.
    names = sorted(entries)
    if set(names) != set(objects):
        raise DeployError('archive attributes omitted files from the commit tree')
    requests = b''.join(objects[name][2] + b'\n' for name in names)
    blobs = io.BytesIO(subprocess.check_output(
        ['git', '-C', str(repo), 'cat-file', '--batch'], input=requests))
    for name in names:
        oid, kind, size = blobs.readline().split()
        data = blobs.read(int(size))
        if blobs.read(1) != b'\n' or oid != objects[name][2] or kind != b'blob':
            raise DeployError('invalid object-store response')
        if entries[name][0] != data:
            raise DeployError(f'git archive converted raw blob: {name}')
    scan = secret_scan(entries)
    if 'ros2_ws/src/rover_drive/package.xml' not in entries:
        raise DeployError('archive lacks the complete rover workspace')
    manifest = {'schema': 1, 'commit': sha, 'secret_scan': scan, 'files': {
        name: {'sha256': hashlib.sha256(data).hexdigest(), 'mode': mode}
        for name, (data, mode) in sorted(entries.items())}}
    entries[SOURCE_MANIFEST] = (encoded(manifest), 0o644)
    out.parent.mkdir(parents=True, exist_ok=True)
    temporary = out.with_name(out.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        with tarfile.open(temporary, 'w', format=tarfile.USTAR_FORMAT) as archive:
            for name, (data, mode) in sorted(entries.items()):
                info = tarfile.TarInfo(name)
                info.size, info.mode, info.mtime = len(data), mode, 0
                archive.addfile(info, io.BytesIO(data))
        os.replace(temporary, out)
    finally:
        temporary.unlink(missing_ok=True)
    return {'commit': sha, 'sha256': digest(out), 'archive': str(out)}


def read_archive(path, expected, with_entries=False):
    # One open: hash, parse, validate and later extract this exact byte snapshot.
    raw = Path(path).read_bytes()
    if not re.fullmatch(r'[0-9a-f]{64}', expected) or hashlib.sha256(raw).hexdigest() != expected:
        raise DeployError('archive SHA256 differs from PC receipt')
    entries = {}
    with tarfile.open(fileobj=io.BytesIO(raw)) as archive:
        members = archive.getmembers()
        names = [m.name for m in members]
        if len(names) != len(set(names)):
            raise DeployError('duplicate archive paths')
        for member in members:
            safe_name(member.name)
            if not member.isfile():
                raise DeployError('only regular source files are accepted')
        manifest = json.load(archive.extractfile(SOURCE_MANIFEST))
        if (manifest.get('schema') != 1 or not re.fullmatch(r'[0-9a-f]{40,64}', manifest.get('commit', ''))
                or not isinstance(manifest.get('files'), dict) or not manifest['files']):
            raise DeployError('invalid source manifest')
        if set(names) != set(manifest['files']) | {SOURCE_MANIFEST}:
            raise DeployError('source file set differs from manifest')
        for member in members:
            if member.name == SOURCE_MANIFEST:
                continue
            expected_file = manifest['files'][member.name]
            data = archive.extractfile(member).read()
            entries[member.name] = (data, member.mode)
            actual = hashlib.sha256(data).hexdigest()
            if actual != expected_file['sha256'] or member.mode != expected_file['mode']:
                raise DeployError(f'source hash/mode mismatch: {member.name}')
        entries[SOURCE_MANIFEST] = (archive.extractfile(SOURCE_MANIFEST).read(), 0o644)
    secret_scan({n: e for n, e in entries.items() if n != SOURCE_MANIFEST})
    return (manifest, entries) if with_entries else manifest


@contextmanager
def locked(root):
    root = Path(root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    lock = root / '.deploy.lock'
    stream = None
    acquired = False
    try:
        try:
            stream = lock.open('a+b')
            if os.name == 'nt':
                import msvcrt
                stream.write(b'\0')
                stream.flush()
                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            acquired = True
        except OSError as exc:
            raise DeployError('another deploy is active or lock is unavailable') from exc
        yield root
    finally:
        if stream:
            if acquired and os.name == 'nt':
                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            stream.close()  # OS releases lock even on SIGKILL/reboot.


def sync_dir(path):
    if os.name != 'nt':
        fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def write_atomic(path, data):
    path = Path(path)
    tmp = path.with_name('.' + path.name + '-' + uuid.uuid4().hex)
    try:
        with tmp.open('xb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
        sync_dir(path.parent)
    finally:
        tmp.unlink(missing_ok=True)


def pin_path(root, release_id):
    """Sibling trust directory: never inside a release or its mutable receipt."""
    root = Path(root).resolve()
    pins = root.with_name(root.name + '-pins')
    if pins.is_symlink():
        raise DeployError('external pin directory must not be a symlink')
    return pins / (release_id + '.json')


def release_pin(receipt):
    return {'schema': 1, 'archive_sha256': receipt['archive_sha256'],
            'receipt_sha256': hashlib.sha256(encoded(receipt)).hexdigest(),
            'install_sha256': hashlib.sha256(encoded(receipt['install'])).hexdigest(),
            'entrypoint_sha256': receipt['entrypoint_sha256']}


def install_inventory(install):
    install = Path(install).resolve()
    result = {}
    for path in sorted(install.rglob('*')):
        name = path.relative_to(install).as_posix()
        if path.is_symlink():
            if not path.resolve().is_relative_to(install) or not path.exists():
                raise DeployError(f'install link escapes or is broken: {name}')
            result[name] = {'link': os.readlink(path)}
        elif path.is_file():
            result[name] = {'sha256': digest(path), 'mode': path.stat().st_mode & 0o777}
    for name in REQUIRED:
        if name not in result:
            raise DeployError(f'install missing {name}')
    return result


def build_ros(release):
    """Clean overlay, bounded native build, no symlink-install, no test targets."""
    env = os.environ.copy()
    for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH',
                'PYTHONPATH', 'LD_LIBRARY_PATH', 'ROS_PACKAGE_PATH', 'COLCON_CURRENT_PREFIX'):
        env.pop(key, None)
    defaults = release / 'colcon-defaults.yaml'
    defaults.write_text('{}\n')
    env.update(MAKEFLAGS='-j2', CMAKE_BUILD_PARALLEL_LEVEL='2',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               COLCON_HOME=str(release / 'colcon-home'), COLCON_DEFAULTS_FILE=str(defaults))
    with (release / 'build.log').open('wb') as log:
        subprocess.run(['/bin/bash', '--noprofile', '--norc', '-c',
                        'set -eo pipefail; source /opt/ros/humble/setup.bash; exec "$@"',
                        'frozen-build', *BUILD_COMMAND],
                       cwd=release / 'src/ros2_ws', env=env, stdout=log,
                       stderr=subprocess.STDOUT, check=True, timeout=10800)


def verify(root, release_id):
    root = Path(root).resolve()
    if not re.fullmatch(r'[0-9a-f]{40,64}-[0-9a-f]{16}', release_id):
        raise DeployError('invalid release ID')
    release = root / 'releases' / release_id
    if release.is_symlink() or not release.resolve().is_relative_to(root / 'releases'):
        raise DeployError('release directory escapes root')
    if (release / '.building').exists():
        raise DeployError('release build is incomplete')
    receipt = json.loads((release / RECEIPT).read_text())
    external = pin_path(root, release_id)
    if external.is_symlink() or json.loads(external.read_text()) != release_pin(receipt):
        raise DeployError('external PC pin differs from release receipt')
    source = json.loads((release / 'src' / SOURCE_MANIFEST).read_text())
    expected_id = source['commit'] + '-' + receipt['archive_sha256'][:16]
    if expected_id != release_id or receipt['build_command'] != BUILD_COMMAND:
        raise DeployError('release identity/build options mismatch')
    if hashlib.sha256(encoded(source)).hexdigest() != receipt['source_manifest_sha256']:
        raise DeployError('source manifest changed')
    entrypoint = release / ENTRYPOINT
    if entrypoint.is_symlink() or digest(entrypoint) != receipt['entrypoint_sha256']:
        raise DeployError('frozen entrypoint changed')
    for name, entry in source['files'].items():
        safe_name(name)
        path = release / 'src' / name
        if path.is_symlink() or digest(path) != entry['sha256'] or (os.name != 'nt' and path.stat().st_mode & 0o777 != entry['mode']):
            raise DeployError(f'source changed: {name}')
    actual = install_inventory(release / 'src/ros2_ws/install')
    if actual != receipt['install']:
        raise DeployError('installed file set/hash/mode changed')
    return receipt


def stage(archive, expected, root, builder=build_ros):
    manifest, entries = read_archive(archive, expected, with_entries=True)
    release_id = manifest['commit'] + '-' + expected[:16]
    with locked(root) as root:
        recover(root)
        releases = root / 'releases'
        releases.mkdir(exist_ok=True)
        if releases.is_symlink():
            raise DeployError('releases must be a real directory')
        release = releases / release_id
        if release.exists():
            # A failed build is never reused; only our own marked partial tree
            # can be removed, under the lock, while it is not active.
            if release.is_symlink():
                raise DeployError('release is a symlink')
            if (release / '.building').is_file():
                if any(p.is_symlink() and p.resolve() == release for p in (root/'current', root/'previous')):
                    raise DeployError('incomplete release is selected')
                if (release / '.building').read_text() != expected:
                    raise DeployError('partial build identity mismatch')
                shutil.rmtree(release)
            else:
                verify(root, release_id)
                return release_id
        release.mkdir()
        (release / '.building').write_text(expected)
        src = release / 'src'
        src.mkdir()
        for name, (data, mode) in entries.items():
            target = src / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            target.chmod(mode)
        builder(release)
        entrypoint = release / ENTRYPOINT
        entrypoint.write_text(
            '#!/bin/bash\nset -eo pipefail\n'
            'release="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"\n'
            'unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH\n'
            'export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1\n'
            f'export ROVER_BUILD_GIT_SHA={manifest["commit"]}\n'
            f'export ROVER_BUILD_ID={release_id}\n'
            'source /opt/ros/humble/setup.bash\n'
            'source "$release/src/ros2_ws/install/setup.bash"\n'
            'cd "$release/src"\n'
            'exec ros2 launch rover_drive drive.launch.py\n', encoding='utf-8', newline='\n')
        entrypoint.chmod(0o755)
        receipt = {'schema': 1, 'commit': manifest['commit'], 'archive_sha256': expected,
                   'source_manifest_sha256': hashlib.sha256(encoded(manifest)).hexdigest(),
                   'entrypoint_sha256': digest(entrypoint),
                   'build_command': BUILD_COMMAND, 'install': install_inventory(src/'ros2_ws/install')}
        (release / RECEIPT).write_bytes(encoded(receipt))
        external = pin_path(root, release_id)
        external.parent.mkdir(parents=True, exist_ok=True)
        if external.exists() and external.read_bytes() != encoded(release_pin(receipt)):
            raise DeployError('existing external pin changed; operator must review rebuild')
        write_atomic(external, encoded(release_pin(receipt)))
        (release / '.building').unlink()
        try:
            verify(root, release_id)
        except Exception:
            (release / '.building').write_text(expected)
            raise
    return release_id


def selected(root, name, check=True):
    link = root / name
    if not link.is_symlink():
        if link.exists():
            raise DeployError(f'{name} must be a symlink')
        return None
    target = link.resolve()
    if target.parent != root / 'releases':
        raise DeployError(f'{name} escapes releases')
    if check:
        verify(root, target.name)
    return target.name


def switch_link(root, name, release_id):
    if release_id is None:
        (root / name).unlink(missing_ok=True)
        sync_dir(root)
        return
    if not re.fullmatch(r'[0-9a-f]{40,64}-[0-9a-f]{16}', release_id):
        raise DeployError('invalid pointer target')
    tmp = root / ('.' + name + '-' + uuid.uuid4().hex)
    try:
        tmp.symlink_to(Path('releases') / release_id, target_is_directory=True)
        replace_link(tmp, root / name)
        sync_dir(root)
    finally:
        tmp.unlink(missing_ok=True)


def replace_link(source, target):
    """POSIX rename on rover; Windows POSIX rename for local directory-link tests.

    MoveFileEx (os.replace) cannot replace a Windows directory reparse point.
    FileRenameInfoEx supplies the same replace-existing semantics without an
    unlink gap. An unsupported filesystem fails closed, never unlink-then-move.
    """
    if os.name != 'nt' or not target.is_symlink():
        os.replace(source, target)
        return
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    create = kernel.CreateFileW
    create.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
                       wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
    create.restype = wintypes.HANDLE
    handle = create(str(source), 0x10000, 7, None, 3, 0x02200000, None)
    if handle == wintypes.HANDLE(-1).value:
        raise ctypes.WinError(ctypes.get_last_error())
    name = str(target.absolute())
    class Rename(ctypes.Structure):
        _fields_ = [('Flags', wintypes.DWORD), ('RootDirectory', wintypes.HANDLE),
                    ('FileNameLength', wintypes.DWORD), ('FileName', wintypes.WCHAR * (len(name)+1))]
    info = Rename(3, None, len(name)*2, name)  # REPLACE_IF_EXISTS | POSIX_SEMANTICS
    rename = kernel.SetFileInformationByHandle
    rename.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
    rename.restype = wintypes.BOOL
    close = kernel.CloseHandle
    close.argtypes = [wintypes.HANDLE]
    try:
        if not rename(handle, 22, ctypes.byref(info), ctypes.sizeof(info)):
            raise ctypes.WinError(ctypes.get_last_error())
    finally:
        close(handle)


def recover(root):
    """Undo an uncommitted selection, repeatably, before any launch or switch."""
    journal = root / TRANSACTION
    if not journal.exists():
        return
    before = json.loads(journal.read_text())
    if set(before) != {'current', 'previous'}:
        raise DeployError('invalid activation journal')
    failures = []
    for name in ('current', 'previous'):
        try:
            if selected(root, name, check=False) != before[name]:
                switch_link(root, name, before[name])
        except (OSError, DeployError) as exc:
            failures.append(f'{name}: {exc}')
    if failures:
        # Attempt both even if one filesystem operation fails. Keep the journal
        # and refuse startup; the next recovery retries only unrestored links.
        raise DeployError('pointer restoration incomplete: '+'; '.join(failures))
    journal.unlink()
    sync_dir(root)


def activate(root, release_id=None, rollback=False):
    with locked(root) as root:
        recover(root)
        old = selected(root, 'current', check=not rollback)
        previous = selected(root, 'previous')
        target = previous if rollback else release_id
        if target is None:
            raise DeployError('no verified rollback target')
        verify(root, target)  # No pointer mutation until all hashes pass.
        if old == target:
            return target
        before = {'current': old, 'previous': previous}
        write_atomic(root / TRANSACTION, encoded(before))
        try:
            if old and not rollback:
                switch_link(root, 'previous', old)
            switch_link(root, 'current', target)
            verify(root, target)
            (root / TRANSACTION).unlink()
            sync_dir(root)
        except BaseException:
            if not (root / TRANSACTION).exists():
                write_atomic(root / TRANSACTION, encoded(before))
            recover(root)
            raise
        return target


def startup(root):
    """Host-installed verifier owns startup; never execute an unverified wrapper."""
    with locked(root) as root:
        recover(root)
        release_id = selected(root, 'current')
        if release_id is None:
            raise DeployError('no current release')
        launcher = root / 'releases' / release_id / ENTRYPOINT
    os.execv('/bin/bash', ['/bin/bash', str(launcher)])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = ap.add_subparsers(dest='action', required=True)
    p = commands.add_parser('pack')
    p.add_argument('--repo', type=Path, required=True)
    p.add_argument('--commit', required=True)
    p.add_argument('--out', type=Path, required=True)
    p = commands.add_parser('stage')
    p.add_argument('--archive', type=Path, required=True)
    p.add_argument('--sha256', required=True)
    p.add_argument('--root', type=Path, required=True)
    for name in ('activate', 'rollback', 'verify', 'run', 'recover'):
        p = commands.add_parser(name)
        p.add_argument('--root', type=Path, required=True)
        if name in ('activate', 'verify'):
            p.add_argument('--release', required=True)
    args = ap.parse_args(argv)
    try:
        if args.action == 'pack':
            result = pack(args.repo, args.commit, args.out)
        elif args.action == 'stage':
            release_id = stage(args.archive, args.sha256, args.root)
            external = pin_path(args.root, release_id)
            result = {'release': release_id, 'pins': str(external),
                      'pins_sha256': digest(external), **json.loads(external.read_text())}
        elif args.action == 'verify':
            result = verify(args.root, args.release)
        elif args.action == 'run':
            startup(args.root)
            return 0
        elif args.action == 'recover':
            with locked(args.root) as root:
                recover(root)
            result = 'recovered'
        else:
            result = activate(args.root, getattr(args, 'release', None), rollback=args.action == 'rollback')
    except (OSError, ValueError, KeyError, tarfile.TarError, DeployError, subprocess.SubprocessError) as exc:
        ap.exit(1, f'FAIL: {exc}\n')
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
