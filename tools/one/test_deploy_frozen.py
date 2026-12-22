"""Release lifecycle against local directories only; never SSH or ROS builds."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
from unittest.mock import patch

import pytest
import deploy_frozen as df


def archive(tmp_path, commit='a' * 40):
    entries = {'ros2_ws/src/rover_drive/package.xml': (b'<package/>', 0o644),
               'tools/entry.py': (commit.encode(), 0o755)}
    manifest = {'schema': 1, 'commit': commit, 'files': {
        name: {'sha256': df.hashlib.sha256(data).hexdigest(), 'mode': mode}
        for name, (data, mode) in entries.items()}}
    entries[df.SOURCE_MANIFEST] = (df.encoded(manifest), 0o644)
    path = tmp_path / (commit + '.tar')
    with tarfile.open(path, 'w') as tar:
        for name, (data, mode) in entries.items():
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(data), mode
            tar.addfile(info, io.BytesIO(data))
    return path, df.digest(path)


def builder(release):
    workspace = release / 'src/ros2_ws'
    assert not any((workspace / name).exists() for name in ('build', 'install', 'log'))
    (workspace / 'build').mkdir()
    install = workspace / 'install'
    for name in df.REQUIRED:
        path = install / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(str(release))  # emulate native absolute build prefixes


def staged(tmp_path, commit='a' * 40):
    path, sha = archive(tmp_path, commit)
    root = tmp_path / 'fake-rover'
    return root, df.stage(path, sha, root, builder)


def test_pack_actual_commit_is_deterministic_and_excludes_uncommitted(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    commit = subprocess.check_output(['git', '-C', str(repo), 'rev-parse', 'HEAD'], text=True).strip()
    a = df.pack(repo, commit, tmp_path/'a.tar')
    b = df.pack(repo, commit, tmp_path/'b.tar')
    assert a['sha256'] == b['sha256']
    manifest = df.read_archive(tmp_path/'a.tar', a['sha256'])
    assert 'private/team/s11/register.md' not in manifest['files']
    assert 'README.md' in manifest['files']
    with tarfile.open(tmp_path/'a.tar') as tar:
        for member in tar.getmembers():
            if member.name == df.SOURCE_MANIFEST:
                continue
            raw = subprocess.check_output(['git', '-C', str(repo), 'cat-file', 'blob',
                                           commit + ':' + member.name])
            assert tar.extractfile(member).read() == raw, member.name


def test_stage_builds_once_and_never_activates(tmp_path):
    path, sha = archive(tmp_path)
    calls = []
    def build(release):
        calls.append(release)
        builder(release)
    root = tmp_path/'fake-rover'
    release = df.stage(path, sha, root, build)
    assert df.stage(path, sha, root, build) == release
    assert len(calls) == 1
    assert not (root/'current').exists()
    assert df.verify(root, release)['archive_sha256'] == sha


def test_atomic_activation_and_idempotent_rollback_no_rebuild(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    bpath, bsha = archive(tmp_path, 'b'*40)
    b = df.stage(bpath, bsha, root, builder)
    original = df.replace_link
    observations = []
    def replace(src, dst):
        if Path(dst).name == 'current':
            observations.append((root/'current').resolve().name)
        original(src, dst)
        if Path(dst).name == 'current':
            observations.append((root/'current').resolve().name)
    with patch.object(df, 'replace_link', replace):
        df.activate(root, b)
    assert observations == [a, b]
    assert df.activate(root, b) == b
    assert (root/'previous').resolve().name == a
    assert df.activate(root, rollback=True) == a
    assert df.activate(root, rollback=True) == a
    assert (root/'current').resolve().name == a


def test_failed_build_keeps_old_release_and_retry_starts_clean(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    path, sha = archive(tmp_path, 'b'*40)
    def fail(release):
        builder(release)
        raise RuntimeError('compiler failed')
    with pytest.raises(RuntimeError, match='compiler failed'):
        df.stage(path, sha, root, fail)
    assert (root/'current').resolve().name == a
    b = df.stage(path, sha, root, builder)
    df.verify(root, b)


@pytest.mark.parametrize('mutation', ['source', 'installed', 'extra', 'missing', 'receipt', 'entrypoint', 'mode'])
def test_corruption_blocks_verify_and_switch(tmp_path, mutation):
    root, a = staged(tmp_path)
    release = root/'releases'/a
    install = release/'src/ros2_ws/install'
    if mutation == 'source':
        (release/'src/tools/entry.py').write_text('unqualified edit')
    elif mutation == 'installed':
        (install/'setup.bash').write_text('wrong bytes')
    elif mutation == 'extra':
        (install/'stale_plugin.so').write_text('old')
    elif mutation == 'missing':
        (install/'setup.bash').unlink()
    elif mutation == 'receipt':
        p = release/df.RECEIPT
        value = json.loads(p.read_text())
        value['build_command'] = ['colcon', 'build', '--symlink-install']
        p.write_text(json.dumps(value))
    elif mutation == 'entrypoint':
        (release/df.ENTRYPOINT).write_text('old launch')
    else:
        if os.name == 'nt':
            pytest.skip('POSIX execute mode is not represented on Windows')
        (install/'setup.bash').chmod(0o777)
    with pytest.raises(df.DeployError):
        df.activate(root, a)
    assert not (root/'current').exists()


@pytest.mark.parametrize('kind', ['wrong_hash', 'truncated', 'traversal', 'absolute', 'symlink', 'duplicate', 'extra'])
def test_bad_archives_never_build(tmp_path, kind):
    path, sha = archive(tmp_path)
    if kind == 'wrong_hash':
        sha = '0'*64
    elif kind == 'truncated':
        path.write_bytes(path.read_bytes()[:100])
    else:
        name = {'traversal':'../escape', 'absolute':'/escape', 'symlink':'link',
                'duplicate':'tools/entry.py', 'extra':'extra.py'}[kind]
        with tarfile.open(path, 'a') as tar:
            info = tarfile.TarInfo(name)
            if kind == 'symlink':
                info.type, info.linkname = tarfile.SYMTYPE, '/tmp'
            tar.addfile(info, io.BytesIO())
        sha = df.digest(path)
    with pytest.raises((df.DeployError, tarfile.TarError, KeyError)):
        df.stage(path, sha, tmp_path/'fake', lambda _: pytest.fail('build must not run'))


def test_missing_install_files_leave_incomplete_and_cannot_activate(tmp_path):
    path, sha = archive(tmp_path)
    root = tmp_path/'fake'
    with pytest.raises(df.DeployError, match='missing'):
        df.stage(path, sha, root, lambda r: (r/'src/ros2_ws/install').mkdir())
    release = next((root/'releases').iterdir())
    with pytest.raises(df.DeployError, match='incomplete'):
        df.activate(root, release.name)


def test_lock_blocks_concurrent_stage_without_changing_current(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    with df.locked(root):
        with pytest.raises(df.DeployError, match='another deploy'):
            df.activate(root, a)
    assert (root/'current').resolve().name == a


def test_escaped_install_symlink_and_nonlink_current_are_rejected(tmp_path):
    root, a = staged(tmp_path)
    install = root/'releases'/a/'src/ros2_ws/install'
    (install/'outside').symlink_to(tmp_path, target_is_directory=True)
    with pytest.raises(df.DeployError, match='escapes'):
        df.verify(root, a)
    (install/'outside').unlink()
    (root/'current').mkdir()
    with pytest.raises(df.DeployError, match='symlink'):
        df.activate(root, a)


def test_native_build_propagates_failure_and_has_no_inherited_overlay(tmp_path):
    with patch.object(df.subprocess, 'run', side_effect=subprocess.CalledProcessError(1, 'colcon')) as run:
        with patch.dict(os.environ, {'AMENT_PREFIX_PATH':'/stale', 'PYTHONPATH':'/stale'}):
            with pytest.raises(subprocess.CalledProcessError):
                df.build_ros(tmp_path)
    args, kw = run.call_args
    assert '-DBUILD_TESTING=OFF' in args[0]
    assert '--symlink-install' not in args[0]
    assert 'AMENT_PREFIX_PATH' not in kw['env'] and 'PYTHONPATH' not in kw['env']
    assert kw['check'] is True and kw['timeout'] == 10800


def test_rollback_can_recover_from_corrupted_current(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    path, sha = archive(tmp_path, 'b'*40)
    b = df.stage(path, sha, root, builder)
    df.activate(root, b)
    (root/'releases'/b/'src/ros2_ws/install/setup.bash').write_text('bad')
    assert df.activate(root, rollback=True) == a
    assert df.activate(root, rollback=True) == a


def test_failed_atomic_switch_keeps_current_readable(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    path, sha = archive(tmp_path, 'b'*40)
    b = df.stage(path, sha, root, builder)
    original = df.replace_link
    def fail(source, target):
        if target.name == 'current':
            raise OSError('injected rename failure')
        original(source, target)
    with patch.object(df, 'replace_link', fail), pytest.raises(OSError):
        df.activate(root, b)
    assert (root/'current').resolve().name == a
    assert (root/'current/src/ros2_ws/install/setup.bash').read_text()


@pytest.mark.parametrize('ref', ['HEAD', '620c1e9', 'main'])
def test_pack_requires_full_sha(tmp_path, ref):
    with pytest.raises(df.DeployError, match='full commit SHA'):
        df.pack(tmp_path, ref, tmp_path/'out.tar')


@pytest.mark.parametrize('value', [b'-----BEGIN ' + b'PRIVATE KEY-----',
                                 b'password' + b' = "real-pass-1234"',
                                 b'wifi_password' + b'=radio-secret-1234',
                                 b'https://' + b'user:realpass@host/path'])
def test_raw_secret_scan_reports_rule_without_value(value):
    with pytest.raises(df.DeployError) as error:
        df.secret_scan({'firmware.bin': (b'\x00\n' + value, 0o644)})
    # Assigned credential test starts at a line boundary.
    assert value.decode() not in str(error.value)


def test_stage_uses_verified_snapshot_even_if_archive_changes(tmp_path):
    path, sha = archive(tmp_path)
    original = df.read_archive
    def replace_after_read(*args, **kw):
        verified = original(*args, **kw)
        path.write_bytes(b'not the verified archive any more')
        return verified
    with patch.object(df, 'read_archive', replace_after_read):
        release_id = df.stage(path, sha, tmp_path/'fake', builder)
    df.verify(tmp_path/'fake', release_id)


def test_matching_forged_install_and_receipt_cannot_change_external_pin(tmp_path):
    root, release_id = staged(tmp_path)
    release = root/'releases'/release_id
    pin = df.pin_path(root, release_id).read_bytes()
    (release/'src/ros2_ws/install/setup.bash').write_text('forged')
    receipt = json.loads((release/df.RECEIPT).read_text())
    receipt['install'] = df.install_inventory(release/'src/ros2_ws/install')
    (release/df.RECEIPT).write_bytes(df.encoded(receipt))
    with pytest.raises(df.DeployError, match='external PC pin'):
        df.verify(root, release_id)
    assert df.pin_path(root, release_id).read_bytes() == pin


def three_releases(tmp_path):
    root, a = staged(tmp_path)
    df.activate(root, a)
    path, sha = archive(tmp_path, 'b'*40)
    b = df.stage(path, sha, root, builder)
    df.activate(root, b)
    path, sha = archive(tmp_path, 'c'*40)
    c = df.stage(path, sha, root, builder)
    return root, a, b, c


@pytest.mark.parametrize('failure', ['previous', 'current', 'recheck', 'interrupt'])
def test_failed_activation_restores_both_pointers_and_original_fallback(tmp_path, failure):
    root, a, b, c = three_releases(tmp_path)
    replace, verify = df.replace_link, df.verify
    injected = False
    def fail_replace(source, target):
        nonlocal injected
        if not injected and target.name == failure:
            injected = True
            raise OSError('rename failure')
        replace(source, target)
        if not injected and failure == 'interrupt' and target.name == 'current':
            injected = True
            raise KeyboardInterrupt()
    def fail_verify(*args):
        if failure == 'recheck' and (root/'current').resolve().name == c:
            raise df.DeployError('recheck failure')
        return verify(*args)
    with patch.object(df, 'replace_link', fail_replace), patch.object(df, 'verify', fail_verify):
        with pytest.raises((OSError, df.DeployError, KeyboardInterrupt)):
            df.activate(root, c)
    assert (root/'current').resolve().name == b
    assert (root/'previous').resolve().name == a
    assert not (root/df.TRANSACTION).exists()
    assert df.activate(root, rollback=True) == a
    assert df.activate(root, rollback=True) == a


def test_process_death_after_rename_recovers_on_next_startup(tmp_path):
    root, a, b, c = three_releases(tmp_path)
    script = '''import os, sys
from pathlib import Path
import deploy_frozen as df
original = df.replace_link
def kill(source, target):
    original(source, target)
    if target.name == 'current':
        os._exit(73)
df.replace_link = kill
df.activate(Path(sys.argv[1]), sys.argv[2])
'''
    env = dict(os.environ, PYTHONPATH=str(Path(df.__file__).parent))
    process = subprocess.run([sys.executable, '-c', script, str(root), c], env=env)
    assert process.returncode == 73
    assert (root/df.TRANSACTION).exists()
    with patch.object(df.os, 'execv') as launch:
        df.startup(root)
    assert (root/'current').resolve().name == b
    assert (root/'previous').resolve().name == a
    assert str(root/'releases'/b/df.ENTRYPOINT) in launch.call_args.args[1]
    assert df.activate(root, rollback=True) == a
    assert df.activate(root, rollback=True) == a


def test_startup_verifies_before_any_exec(tmp_path):
    root, release_id = staged(tmp_path)
    df.activate(root, release_id)
    (root/'releases'/release_id/df.ENTRYPOINT).write_text('corrupt')
    with patch.object(df.os, 'execv') as launch, pytest.raises(df.DeployError):
        df.startup(root)
    launch.assert_not_called()


def test_restore_failure_still_restores_other_pointer_and_is_retryable(tmp_path):
    root, a, b, c = three_releases(tmp_path)
    original = df.replace_link
    def fail_restore(source, target):
        if target.name == 'current' and (root/'current').resolve().name == c:
            raise OSError('filesystem temporarily unavailable')
        original(source, target)
    original_verify = df.verify
    def fail_recheck(*args):
        if (root/'current').resolve().name == c:
            raise df.DeployError('bad recheck')
        return original_verify(*args)
    with patch.object(df, 'replace_link', fail_restore), patch.object(df, 'verify', fail_recheck):
        with pytest.raises(df.DeployError, match='restoration incomplete'):
            df.activate(root, c)
        assert (root/'previous').resolve().name == a
        assert (root/df.TRANSACTION).exists()
        with patch.object(df.os, 'execv') as execute, pytest.raises(df.DeployError):
            df.startup(root)
        execute.assert_not_called()
    with df.locked(root):
        df.recover(root)
        df.recover(root)
    assert (root/'current').resolve().name == b
    assert (root/'previous').resolve().name == a


def test_failed_first_activation_restores_absent_pointers(tmp_path):
    root, release_id = staged(tmp_path)
    original = df.verify
    def fail_recheck(*args):
        if (root/'current').is_symlink():
            raise df.DeployError('first activation recheck')
        return original(*args)
    with patch.object(df, 'verify', fail_recheck), pytest.raises(df.DeployError):
        df.activate(root, release_id)
    assert not (root/'current').is_symlink()
    assert not (root/'previous').is_symlink()


def test_secret_scan_fixture_exception_is_bound_to_exact_blob():
    repo = Path(__file__).resolve().parents[2]
    name = 'ros2_ws/src/rover_drive/test/test_field_recording.py'
    raw = subprocess.check_output(['git', '-C', str(repo), 'cat-file', 'blob', 'HEAD:'+name])
    assert df.secret_scan({name: (raw, 0o644)})['reviewed_fixtures']
    with pytest.raises(df.DeployError, match='assigned credential'):
        df.secret_scan({name: (raw+b'\n# edited fixture\n', 0o644)})
