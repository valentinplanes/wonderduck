import builtins
import errno
import fcntl
import hashlib
import importlib.util
from contextlib import ExitStack, nullcontext, redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


SCRIPT = Path(__file__).resolve().parents[1] / 'update.py'
SPEC = importlib.util.spec_from_file_location('software_update_cli', SCRIPT)
UPDATE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(UPDATE)


class SoftwareUpdateTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.stage = self.root / '.software-update-test'
        self.stage.mkdir()
        (self.stage / 'previous.tar').touch()
        self.binary = self.root / 'robotd'
        self.checkpoint = ([(self.root, '1' * 40, '', 'origin'),
                            (self.root / 'extensions/wonderduck_studio', '2' * 40, '', 'origin')],
                           '', [self.binary])
        self.runtime = SimpleNamespace(OBJECT_MODEL='models/object', ROBOT_LOCK=self.root / 'robot.lock',
                                       MARKER='.runtime-release.json',
                                       digest_file=lambda p: hashlib.sha256(p.read_bytes()).hexdigest(),
                                       ensure_robot_lock=Mock(), check_processes=Mock(),
                                       exclusive_lock=lambda _: nullcontext(),
                                       pending=lambda _: [])
        self.compatible = self.root / 'compatible'
        self.compatible.write_bytes(b'radxa,zero-3w\0rockchip,rk3566\0')
        self.system = SimpleNamespace(machine='aarch64')
        patches = ExitStack()
        self.addCleanup(patches.close)
        patches.enter_context(patch.object(UPDATE, 'ROOT', self.root))
        patches.enter_context(patch.object(UPDATE, 'DEVICE_COMPATIBLE', self.compatible))
        patches.enter_context(patch.object(UPDATE, 'UPDATE_SOURCE_CONFIG', self.root / 'update-source.json'))
        patches.enter_context(patch.object(UPDATE.os, 'uname', return_value=self.system))
        patches.enter_context(patch.dict(UPDATE.os.environ, {}, clear=False))

    def progress_disk_full(self):
        replace = UPDATE.os.replace

        def replace_file(source, target):
            if target == self.root / UPDATE.STATUS_FILE:
                raise OSError(errno.ENOSPC, 'No space left on device', str(target))
            return replace(source, target)

        return patch.object(UPDATE.os, 'replace', side_effect=replace_file)

    def test_previous_version_uses_legacy_install_marker(self):
        original_import = builtins.__import__

        def legacy_import(name, globals=None, locals=None, fromlist=(), level=0):
            if name == 'app.system.runtime_config' and 'software_version' in fromlist:
                raise ImportError('legacy Studio has no software_version')
            return original_import(name, globals, locals, fromlist, level)

        marker = self.root / '.runtime-release.json'
        with patch('builtins.__import__', side_effect=legacy_import):
            self.assertIsNone(UPDATE.previous_version())
            marker.write_text(json.dumps({'install_status': 'installed', 'tag': 'v0.1.4', 'version': '0.1.4'}))
            self.assertEqual(UPDATE.previous_version(), '0.1.4')
            marker.write_text(json.dumps({'install_status': 'installing', 'tag': 'v0.1.4', 'version': '0.1.4'}))
            self.assertIsNone(UPDATE.previous_version())
            marker.write_text(json.dumps({'install_status': 'installed', 'tag': 'v0.1.5', 'version': '0.1.4'}))
            self.assertIsNone(UPDATE.previous_version())

    def test_runtime_rollback_snapshot_covers_new_services_from_old_checkouts(self):
        runtime = UPDATE.load_installer(SCRIPT.with_name('runtime_release.py'))
        for platform in ('RK3566', 'UNOQ'):
            with self.subTest(platform=platform), patch.object(UPDATE, 'release_platform', return_value=platform):
                old_components = tuple(name for name in runtime.components_for(platform) if name != runtime.TOFD)
                old_runtime = SimpleNamespace(**{name: value for name, value in vars(runtime).items()
                                                 if not name.startswith('TOFD')})
                old_runtime.components_for = Mock(return_value=old_components)
                paths = UPDATE.checkpoint_paths(old_runtime)
                self.assertIn(self.root / runtime.TOFD, paths)
                self.assertIn(runtime.TOFD_TARGET, paths)
                self.assertIn(runtime.TOFD_SYSUSERS_TARGET, paths)
                self.assertIn(Path('/etc/systemd/system/robotd.service.wants/tofd.service'), paths)
                self.assertIn(UPDATE.FAN_UNIT, paths)
                self.assertIn(UPDATE.FAN_ENABLE_LINK, paths)
                for name in ('wonderduck-servo-guard.service', 'wonderduck-joycon-setup.service',
                             'wonderduck-joycon-watchdog.service'):
                    self.assertIn(Path('/etc/systemd/system') / name, paths)
                    self.assertIn(Path('/etc/systemd/system/multi-user.target.wants') / name, paths)

    def test_tofd_health_requires_the_new_daemon_socket_and_revision(self):
        unit = self.root / 'tofd.service'
        link = self.root / 'tofd.enabled'
        revision = '3' * 40
        identity = self.root / 'identity.json'
        with patch.object(UPDATE, 'TOFD_UNIT', unit), patch.object(UPDATE, 'TOFD_ENABLE_LINK', link), \
                patch.object(UPDATE, 'TOFD_RUNTIME', self.root):
            UPDATE.check_tofd_ready(revision)
            unit.touch()
            with self.assertRaisesRegex(ValueError, 'ToF 服务尚未就绪'):
                UPDATE.check_tofd_ready(revision)
            link.symlink_to(unit)
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
                listener.bind(str(self.root / 'tof.sock'))
                identity.write_text(json.dumps({'revision': '2' * 40}))
                with self.assertRaisesRegex(ValueError, 'ToF 服务尚未就绪'):
                    UPDATE.check_tofd_ready(revision)
                identity.write_text(json.dumps({'revision': revision}))
                UPDATE.check_tofd_ready(revision)

    def test_source_without_version_installs_latest_from_that_source(self):
        (self.root / '.git').mkdir()
        for name, source in (('gitee', UPDATE.SOURCES['2']), ('github', UPDATE.SOURCES['1'])):
            with self.subTest(source=name), \
                    patch.object(sys, 'argv', ['update.py', '--source', name, '--lang', 'zh']), \
                    patch.object(UPDATE, 'latest_release', return_value='0.1.6') as latest, \
                    patch.object(UPDATE, 'install', return_value=0) as install, \
                    patch('builtins.input', side_effect=AssertionError('unexpected prompt')), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(UPDATE.main(), 0)
                latest.assert_called_once_with(source, 'main')
                self.assertEqual(install.call_args.args[:4], (source, '0.1.6', UPDATE.TEXT['zh'], 'main'))

    def test_intranet_setting_overrides_both_public_sources_for_terminal_updates(self):
        (self.root / '.git').mkdir()
        repository = 'http://192.168.35.236:3000/wonderduck/wonderduck.git'
        UPDATE.UPDATE_SOURCE_CONFIG.write_text(json.dumps({'source': 'internal', 'repository': repository}))
        for options in ([], ['--source', 'github'], ['--source', 'gitee']):
            with self.subTest(options=options), \
                    patch.object(sys, 'argv', ['update.py', *options]), \
                    patch.object(UPDATE, 'latest_release', return_value='0.1.7-dev.1.2') as latest, \
                    patch.object(UPDATE, 'install', return_value=0) as install, \
                    patch('builtins.input', side_effect=AssertionError('unexpected prompt')), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(UPDATE.main(), 0)
                selected = install.call_args.args[0]
                self.assertEqual(selected[1], repository)
                latest.assert_called_once_with(selected, 'develop')
                self.assertEqual(install.call_args.args[1:4], ('0.1.7-dev.1.2', UPDATE.TEXT['zh'], 'develop'))
                self.assertEqual(UPDATE.os.environ['WONDERDUCK_INTERNAL_RELEASE_REPO'], repository)

    def test_source_info_matches_the_internal_setting_and_rejects_invalid_config(self):
        (self.root / '.git').mkdir()
        config = UPDATE.UPDATE_SOURCE_CONFIG
        config.write_text(json.dumps({'source': 'internal', 'repository':
                                     'http://192.168.35.236:3000/wonderduck/wonderduck.git'}))
        with patch.object(sys, 'argv', ['update.py', '--source', 'github', '--source-info']), \
                redirect_stdout(io.StringIO()) as output:
            self.assertEqual(UPDATE.main(), 0)
        self.assertEqual(json.loads(output.getvalue()), {'source': 'internal', 'channel': 'develop',
                         'host': '192.168.35.236', 'port': 3000, 'scheme': 'http'})
        for repository in ('https://user@example.com/wonderduck/wonderduck.git',
                           'file:///wonderduck/wonderduck.git',
                           'http://example.com/wonderduck/other.git',
                           'http://example.com/wonderduck/wonderduck.git?extra=1'):
            with self.subTest(repository=repository):
                config.write_text(json.dumps({'source': 'internal', 'repository': repository}))
                with patch.object(sys, 'argv', ['update.py', '--lang', 'en', '--source', 'gitee', '--check']), \
                        patch.object(UPDATE, 'read_url') as read, redirect_stderr(io.StringIO()) as output:
                    self.assertEqual(UPDATE.main(), 1)
                    self.assertIn('Invalid intranet update configuration', output.getvalue())
                    read.assert_not_called()

    def test_absent_intranet_setting_preserves_public_sources(self):
        (self.root / '.git').mkdir()
        for name, host in (('gitee', 'gitee.com'), ('github', 'api.github.com')):
            with self.subTest(name=name), \
                    patch.object(sys, 'argv', ['update.py', '--source', name, '--source-info']), \
                    redirect_stdout(io.StringIO()) as output:
                self.assertEqual(UPDATE.main(), 0)
                self.assertEqual(json.loads(output.getvalue()), {'source': name, 'channel': 'main',
                                 'host': host, 'port': 443, 'scheme': 'https'})

    def test_intranet_terminal_update_does_not_downgrade_a_stable_release(self):
        (self.root / '.git').mkdir()
        UPDATE.UPDATE_SOURCE_CONFIG.write_text(json.dumps({'source': 'internal', 'repository':
                                     'http://192.168.35.236:3000/wonderduck/wonderduck.git'}))
        with patch.object(sys, 'argv', ['update.py', '--lang', 'en']), \
                patch.object(UPDATE, 'previous_version', return_value='0.1.6'), \
                patch.object(UPDATE, 'latest_release', return_value='0.1.6-dev.1.5'), \
                patch.object(UPDATE, 'install') as install, redirect_stdout(io.StringIO()), \
                redirect_stderr(io.StringIO()) as output:
            self.assertEqual(UPDATE.main(), 1)
            self.assertIn('older than the installed version', output.getvalue())
            install.assert_not_called()

    def test_intranet_candidate_must_preserve_the_effective_source(self):
        source = ('Internal', 'http://host/team/wonderduck.git', 'http://host/api/releases/latest',
                  'http://host/team/wonderduck/releases/download')
        details = UPDATE.source_details(source, 'develop')
        for response, accepted in ((details, True), ({**details, 'source': 'gitee'}, False), ({}, False)):
            with self.subTest(response=response), \
                    patch.object(UPDATE, 'command', side_effect=[SimpleNamespace(stdout=b'bootstrap'),
                        SimpleNamespace(stdout=json.dumps(response).encode())]):
                if accepted:
                    UPDATE.check_internal_candidate(source)
                else:
                    with self.assertRaisesRegex(ValueError, '不支持内网更新'):
                        UPDATE.check_internal_candidate(source)

    def test_internal_prerelease_offline_install_uses_develop_channel(self):
        (self.root / '.git').mkdir()
        UPDATE.UPDATE_SOURCE_CONFIG.write_text(json.dumps({'source': 'internal', 'repository':
                                     'http://192.168.35.236:3000/wonderduck/wonderduck.git'}))
        manifest = {'version': '0.1.7-dev.1.1', 'sha256': 'a' * 64}
        with patch.object(sys, 'argv', ['update.py', '--offline', '/tmp/source.tar', '/tmp/build.tar']), \
                patch.object(UPDATE, 'check_worktrees'), patch.object(UPDATE, 'load_installer'), \
                patch.object(UPDATE, 'verify_offline', return_value=manifest), \
                patch.object(UPDATE, 'install', return_value=0) as install, redirect_stdout(io.StringIO()):
            self.assertEqual(UPDATE.main(), 0)
        self.assertEqual(install.call_args.args[1:4], ('0.1.7-dev.1.1', UPDATE.TEXT['zh'], 'develop'))
        self.assertEqual(UPDATE.os.environ['WONDERDUCK_INTERNAL_RELEASE_REPO'],
                         'http://192.168.35.236:3000/wonderduck/wonderduck.git')

    def test_offline_uploaded_prerelease_requires_intranet_configuration(self):
        (self.root / '.git').mkdir()
        job_id = 'b' * 16
        upload = self.root / ('.software-update-offline-' + job_id)
        upload.mkdir()
        args = ['update.py', '--offline', str(upload / 'source.tar'), str(upload / 'build.tar'),
                '--version', '0.1.7-dev.1.1', '--expected-sha256', 'a' * 64, '--job-id', job_id]
        with patch.object(sys, 'argv', args), patch.object(UPDATE, 'install') as install, \
                patch.object(UPDATE, 'finish_offline_upload'), redirect_stderr(io.StringIO()) as output:
            self.assertEqual(UPDATE.main(), 1)
            self.assertIn('启用内网测试更新', output.getvalue())
            install.assert_not_called()

    def test_intranet_selects_latest_complete_published_development_release(self):
        assets = [{'name': name} for name in ('manifest.json', 'manifest.json.sig', 'aarch64.tar.gz')]
        releases = [
            {'tag_name': 'v0.1.7-dev.1.3', 'body': 'Newest', 'prerelease': True, 'assets': assets},
            {'tag_name': 'v0.1.7-dev.1.10', 'body': 'Draft', 'draft': True, 'prerelease': True, 'assets': assets},
            {'tag_name': 'v0.1.7-dev.1.4', 'body': 'Missing assets', 'prerelease': True, 'assets': assets[:2]},
            {'tag_name': 'v0.1.7-dev.1.2', 'body': 'Older', 'prerelease': True, 'assets': assets},
            {'tag_name': 'v0.1.8', 'prerelease': False, 'assets': assets},
        ]
        source = ('Internal', 'http://host/team/wonderduck.git', 'http://host/api/releases/latest',
                  'http://host/team/wonderduck/releases/download')
        with patch.object(UPDATE, 'read_url', return_value=json.dumps(releases).encode()):
            self.assertEqual(UPDATE.latest_development_for_browser(source), ('0.1.7-dev.1.3', 'Newest'))
            self.assertEqual(UPDATE.latest_release(source, 'develop'), '0.1.7-dev.1.3')

    def boot(self):
        return UPDATE.recover_at_start()

    def software_backup(self):
        marker = self.root / self.runtime.MARKER
        marker.write_bytes(b'installed release')
        record = UPDATE.checkpoint_record(self.stage, '0.1.5', self.checkpoint, 'update', 'starting', 'zh')
        record['archive_sha256'] = self.runtime.digest_file(self.stage / 'previous.tar')
        record['installed_marker_sha256'] = self.runtime.digest_file(marker)
        UPDATE.write_backup(record)
        return self.stage.name

    def mock_install(self, stack):
        for name in ('check_worktrees', 'prepare_recovery_helper', 'ensure_recovery_hook', 'install_command'):
            stack.enter_context(patch.object(UPDATE, name))
        stack.enter_context(patch.object(UPDATE, 'command', return_value=SimpleNamespace(stdout=b'source')))
        stack.enter_context(patch.object(UPDATE, 'installation_lease', return_value=nullcontext()))
        stack.enter_context(patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]))

        def create_checkpoint(runtime, archive):
            archive.write_bytes(b'current software')
            return self.checkpoint

        stack.enter_context(patch.object(UPDATE, 'create_checkpoint', side_effect=create_checkpoint))

    def test_successful_update_retains_only_the_latest_backup(self):
        self.software_backup()
        with ExitStack() as stack:
            self.mock_install(stack)
            stack.enter_context(patch.object(UPDATE, 'previous_version', return_value='0.1.6'))
            stack.enter_context(patch.object(UPDATE, 'wait_robot_ready'))
            stack.enter_context(patch.object(UPDATE, 'git_setting', side_effect=['3' * 40, '4' * 40]))

            def prepare(runtime, source, version, stage, report, text, digest):
                (stage / ('v' + version)).mkdir()
                return {'source_revision': '3' * 40, 'studio_revision': '4' * 40}

            stack.enter_context(patch.object(UPDATE, 'prepare_release', side_effect=prepare))
            result = UPDATE.install_release(self.runtime, UPDATE.SOURCES['1'], '0.1.7',
                                            UPDATE.TEXT['en'], 'main', True)
        self.assertEqual(result, 0)
        saved = UPDATE.read_backup()
        self.assertEqual(saved['version'], '0.1.6')
        stage = self.root / saved['stage']
        self.assertEqual(list(stage.iterdir()), [stage / 'previous.tar'])
        self.assertEqual((stage / 'previous.tar').read_bytes(), b'current software')
        self.assertFalse(self.stage.exists())
        self.assertFalse((self.root / UPDATE.RECOVERY_FILE).exists())

    def test_offline_update_keeps_the_previous_version_without_the_candidate_bundles(self):
        self.software_backup()
        (self.root / self.runtime.MARKER).write_text('{"version":"0.1.6","install_status":"installed"}')
        device = self.root / 'device-version.json'
        device.write_text('{"hardware_version":"1.0.0","image_version":"1.0.0"}')
        self.runtime.DEVICE_VERSION = device
        self.runtime.version = lambda value: tuple(map(int, value.split('.')))
        manifest = {'version': '0.1.7', 'sha256': 'a' * 64,
                    'source_revision': '3' * 40, 'studio_revision': '4' * 40,
                    'min_hardware_version': '1.0.0', 'min_image_version': '1.0.0'}
        packages = (self.root / 'source.tar', self.root / 'build.tar')

        def verify(runtime, supplied, stage):
            self.assertEqual(supplied, packages)
            for name in ('wonderduck.bundle', 'studio.bundle'):
                (stage / name).write_bytes(b'candidate source')
            (stage / 'v0.1.7').mkdir()
            return manifest

        def command(args, **kwargs):
            if args[:3] == ['git', 'bundle', 'list-heads']:
                revision = manifest['studio_revision'] if args[3].endswith('studio.bundle') else manifest['source_revision']
                return SimpleNamespace(stdout=(revision + ' HEAD').encode())
            return SimpleNamespace(stdout=b'source')

        with ExitStack() as stack:
            self.mock_install(stack)
            stack.enter_context(patch.object(UPDATE, 'command', side_effect=command))
            stack.enter_context(patch.object(UPDATE, 'verify_offline', side_effect=verify))
            stack.enter_context(patch.object(UPDATE, 'previous_version', return_value='0.1.6'))
            stack.enter_context(patch.object(UPDATE, 'wait_robot_ready'))
            stack.enter_context(patch.object(UPDATE, 'git_setting', side_effect=['3' * 40, '4' * 40]))
            install = stack.enter_context(patch.object(UPDATE, 'install_command'))
            result = UPDATE.install_release(self.runtime, None, '0.1.7', UPDATE.TEXT['en'], 'main', True,
                                            expected_sha256='a' * 64, offline=packages)
        self.assertEqual(result, 0)
        saved = UPDATE.read_backup()
        stage = self.root / saved['stage']
        self.assertEqual(list(stage.iterdir()), [stage / 'previous.tar'])
        self.assertIn('--offline-studio', install.call_args_list[0].args[0])
        self.assertIn('--offline', install.call_args_list[1].args[0])

    def test_interrupted_offline_update_retains_packages_until_recovery(self):
        owner = '.software-update-upload-' + 'a' * 64
        upload = self.root / ('.software-update-offline-' + 'b' * 16)
        upload.mkdir()
        (upload / 'owner').write_text(owner)
        (upload / 'source.tar').write_bytes(b'source')
        (upload / 'build.tar').write_bytes(b'build')
        (self.root / UPDATE.RECOVERY_FILE).write_text('{}')
        UPDATE.finish_offline_upload(upload, False)
        self.assertTrue((upload / 'source.tar').exists())
        (self.root / UPDATE.RECOVERY_FILE).unlink()
        UPDATE.finish_offline_upload(upload, False)
        self.assertEqual((self.root / owner / 'source.tar').read_bytes(), b'source')
        self.assertEqual((self.root / owner / 'build.tar').read_bytes(), b'build')

    def test_manual_rollback_uses_the_archive_and_consumes_it_after_success(self):
        backup_id = self.software_backup()
        with ExitStack() as stack:
            self.mock_install(stack)
            backup = UPDATE.rollback_backup(self.runtime, backup_id)
            stack.enter_context(patch.object(UPDATE, 'wait_robot_ready'))
            restore = stack.enter_context(patch.object(UPDATE, 'restore_checkpoint'))
            download = stack.enter_context(patch.object(UPDATE, 'prepare_release'))
            result = UPDATE.install_release(self.runtime, None, '0.1.5', UPDATE.TEXT['en'],
                                            'main', True, backup=backup)
        self.assertEqual(result, 0)
        restore.assert_called_once_with(self.runtime, backup[2], backup[3], True)
        download.assert_not_called()
        self.assertIsNone(UPDATE.read_backup())
        self.assertFalse(list(self.root.glob('.software-update-*/previous.tar')))

    def test_failed_manual_rollback_restores_current_software_and_keeps_backup(self):
        backup_id = self.software_backup()
        with ExitStack() as stack:
            self.mock_install(stack)
            backup = UPDATE.rollback_backup(self.runtime, backup_id)
            stack.enter_context(patch.object(UPDATE, 'wait_robot_ready', side_effect=[ValueError('unhealthy'), None]))
            restore = stack.enter_context(patch.object(UPDATE, 'restore_checkpoint'))
            result = UPDATE.install_release(self.runtime, None, '0.1.5', UPDATE.TEXT['en'],
                                            'main', True, backup=backup)
        self.assertEqual(result, 1)
        self.assertEqual(restore.call_args_list[0].args[1], backup[2])
        self.assertNotEqual(restore.call_args_list[1].args[1], backup[2])
        self.assertEqual(UPDATE.read_backup()['stage'], backup_id)
        self.assertTrue(backup[2].is_file())
        status = json.loads((self.root / UPDATE.STATUS_FILE).read_text())
        self.assertEqual((status['phase'], status['rollback']), ('failed', 'done'))

    def test_rollback_rejects_wrong_snapshot_or_changed_archive(self):
        backup_id = self.software_backup()
        with patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]):
            with self.assertRaisesRegex(ValueError, '备份已变化'):
                UPDATE.rollback_backup(self.runtime, '.software-update-other')
            (self.stage / 'previous.tar').write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError, '备份校验失败'):
                UPDATE.rollback_backup(self.runtime, backup_id)

    def test_interrupted_backup_publication_restores_the_previous_backup(self):
        self.software_backup()
        previous_backup = UPDATE.read_backup()
        stage = self.root / '.software-update-next'
        stage.mkdir()
        (stage / 'previous.tar').touch()
        UPDATE.record_recovery(stage, '0.1.6', self.checkpoint, 'update', phase='starting',
                               previous_backup=previous_backup)
        UPDATE.write_backup({**previous_backup, 'stage': stage.name})
        with patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]), \
                patch.object(UPDATE, 'restore_checkpoint'):
            self.boot()
        self.assertEqual(UPDATE.read_backup(), previous_backup)
        self.assertTrue(self.stage.is_dir())
        self.assertFalse(stage.exists())

    def test_boot_restores_interrupted_install_and_clears_journal(self):
        UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update', phase='applying')
        with patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]), \
                patch.object(UPDATE, 'restore_checkpoint') as restore:
            self.boot()
        restore.assert_called_once_with(self.runtime, self.stage / 'previous.tar', self.checkpoint, True, boot=True)
        self.assertFalse((self.root / UPDATE.RECOVERY_FILE).exists())
        self.assertFalse(self.stage.exists())
        status = json.loads((self.root / UPDATE.STATUS_FILE).read_text())
        self.assertEqual((status['phase'], status['rollback']), ('failed', 'done'))

    def test_failed_recovery_keeps_the_checkpoint_for_retry(self):
        UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update', phase='starting')
        with patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]), \
                patch.object(UPDATE, 'restore_checkpoint', side_effect=OSError('restore failed')):
            with self.assertRaises(OSError):
                self.boot()
        self.assertTrue((self.root / UPDATE.RECOVERY_FILE).exists())
        self.assertTrue((self.stage / 'previous.tar').is_file())
        status = json.loads((self.root / UPDATE.STATUS_FILE).read_text())
        self.assertEqual(status['rollback'], 'failed')

    def test_boot_recovery_preserves_the_real_error_and_retries_when_progress_is_full(self):
        candidate = self.stage / 'v0.1.6'
        candidate.mkdir()
        (candidate / 'aarch64.tar.gz').write_bytes(b'candidate')
        UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update', phase='applying')
        with self.progress_disk_full(), self.assertLogs(UPDATE.__name__, 'WARNING'), \
                patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]), \
                patch.object(UPDATE, 'restore_checkpoint', side_effect=[OSError('restore failed'), None]) as restore:
            with self.assertRaisesRegex(OSError, 'restore failed'):
                self.boot()
            self.assertTrue((self.root / UPDATE.RECOVERY_FILE).is_file())
            self.assertTrue((self.stage / 'previous.tar').is_file())
            self.assertFalse(candidate.exists())
            self.boot()
        self.assertEqual(restore.call_count, 2)
        self.assertFalse((self.root / UPDATE.RECOVERY_FILE).exists())
        self.assertFalse(self.stage.exists())

    def test_online_update_rolls_back_when_progress_is_full(self):
        backup_id = self.software_backup()
        version = '0.1.7'

        def prepare(runtime, source, version, stage, report, text, digest):
            candidate = stage / ('v' + version)
            candidate.mkdir()
            (candidate / 'aarch64.tar.gz').write_bytes(b'candidate')
            return {'source_revision': '3' * 40, 'studio_revision': '4' * 40}

        def restore(runtime, archive, checkpoint, restore_runtime):
            self.assertTrue(restore_runtime)
            self.assertEqual(archive.read_bytes(), b'current software')
            self.assertFalse((archive.parent / ('v' + version)).exists())

        with ExitStack() as stack:
            self.mock_install(stack)
            stack.enter_context(self.progress_disk_full())
            stack.enter_context(self.assertLogs(UPDATE.__name__, 'WARNING'))
            stack.enter_context(patch.object(UPDATE, 'prepare_release', side_effect=prepare))
            stack.enter_context(patch.object(UPDATE, 'previous_version', return_value='0.1.6'))
            stack.enter_context(patch.object(UPDATE, 'git_setting', side_effect=['3' * 40, '4' * 40]))
            restored = stack.enter_context(patch.object(UPDATE, 'restore_checkpoint', side_effect=restore))
            ready = stack.enter_context(patch.object(UPDATE, 'wait_robot_ready',
                                                       side_effect=[ValueError('unhealthy'), None]))
            with redirect_stderr(io.StringIO()) as terminal:
                result = UPDATE.install_release(self.runtime, UPDATE.SOURCES['1'], version,
                                                UPDATE.TEXT['en'], 'main', True)
        self.assertEqual(result, 1)
        restored.assert_called_once()
        self.assertEqual(ready.call_count, 2)
        self.assertIn('unhealthy', terminal.getvalue())
        self.assertIn(UPDATE.TEXT['en']['restored'], terminal.getvalue())
        self.assertEqual(UPDATE.read_backup()['stage'], backup_id)
        self.assertFalse((self.root / UPDATE.RECOVERY_FILE).exists())

    def test_live_install_only_allows_start_after_runtime_is_ready(self):
        with (self.root / UPDATE.UPDATE_LOCK).open('w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update', phase='applying')
            with self.assertRaises(RuntimeError):
                self.boot()
            UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update', phase='starting')
            self.boot()
        self.assertTrue((self.root / UPDATE.RECOVERY_FILE).exists())

    def test_restarts_do_not_proceed_if_rest_was_invalidated(self):
        lease = Mock()
        mock_studio = SimpleNamespace(MaintenanceLease=Mock(return_value=lease))
        mock_rest = SimpleNamespace(ensure_rest=Mock(), rest_status=Mock(return_value=('idle', True)))
        with patch.dict(sys.modules, {'app.robot.studio': mock_studio, 'app.robot.workspace_rest': mock_rest}), \
                patch.object(UPDATE, 'command', return_value=SimpleNamespace(stdout=b'active')):
            with self.assertRaises(RuntimeError):
                with UPDATE.installation_lease(self.runtime, '/unused'):
                    self.fail('robotd must stay running if rest is not confirmed')
        lease.request.assert_called_once_with('acquire')
        lease.close.assert_called_once()

    def test_installation_holds_the_robot_lease_during_stop(self):
        lease = Mock()
        mock_studio = SimpleNamespace(MaintenanceLease=Mock(return_value=lease))
        mock_rest = SimpleNamespace(ensure_rest=Mock(), rest_status=Mock(return_value=('rested', False)))
        with patch.dict(sys.modules, {'app.robot.studio': mock_studio, 'app.robot.workspace_rest': mock_rest}), \
                patch.object(UPDATE, 'command', return_value=SimpleNamespace(stdout=b'active')):
            with UPDATE.installation_lease(self.runtime, '/unused'):
                lease.request.assert_called_once_with('acquire')
                lease.close.assert_not_called()
        lease.close.assert_called_once()

    def test_failed_candidate_with_stale_socket_uses_offline_lock(self):
        stale_socket = self.root / 'robotd.sock'
        stale_socket.touch()
        with patch.object(UPDATE, 'command', return_value=SimpleNamespace(stdout=b'failed')):
            with UPDATE.installation_lease(self.runtime, stale_socket):
                self.runtime.ensure_robot_lock.assert_called_once()
                self.runtime.check_processes.assert_called_once()

    def test_studio_health_rejects_a_missing_page_bundle(self):
        with patch.object(UPDATE, 'read_url', side_effect=[b'{"studio": true}', b'<html></html>']):
            with self.assertRaisesRegex(ValueError, 'Studio 页面'):
                UPDATE.check_studio(8090)

    def test_legacy_installer_diagnostics_follow_the_update_language(self):
        original = '运行包操作失败：发布清单签名校验失败'
        error = subprocess.CalledProcessError(1, ['runtime_release.py'], stderr=original.encode())
        for language, message in (
            ('zh', original),
            ('en', 'Runtime bundle operation failed: Release manifest signature verification failed'),
        ):
            with self.subTest(language=language):
                with redirect_stderr(io.StringIO()) as terminal, \
                        patch.object(UPDATE, 'check_worktrees'), patch.object(UPDATE, 'command'), \
                        patch.object(UPDATE, 'prepare_release', side_effect=error):
                    result = UPDATE.install_release(self.runtime, UPDATE.SOURCES['1'], '0.1.6',
                                                    UPDATE.TEXT[language], 'main', unattended=True)
                self.assertEqual(result, 1)
                self.assertIn(message, terminal.getvalue())
                job = json.loads((self.root / UPDATE.STATUS_FILE).read_text())
                self.assertEqual(job['error'], message)

    def test_legacy_installer_progress_and_completion_in_english(self):
        text = UPDATE.TEXT['en']
        with redirect_stdout(io.StringIO()) as terminal:
            progress = UPDATE.DownloadProgressOutput(sys.stdout, text)
            progress.write('下载进度： 50% (1.0/2.0 MiB)\n')
            child = '运行包 0.1.6 安装完成；请按现有方式启动机器人。\n'.encode()
            with patch.object(UPDATE, 'command', return_value=SimpleNamespace(stdout=child)):
                UPDATE.install_command(['runtime_release.py'], text)
        self.assertEqual(terminal.getvalue().splitlines(), [
            'Download progress:  50% (1.0/2.0 MiB)',
            'Runtime bundle 0.1.6 installed. Start the robot service when ready.',
        ])

    def test_boot_recovery_keeps_the_selected_language(self):
        UPDATE.record_recovery(self.stage, '0.1.6', self.checkpoint, 'update',
                               phase='applying', language='en')
        with patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'checkpoint_paths', return_value=[self.binary]), \
                patch.object(UPDATE, 'restore_checkpoint',
                             side_effect=ValueError('无法读取更新前的源码版本：/device')):
            with self.assertRaises(ValueError):
                self.boot()
        job = json.loads((self.root / UPDATE.STATUS_FILE).read_text())
        self.assertEqual(job['error'], 'The software update was interrupted before completion.')
        self.assertEqual(job['rollback_error'], 'Could not read the source revision before the update: /device')

    def test_prepare_release_supports_the_installer_in_the_original_image(self):
        def download(url, destination, limit, expected_size=None):
            destination.write_bytes(b'archive')

        device = self.root / 'device-version.json'
        device.write_text('{"hardware_version": "1.0.0", "image_version": "1.0.0"}')
        manifest = {
            'min_hardware_version': '1.0.0', 'min_image_version': '1.0.0',
            'archive': 'aarch64.tar.gz', 'size': 7, 'sha256': 'checksum',
        }
        runtime = SimpleNamespace(PUBLIC_KEY='public.key', DEVICE_VERSION=device,
                                  verify_signature=Mock(), validate_manifest=Mock(),
                                  version=lambda value: tuple(map(int, value.split('.'))),
                                  download=download, digest_file=Mock(return_value='checksum'))
        report = Mock()
        with patch.object(UPDATE, 'read_url', side_effect=[json.dumps(manifest).encode(), b'signature']):
            actual = UPDATE.prepare_release(runtime, UPDATE.SOURCES['1'], '0.1.6', self.stage,
                                            report, UPDATE.TEXT['en'])
        self.assertEqual(actual, manifest)
        finished = report.call_args_list[1].kwargs
        self.assertEqual(finished['progress'], 100)
        self.assertEqual(finished['source'], 'github')
        self.assertEqual(finished['received_bytes'], finished['total_bytes'])

    def test_update_status_keeps_timing_and_activity_across_reports(self):
        with patch.object(UPDATE.time, 'monotonic', side_effect=(5, 10, 12, 20)):
            UPDATE.report_status('0.1.6', 'prepare', reset=True, job_id='first', activity='preflight')
            UPDATE.report_status('0.1.6', 'download', job_id='first', activity='download')
            UPDATE.report_status('0.1.6', 'download', job_id='first', progress=50)
            path = self.root / UPDATE.STATUS_FILE
            status = json.loads(path.read_text())
            self.assertEqual(status['activities'], ['preflight', 'download'])
            self.assertEqual(status['started_monotonic'], 5)
            self.assertEqual(status['phase_started_monotonic'], 10)
            self.assertEqual(status['updated_monotonic'], 12)
            UPDATE.report_status('0.1.6', 'prepare', job_id='second', activity='manifest')
            status = json.loads(path.read_text())
            self.assertEqual(status['started_monotonic'], 20)
            self.assertEqual(status['activities'], ['manifest'])

    def test_archive_retries_truncated_transfers(self):
        runtime = UPDATE.load_installer(SCRIPT.with_name('runtime_release.py'))

        class Response(io.BytesIO):
            def __init__(self, body, status, content_range=None):
                super().__init__(body)
                self.status = status
                self.headers = {'Content-Range': content_range}

        for name, second, success in (
            ('resume', Response(b'def', 206, 'bytes 3-5/6'), True),
            ('restart', Response(b'abcdef', 200), True),
            ('wrong offset', Response(b'def', 206, 'bytes 2-4/6'), False),
        ):
            with self.subTest(name=name):
                output = self.stage / name
                retry = Mock()
                with patch.object(runtime, 'urlopen', side_effect=[Response(b'abc', 200), second]) as request, \
                        patch.object(runtime.time, 'sleep'), redirect_stdout(io.StringIO()):
                    if success:
                        runtime.download('https://example.com/release', output, 6, 6, progress=True,
                                         retry_callback=retry)
                        self.assertEqual(output.read_bytes(), b'abcdef')
                    else:
                        with self.assertRaisesRegex(ValueError, '续传响应与发布清单不一致'):
                            runtime.download('https://example.com/release', output, 6, 6,
                                             retry_callback=retry)
                retry.assert_called_once_with(3, 6, 2)
                self.assertEqual(request.call_args.args[0].get_header('Range'), 'bytes=3-')

    def test_web_check_returns_notes_for_the_verified_release(self):
        (self.root / '.git').mkdir()
        digest = 'a' * 64
        notes = '## 更新内容\n- 修复运动控制。'
        assets = [{'name': name} for name in ('manifest.json', 'manifest.json.sig', 'aarch64.tar.gz')]
        releases = [
            {'tag_name': 'v0.1.11', 'body': 'Unpublished', 'assets': assets, 'draft': True},
            {'tag_name': 'v0.1.9', 'body': 'Older', 'assets': assets},
            {'tag_name': 'v0.1.10', 'body': notes, 'assets': assets},
        ]
        self.runtime.PUBLIC_KEY = 'release.pub'
        self.runtime.verify_signature = Mock()
        self.runtime.validate_manifest = Mock()
        with patch.object(sys, 'argv', ['update.py', '--source', 'gitee', '--check']), \
                patch.object(UPDATE, 'load_installer', return_value=self.runtime), \
                patch.object(UPDATE, 'read_url', side_effect=[json.dumps(releases).encode(),
                             json.dumps({'sha256': digest}).encode(), b'signature']), \
                redirect_stdout(io.StringIO()) as output:
            self.assertEqual(UPDATE.main(), 0)
        self.runtime.verify_signature.assert_called_once()
        self.runtime.validate_manifest.assert_called_once_with({'sha256': digest}, 'v0.1.10', 'RK3566')
        self.assertEqual(json.loads(output.getvalue()),
                         {'version': '0.1.10', 'sha256': digest, 'release_notes': notes})

    def test_changed_confirmed_build_is_rejected_before_downloading(self):
        report = Mock()
        with patch.object(UPDATE, 'fetch_signed_manifest', return_value={'sha256': 'b' * 64}):
            with self.assertRaisesRegex(ValueError, '发布构建已变化'):
                UPDATE.prepare_release(self.runtime, UPDATE.SOURCES['2'], '0.1.5', self.stage,
                                       report, UPDATE.TEXT['zh'], expected_sha256='a' * 64)
        report.assert_not_called()

    def test_all_release_entries_reject_an_unsupported_board_before_work(self):
        (self.root / '.git').mkdir()
        runtime = UPDATE.load_installer(SCRIPT.with_name('runtime_release.py'))
        args = SimpleNamespace(version='0.1.6', repo=self.root)
        boards = ((b'rockchip,rk3566-other\0', 'aarch64', '设备树'),
                  (b'rockchip,rk3566\0', 'armv7l', 'ARM64'), (None, 'aarch64', '设备树'))
        for identity, machine, message in boards:
            with self.subTest(identity=identity, machine=machine):
                self.system.machine = machine
                if identity is None:
                    self.compatible.unlink()
                else:
                    self.compatible.write_bytes(identity)
                with patch.object(UPDATE, 'DEVICE_VERSION', self.root / 'missing-device-version.json'), \
                        patch.object(runtime, 'DEVICE_VERSION', self.root / 'missing-device-version.json'), \
                        patch.object(UPDATE, 'read_url') as request, patch.object(UPDATE, 'command') as command, \
                        patch.object(UPDATE, 'install') as install, patch('builtins.input', side_effect=AssertionError):
                    for options in ([], ['--check'], ['--preflight'], ['--version', args.version]):
                        with patch.object(sys, 'argv', ['update.py', '--source', 'gitee', *options]), \
                                redirect_stderr(io.StringIO()) as terminal:
                            self.assertEqual(UPDATE.main(), 1)
                        self.assertIn(message, terminal.getvalue())
                    with self.assertRaisesRegex(ValueError, message):
                        UPDATE.prepare_release(self.runtime, UPDATE.SOURCES['2'], args.version,
                                               self.stage, Mock(), UPDATE.TEXT['zh'])
                    request.assert_not_called()
                    command.assert_not_called()
                    install.assert_not_called()
                with patch.object(runtime, 'DEVICE_VERSION', self.root / 'missing-device-version.json'), \
                        patch.object(runtime, 'DEVICE_COMPATIBLE', self.compatible), \
                        patch.object(runtime, 'ensure_robot_lock') as lock:
                    with self.assertRaisesRegex(ValueError, message):
                        runtime.install(args)
                    lock.assert_not_called()
        self.assertFalse((self.stage / ('v' + args.version)).exists())

    def test_release_board_checks_reject_a_conflicting_device_profile(self):
        device = self.root / 'device-version.json'
        device.write_text(json.dumps({'device_profile': 'WD-UNOQ-4G-32G'}))
        self.compatible.write_bytes(b'rockchip,rk3566\0')
        with patch.object(UPDATE, 'DEVICE_VERSION', device):
            with self.assertRaisesRegex(ValueError, '设备配置码与设备树板型不一致'):
                UPDATE.require_release_board()

        runtime = UPDATE.load_installer(SCRIPT.with_name('runtime_release.py'))
        with patch.object(runtime, 'DEVICE_VERSION', device), \
                patch.object(runtime, 'DEVICE_COMPATIBLE', self.compatible), \
                patch.object(runtime, 'ensure_robot_lock') as lock:
            with self.assertRaisesRegex(ValueError, '设备配置码与设备树板型不一致'):
                runtime.install(SimpleNamespace(version='0.1.6', repo=self.root))
            lock.assert_not_called()

    def test_unoq_device_code_selects_unoq_release_assets(self):
        device = self.root / 'device-version.json'
        device.write_text(json.dumps({'device_profile': 'WD-UNOQ-4G-32G'}))
        compatible = self.root / 'compatible'
        compatible.write_bytes(b'arduino,imola\0qcom,qrb2210\0')
        source = ('Gitee', 'repository', 'api', 'https://release.example/releases')
        payloads = [json.dumps({'tag': 'v0.1.6', 'version': '0.1.6', 'architecture': 'aarch64',
                                'platform': 'UNOQ', 'archive': 'aarch64-unoq.tar.gz'}).encode(), b'signature']
        with patch.object(UPDATE, 'DEVICE_VERSION', device), \
                patch.object(UPDATE, 'DEVICE_COMPATIBLE', compatible), \
                patch.object(UPDATE, 'read_url', side_effect=payloads) as read:
            UPDATE.check_release(source, '0.1.6')
        self.assertTrue(read.call_args_list[0].args[0].endswith('/manifest-unoq.json'))
        self.assertTrue(read.call_args_list[1].args[0].endswith('/manifest-unoq.json.sig'))

    def test_device_platform_requires_code_and_device_tree_to_agree(self):
        device = self.root / 'device-version.json'
        compatible = self.root / 'compatible'
        device.write_text(json.dumps({'device_profile': 'WD-RK3566-1G-SD32G'}))
        compatible.write_bytes(b'rockchip,rk3566\0')
        self.assertEqual(UPDATE.device_platform(device, compatible), 'RK3566')
        compatible.write_bytes(b'arduino,imola\0qcom,qrb2210\0')
        with self.assertRaisesRegex(ValueError, '设备配置码与设备树板型不一致'):
            UPDATE.device_platform(device, compatible)
        device.write_text(json.dumps({'device_profile': 'WD-UNKNOWN-1G-SD32G'}))
        with self.assertRaisesRegex(ValueError, '设备配置码无效'):
            UPDATE.device_platform(device, compatible)

    def test_direct_installer_accepts_rk3566_and_checks_the_install_directory(self):
        runtime = UPDATE.load_installer(SCRIPT.with_name('runtime_release.py'))
        with patch.object(runtime, 'DEVICE_COMPATIBLE', self.compatible), self.assertRaisesRegex(ValueError, '安装目录'):
            runtime.install(SimpleNamespace(version='0.1.6', repo=self.root))

    def test_local_backup_recovery_remains_available_without_a_device_tree(self):
        self.compatible.unlink()
        (self.root / '.git').mkdir()
        with patch.object(sys, 'argv', ['update.py', '--recover-at-start']):
            self.assertEqual(UPDATE.main(), 0)
        with patch.object(sys, 'argv', ['update.py', '--rollback', self.stage.name]), \
                patch.object(UPDATE, 'install', return_value=0) as install:
            self.assertEqual(UPDATE.main(), 0)
        self.assertEqual(install.call_args.kwargs['backup_id'], self.stage.name)


if __name__ == '__main__':
    unittest.main()
