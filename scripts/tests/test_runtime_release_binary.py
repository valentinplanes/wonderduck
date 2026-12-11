import importlib.util
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch


SPEC = importlib.util.spec_from_file_location(
    'runtime_release', Path(__file__).resolve().parents[1] / 'runtime_release.py'
)
runtime = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runtime)


def arm64_elf_with_revision(revision):
    header = bytearray(20)
    header[:4] = b'\x7fELF'
    header[4] = 2
    header[5] = 1
    header[18:20] = (183).to_bytes(2, 'little')
    return bytes(header) + revision.encode('ascii')


class RuntimeReleaseBinaryTests(unittest.TestCase):
    def test_current_source_binary_is_accepted(self):
        revision = 'a' * 40
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / 'mediad'
            binary.write_bytes(arm64_elf_with_revision(revision))
            binary.chmod(0o755)

            runtime.require_release_binary(binary, revision)

    def test_stale_source_binary_is_rejected(self):
        current_revision = 'b' * 40
        old_revision = 'a' * 40
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / 'mediad'
            binary.write_bytes(arm64_elf_with_revision(old_revision))
            binary.chmod(0o755)

            with self.assertRaisesRegex(ValueError, '未嵌入当前源码版本'):
                runtime.require_release_binary(binary, current_revision)

    def test_release_package_rejects_stale_mediad(self):
        current_revision = 'b' * 40
        old_revision = 'a' * 40
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            binaries = root / 'binaries'
            binaries.mkdir()
            for name in ('robotd', 'padd', 'robotctl', 'webpadd', 'tofd'):
                binary = binaries / name
                binary.write_bytes(arm64_elf_with_revision(current_revision))
                binary.chmod(0o755)
            (binaries / 'mediad').write_bytes(arm64_elf_with_revision(old_revision))
            (binaries / 'mediad').chmod(0o755)
            signing_key = root / 'private.pem'
            signing_key.write_bytes(b'test key')
            args = SimpleNamespace(
                version='0.1.8',
                min_hardware='1.0.0',
                min_image='1.0.0',
                platform='RK3566',
                repo=root,
                binaries=binaries,
                web_build=root / 'web',
                runtime_assets=root / 'assets',
                signing_key=signing_key,
                output=root / 'output',
            )

            with patch.object(runtime, 'development_release', return_value=False), \
                    patch.object(runtime, 'version'), \
                    patch.object(runtime, 'assets_for', return_value={'archive': 'runtime.tar.gz'}), \
                    patch.object(runtime, 'revisions', return_value=(current_revision, 'c' * 40)), \
                    patch.object(runtime, 'require_release_branch'):
                with self.assertRaisesRegex(ValueError, '未嵌入当前源码版本'):
                    runtime.package(args)

    def test_device_cli_is_part_of_both_runtime_packages(self):
        for platform in ('RK3566', 'UNOQ'):
            self.assertIn(runtime.ROBOTCTL, runtime.components_for(platform))
            self.assertIn(runtime.ROBOTCTL, runtime.package_components_for(platform))
        self.assertIn(runtime.OBJECT_GPU_RUNNER, runtime.components_for('UNOQ'))

    def test_tofd_is_required_and_version_checked_on_both_platforms(self):
        for platform in ('RK3566', 'UNOQ'):
            self.assertIn(runtime.TOFD, runtime.components_for(platform))
            self.assertIn(runtime.TOFD, runtime.package_components_for(platform))
            self.assertIn(runtime.TOFD, runtime.binary_components_for(platform))
            self.assertIn('tofd', runtime.binary_names_for(platform))
        self.assertEqual(runtime.TOFD_SOURCE, runtime.Path('tof/systemd/tofd.service'))
        self.assertEqual(runtime.TOFD_UNOQ_SOURCE, runtime.Path('tof/systemd/tofd-unoq.service'))
        self.assertEqual(runtime.TOFD_SYSUSERS_SOURCE, runtime.Path('tof/systemd/sysusers.d/tofd.conf'))
        service = (runtime.ROOT / runtime.TOFD_SOURCE).read_text(encoding='utf-8')
        unoq_service = (runtime.ROOT / runtime.TOFD_UNOQ_SOURCE).read_text(encoding='utf-8')
        sysusers = (runtime.ROOT / runtime.TOFD_SYSUSERS_SOURCE).read_text(encoding='utf-8')
        self.assertIn('Group=tofd', service)
        self.assertIn('Group=arduino', unoq_service)
        self.assertIn('SupplementaryGroups=i2c', unoq_service)
        self.assertIn('Environment=TOFD_SOCKET_GROUP=arduino', unoq_service)
        for unit in (service, unoq_service):
            self.assertIn('ExecStart=/run/tofd/tofd', unit)
            self.assertIn('BindReadOnlyPaths=/home/wonderduck/wonderduck/target/release/tofd:/run/tofd/tofd', unit)
            self.assertIn('PartOf=robotd.service', unit)
            self.assertIn('After=robotd.service', unit)
            self.assertIn('WantedBy=robotd.service', unit)
        self.assertIn('g i2c -', sysusers)
        self.assertIn('g tofd -', sysusers)
        self.assertIn('u tofd -', sysusers)

    def test_install_components_are_allowed_by_each_platform_archive(self):
        for platform in ('RK3566', 'UNOQ'):
            components = (*runtime.components_for(platform), *runtime.binary_components_for(platform))
            for component in components:
                with self.subTest(platform=platform, component=component):
                    self.assertTrue(runtime.allowed_path('payload/' + component, platform))

    def test_fan_service_is_packaged_for_both_platforms(self):
        self.assertEqual(runtime.FAN_SERVICE_SOURCE,
                         runtime.Path('deploy/fan/wonderduck-fan-rk3566.service'))
        self.assertEqual(runtime.FAN_SERVICE_UNOQ_SOURCE,
                         runtime.Path('deploy/fan/wonderduck-fan-unoq.service'))
        for source in (runtime.FAN_SERVICE_SOURCE, runtime.FAN_SERVICE_UNOQ_SOURCE):
            unit = (runtime.ROOT / source).read_text(encoding='utf-8')
            self.assertIn('scripts/fan_control.py --config /etc/robot/fan-control.json', unit)
            self.assertIn('ConditionPathExists=/etc/robot/fan-control.json', unit)

    def test_rk3566_fan_service_requires_matching_hardware_and_configuration(self):
        result = SimpleNamespace(returncode=0, stderr=b'')
        with tempfile.TemporaryDirectory() as folder:
            version_file = Path(folder) / 'device-version.json'
            with patch.object(runtime, 'privileged_prefix', return_value=[]), \
                    patch.object(runtime, 'DEVICE_VERSION', version_file), \
                    patch.object(runtime, 'FAN_CONTROL_CONFIG', runtime.ROOT / 'deploy/fan/rk3566-exp-v1.1.json'), \
                    patch.object(runtime.subprocess, 'run', return_value=result) as run:
                version_file.write_text(json.dumps({'hardware_version': '1.0.0'}))
                runtime.sync_fan_service('RK3566')
                self.assertEqual([call.args[0] for call in run.call_args_list],
                                 [['systemctl', 'disable', '--now', 'wonderduck-fan.service']])
                run.reset_mock()
                version_file.write_text(json.dumps({'hardware_version': '1.2.1'}))
                runtime.sync_fan_service('RK3566')
                self.assertEqual([call.args[0] for call in run.call_args_list], [
                    ['systemctl', 'enable', 'wonderduck-fan.service'],
                    ['systemctl', 'restart', 'wonderduck-fan.service'],
                ])

    def test_servo_guard_and_joycon_units_are_installed_without_running_apt(self):
        for source in (runtime.SERVO_GUARD_SOURCE, runtime.JOYCON_SETUP_SOURCE, runtime.JOYCON_WATCHDOG_SOURCE):
            self.assertTrue((runtime.ROOT / source).is_file(), source)
        result = SimpleNamespace(returncode=0, stderr=b'')
        with patch.object(runtime, 'privileged_prefix', return_value=[]), \
                patch.object(runtime.subprocess, 'run', return_value=result) as run:
            runtime.sync_robot_extras()
        self.assertEqual([call.args[0] for call in run.call_args_list], [
            ['systemctl', 'enable', 'wonderduck-servo-guard.service'],
            ['systemctl', 'restart', 'wonderduck-servo-guard.service'],
            ['systemctl', 'enable', 'wonderduck-joycon-setup.service'],
            ['systemctl', 'try-restart', 'wonderduck-joycon-watchdog.service'],
        ])
        source = (runtime.ROOT / 'scripts/runtime_release.py').read_text(encoding='utf-8')
        self.assertNotIn('apt-get', source)
        for target in (runtime.SERVO_GUARD_TARGET, runtime.JOYCON_SETUP_TARGET, runtime.JOYCON_WATCHDOG_TARGET):
            self.assertIn('"{}"'.format(target.name), source)  # write_system_file allowlist

    def test_tofd_account_is_provisioned_before_enabling_the_service(self):
        result = SimpleNamespace(returncode=0, stderr=b'')
        with patch.object(runtime, 'privileged_prefix', return_value=['sudo', '-n']), \
                patch.object(runtime.subprocess, 'run', return_value=result) as run:
            runtime.enable_tofd_service()

        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual(commands, [
            ['sudo', '-n', 'systemd-sysusers', str(runtime.TOFD_SYSUSERS_TARGET)],
            ['sudo', '-n', 'systemctl', 'enable', runtime.TOFD_TARGET.name],
        ])

    def test_tofd_enable_failure_fails_the_runtime_install(self):
        success = SimpleNamespace(returncode=0, stderr=b'')
        failure = SimpleNamespace(returncode=1, stderr=b'unit failed')
        with patch.object(runtime, 'privileged_prefix', return_value=[]), \
                patch.object(runtime.subprocess, 'run', side_effect=(success, failure)):
            with self.assertRaisesRegex(ValueError, 'ToF 服务启用失败：unit failed'):
                runtime.enable_tofd_service()

    def test_media_package_includes_each_encoder_and_platform_runtime_dependency(self):
        rk_files = set(runtime.media_runtime_files('RK3566'))
        unq_files = set(runtime.media_runtime_files('UNOQ'))

        self.assertIn(runtime.Path('lib/gstreamer-1.0/libgstx264.so'), rk_files)
        self.assertIn(runtime.Path('lib/libx264.so.164'), rk_files)
        self.assertIn(runtime.Path('lib/gstreamer-1.0/libgstrockchipmpp.so'), rk_files)
        self.assertIn(runtime.Path('lib/librockchip_mpp.so.1'), rk_files)
        self.assertIn(runtime.Path('lib/librga.so.2'), rk_files)
        self.assertIn(runtime.Path('lib/gstreamer-1.0/libgstx264.so'), unq_files)
        self.assertIn(runtime.Path('unoq-libcamera/lib/gstreamer-1.0/libgstlibcamera.so'), unq_files)
        self.assertNotIn(runtime.Path('lib/librga.so.2'), unq_files)

    def test_media_runtime_rejects_missing_encoder_dependency(self):
        with tempfile.TemporaryDirectory() as folder:
            media = Path(folder)
            for name in runtime.media_runtime_files('RK3566'):
                path = media / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.touch()
            scanner = media / runtime.RK3566_MEDIA_REQUIRED_FILES[0]
            scanner.chmod(0o755)
            launcher = media / 'run'
            launcher.touch()
            launcher.chmod(0o755)

            runtime.require_media_runtime(media, 'RK3566', include_launcher=True)

            (media / 'lib/librga.so.2').unlink()
            with self.assertRaisesRegex(ValueError, 'lib/librga.so.2'):
                runtime.require_media_runtime(media, 'RK3566', include_launcher=True)

    def test_unoq_runner_rejects_dynamic_ncnn_dependency(self):
        result = SimpleNamespace(returncode=0, stdout=' 0x1 (NEEDED) Shared library: [libncnn.so]\n')
        with patch.object(runtime.subprocess, 'run', return_value=result):
            with self.assertRaisesRegex(ValueError, '静态链接'):
                runtime.require_static_ncnn(Path('object-gpu-runner'))

    def test_unoq_runner_accepts_static_ncnn(self):
        result = SimpleNamespace(returncode=0, stdout=' 0x1 (NEEDED) Shared library: [libvulkan.so.1]\n')
        with patch.object(runtime.subprocess, 'run', return_value=result):
            runtime.require_static_ncnn(Path('object-gpu-runner'))


if __name__ == '__main__':
    unittest.main()
