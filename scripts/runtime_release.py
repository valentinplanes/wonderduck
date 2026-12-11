#!/usr/bin/env python3
"""Build and install signed ARM64 runtime bundles for the existing device image."""

import argparse
import contextlib
import fcntl
import hashlib
from http.client import HTTPException
from html.parser import HTMLParser
import json
import os
from pathlib import Path, PurePosixPath
import posixpath
import re
import shutil
import ssl
import stat
import subprocess
import sys
import tarfile
import tempfile
import time
from urllib.parse import quote, unquote, urlsplit
from urllib.error import HTTPError, URLError
from urllib.request import Request, url2pathname, urlopen

SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))
from device_profile import device_platform
from release_platforms import assets_for


ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BASE = 'https://github.com/Hiwonder/wonderduck/releases/download'
MAIN_URL = 'https://github.com/Hiwonder/wonderduck.git'
GITEE_BASE = 'https://gitee.com/hiwonder_official/wonderduck/releases/download'
GITEE_MAIN_URL = 'https://gitee.com/hiwonder_official/wonderduck.git'
PUBLIC_KEY = Path('deploy/system/runtime-release.pub')
DEVICE_VERSION = Path('/etc/robot/device-version.json')
DEVICE_COMPATIBLE = Path('/proc/device-tree/compatible')
ROBOT_LOCK = Path('/run/robotd.sock.lock')
SYSTEMD_ROOT = Path('/home/wonderduck/wonderduck')
MOUNT_INFO = Path('/proc/self/mountinfo')
SYSTEMD_SOURCE = Path('deploy/systemd/robotd.service.d/source.conf')
SYSTEMD_DROPIN = Path('/etc/systemd/system/robotd.service.d/source.conf')
PADD_SOURCE = Path('deploy/systemd/padd.service.d/source.conf')
PADD_DROPIN = Path('/etc/systemd/system/padd.service.d/source.conf')
WEBPADD_SOURCE = Path('deploy/systemd/webpadd.service.d/recording.conf')
WEBPADD_DROPIN = Path('/etc/systemd/system/webpadd.service.d/recording.conf')
TOFD_SOURCE = Path('tof/systemd/tofd.service')
TOFD_UNOQ_SOURCE = Path('tof/systemd/tofd-unoq.service')
TOFD_TARGET = Path('/etc/systemd/system/tofd.service')
TOFD_SYSUSERS_SOURCE = Path('tof/systemd/sysusers.d/tofd.conf')
TOFD_SYSUSERS_TARGET = Path('/etc/sysusers.d/tofd.conf')
FAN_SERVICE_SOURCE = Path('deploy/fan/wonderduck-fan-rk3566.service')
FAN_SERVICE_UNOQ_SOURCE = Path('deploy/fan/wonderduck-fan-unoq.service')
FAN_SERVICE_TARGET = Path('/etc/systemd/system/wonderduck-fan.service')
FAN_CONTROL_CONFIG = Path('/etc/robot/fan-control.json')
SERVO_GUARD_SOURCE = Path('deploy/servo-guard/wonderduck-servo-guard.service')
SERVO_GUARD_TARGET = Path('/etc/systemd/system/wonderduck-servo-guard.service')
JOYCON_SETUP_SOURCE = Path('deploy/joycon/wonderduck-joycon-setup.service')
JOYCON_SETUP_TARGET = Path('/etc/systemd/system/wonderduck-joycon-setup.service')
JOYCON_WATCHDOG_SOURCE = Path('deploy/joycon/wonderduck-joycon-watchdog.service')
JOYCON_WATCHDOG_TARGET = Path('/etc/systemd/system/wonderduck-joycon-watchdog.service')
PROMPT_SERVICE_SOURCE = Path('deploy/systemd/wonderduck-prompt-sounds.service')
PROMPT_SERVICE_TARGET = Path('/etc/systemd/system/wonderduck-prompt-sounds.service')
LOGIN_HELP_SOURCE = Path('deploy/system/10-help-text')
LOGIN_HELP_TARGET = Path('/etc/update-motd.d/10-help-text')
LOGIN_HEADER_SOURCE = Path('deploy/system/00-header')
LOGIN_HEADER_TARGET = Path('/etc/update-motd.d/00-header')
BLUETOOTH_TRUST_SOURCE = Path('scripts/bluetooth_auto_trust.py')
BLUETOOTH_TRUST_TARGET = Path('/usr/local/libexec/robot-bluetooth-auto-trust.py')
BLUETOOTH_SIXAXIS_SOURCE = Path('scripts/bluetooth_sixaxis.py')
BLUETOOTH_SIXAXIS_TARGET = Path('/usr/local/libexec/bluetooth_sixaxis.py')
USBMOUNT_GUARD_SOURCE = Path('deploy/system/usbmount-if-needed')
USBMOUNT_GUARD_TARGET = Path('/usr/local/libexec/usbmount-if-needed')
USBMOUNT_DROPIN_SOURCE = Path('deploy/systemd/usbmount@.service.d/skip-mounted.conf')
USBMOUNT_DROPIN_TARGET = Path('/etc/systemd/system/usbmount@.service.d/skip-mounted.conf')
CAMERA_SCRIPT = Path('scripts/run-web-camera.sh')
CAMERA_LAUNCHER = Path('target/release/camera-launch')
CAMERA_LINK_TARGET = '../../scripts/run-web-camera.sh'
UNOQ_CAMERA_SCRIPT = Path('deploy/unoq/camera-launch')
UNOQ_CAMERA_LINK_TARGET = '../../deploy/unoq/camera-launch'
MEDIA_RUN_SOURCE = Path('deploy/system/media-runtime-run')
ARCHIVE_NAME = 'aarch64.tar.gz'
MANIFEST_NAME = 'manifest.json'
SIGNATURE_NAME = 'manifest.json.sig'
MAX_ARCHIVE = 1024 * 1024 * 1024
ROBOTD = 'target/release/robotd'
PADD = 'target/release/padd'
ROBOTCTL = 'target/release/robotctl'
WEBPADD = 'target/release/webpadd'
TOFD = 'target/release/tofd'
STUDIO_WEB = 'extensions/wonderduck_studio/console/web/build'
REST_ACTION = 'extensions/wonderduck_studio/console/action-groups/rest.csv'
MEDIA_ROOT = 'media-runtime-candidate'
ONNX_RUNTIME = 'onnxruntime-linux-aarch64-1.28.0'
OBJECT_MODEL = 'models/object-detection.rknn'
RKNN_RUNTIME = 'models/librknnrt.so'
OBJECT_GPU_RUNNER = 'target/release/object-gpu-runner'
UNOQ_MODEL_PARAM = 'models/person-yolov6n-512.param'
UNOQ_MODEL_BIN = 'models/person-yolov6n-512.bin'
UNOQ_CAMERA_RUNTIME = 'media-runtime-candidate/unoq-libcamera'
SOUND_FILES = ('startup.wav', 'low_battery.wav') + tuple('duck%d.wav' % i for i in range(1, 17))
SOUND_COMPONENTS = tuple('target/prompt-sounds/' + name for name in SOUND_FILES)
MEDIA_COMPONENTS = tuple('media-runtime-candidate/' + name for name in
                         ('bin', 'lib', 'libexec', 'run'))
UNOQ_MEDIA_COMPONENTS = MEDIA_COMPONENTS + (UNOQ_CAMERA_RUNTIME,)
MEDIA_REQUIRED_FILES = tuple(Path('lib/gstreamer-1.0') / name for name in (
    'libgstapp.so', 'libgstcoreelements.so', 'libgstdtls.so', 'libgstnice.so',
    'libgstrtp.so', 'libgstrtpmanager.so', 'libgstrsrtp.so', 'libgstrswebrtc.so',
    'libgstsctp.so', 'libgstsrtp.so', 'libgstvideo4linux2.so',
    'libgstvideoconvertscale.so', 'libgstvideofilter.so', 'libgstvideoparsersbad.so',
    'libgstvideorate.so', 'libgstvideotestsrc.so', 'libgstwebrtc.so',
    'libgsttypefindfunctions.so', 'libgstudp.so', 'libgstx264.so',
))
MEDIA_REQUIRED_LIBRARIES = tuple(Path('lib') / name for name in (
    'libgstreamer-1.0.so.0', 'libgstbase-1.0.so.0', 'libgstvideo-1.0.so.0',
    'libgstapp-1.0.so.0', 'libgstwebrtc-1.0.so.0', 'libgstwebrtcnice-1.0.so.0',
    'libgstsdp-1.0.so.0', 'libgstrtp-1.0.so.0', 'libgstpbutils-1.0.so.0',
    'libx264.so.164',
    'libnice.so.10', 'libsrtp2.so.1',
))
RK3566_MEDIA_REQUIRED_FILES = (
    Path('libexec/gstreamer-1.0/gst-plugin-scanner'),
    Path('lib/gstreamer-1.0/libgstrockchipmpp.so'),
    Path('lib/librockchip_mpp.so.1'),
    # The MPP plugin has a direct DT_NEEDED on librga.so.2. Keeping it beside
    # the plugin avoids relying on an untracked host package at runtime.
    Path('lib/librga.so.2'),
)
UNOQ_MEDIA_REQUIRED_FILES = (
    Path('unoq-libcamera/lib/gstreamer-1.0/libgstlibcamera.so'),
)
DIRECTORIES = frozenset((STUDIO_WEB, MEDIA_ROOT, ONNX_RUNTIME, UNOQ_CAMERA_RUNTIME))
REPLACEABLE_DIRECTORIES = frozenset((STUDIO_WEB, ONNX_RUNTIME) + MEDIA_COMPONENTS[:3]
                                    + (UNOQ_CAMERA_RUNTIME,))
OBSOLETE_MEDIA_METADATA = ('BUILD.json', 'SHA256SUMS')
# Camera caches and lock files are device state, not package contents.
# Install the web entry last, after its backend and other resources.
INSTALL_COMPONENTS = (
    ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD, *MEDIA_COMPONENTS, ONNX_RUNTIME, OBJECT_MODEL,
    RKNN_RUNTIME, *SOUND_COMPONENTS, REST_ACTION, STUDIO_WEB,
)
UNOQ_INSTALL_COMPONENTS = ((ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD, OBJECT_GPU_RUNNER) + UNOQ_MEDIA_COMPONENTS
                           + (ONNX_RUNTIME, UNOQ_MODEL_PARAM, UNOQ_MODEL_BIN) + SOUND_COMPONENTS
                           + (REST_ACTION, STUDIO_WEB))
# Only the managed RKNN runtime library may be replaced inside models/.
PRIVILEGED_REPLACE_COMPONENTS = frozenset(
    (ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD) + MEDIA_COMPONENTS + (ONNX_RUNTIME, RKNN_RUNTIME) + SOUND_COMPONENTS
    + (STUDIO_WEB, CAMERA_LAUNCHER.as_posix(), OBJECT_GPU_RUNNER, UNOQ_MODEL_PARAM, UNOQ_MODEL_BIN,
       UNOQ_CAMERA_RUNTIME))
PRIVILEGED_NEW_PARENTS = frozenset(('target/release', 'target/prompt-sounds', MEDIA_ROOT,
                                    'extensions/wonderduck_studio/console/web',
                                    'extensions/wonderduck_studio/console/action-groups',
                                    'models'))
OBSOLETE_DEBUG_FILES = ('target/debug/webpadd', 'target/debug/padd')
PRIVILEGED_OBSOLETE_FILES = frozenset(
    tuple(MEDIA_ROOT + '/' + name for name in OBSOLETE_MEDIA_METADATA) + OBSOLETE_DEBUG_FILES)
MARKER = '.runtime-release.json'
TRANSACTION_PREFIX = '.runtime-transaction-'
VERSION_PATTERN = re.compile(r'(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\Z')
RELEASE_VERSION_PATTERN = re.compile(
    r'(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)(?:-dev\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*))?\Z')
REVISION_PATTERN = re.compile(r'[0-9a-f]{40}\Z')
SHA_PATTERN = re.compile(r'[0-9a-f]{64}\Z')


def version(value):
    if not isinstance(value, str) or not VERSION_PATTERN.fullmatch(value):
        raise ValueError('版本必须为三段数字，例如 0.1.0')
    return tuple(int(part) for part in value.split('.'))


def development_release(value):
    match = RELEASE_VERSION_PATTERN.fullmatch(value) if isinstance(value, str) else None
    if match is None:
        raise ValueError('发布版本格式应为 0.1.0 或 0.1.0-dev.1.1')
    return match.group(4) is not None


def release_asset_names(platform):
    return assets_for(platform)


def binary_components_for(platform):
    components = (ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD, MEDIA_ROOT + '/bin/mediad')
    if platform == 'UNOQ':
        components += (OBJECT_GPU_RUNNER,)
    return components


def binary_names_for(platform):
    return tuple(PurePosixPath(component).name for component in binary_components_for(platform))


def digest_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def git(repo, *args):
    return subprocess.run(['git', '-C', str(repo), '-c', 'safe.directory=' + str(repo), *args], check=True,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True).stdout.strip()


def official_source(remote, allow_internal=False):
    for name, repository, base in (('github', MAIN_URL, DEFAULT_BASE),
                                   ('gitee', GITEE_MAIN_URL, GITEE_BASE)):
        addresses = {repository, repository[:-4]} if repository.endswith('.git') else {repository}
        if remote in addresses:
            return name, base
    if allow_internal and remote == os.environ.get('WONDERDUCK_INTERNAL_RELEASE_REPO'):
        url = urlsplit(remote)
        if (url.scheme in ('http', 'https') and url.hostname and not url.username
                and not url.password and not url.query and not url.fragment
                and url.path.endswith('/wonderduck.git')):
            return 'internal', remote[:-4] + '/releases/download'
    raise ValueError('WonderDuck 仓库地址无效')


def release_download_base(repo, override=None):
    if override:
        return override
    return official_source(git(repo, 'remote', 'get-url', 'origin'))[1]


def require_release_branch(repo, revision, branch):
    if branch not in ('main', 'develop'):
        raise ValueError('发布分支无效')
    official_source(git(repo, 'remote', 'get-url', 'origin'), allow_internal=branch == 'develop')
    try:
        git(repo, 'fetch', '--no-tags', '--no-recurse-submodules', '--append', 'origin',
            '+refs/heads/{0}:refs/remotes/origin/{0}'.format(branch))
    except subprocess.CalledProcessError as error:
        raise ValueError('无法获取官方 {} 分支'.format(branch)) from error
    result = subprocess.run(['git', '-C', str(repo), 'merge-base', '--is-ancestor', revision,
                             'refs/remotes/origin/' + branch], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        raise ValueError('该发布版本不属于官方 {} 分支'.format(branch))


def require_main_release(repo, revision):
    require_release_branch(repo, revision, 'main')


def revisions(repo):
    studio = repo / 'extensions/wonderduck_studio'
    for directory in (repo, studio):
        if git(directory, 'status', '--porcelain', '--untracked-files=no'):
            raise ValueError('源码仓库存在未提交的修改：' + str(directory))
    main_revision = git(repo, 'rev-parse', 'HEAD')
    studio_revision = git(studio, 'rev-parse', 'HEAD')
    if studio_revision != git(repo, 'rev-parse', 'HEAD:extensions/wonderduck_studio'):
        raise ValueError('Studio 子模块版本与主仓库记录不一致')
    return main_revision, studio_revision


def require_arm64(path):
    with path.open('rb') as stream:
        header = stream.read(20)
    if (len(header) < 20 or header[:4] != b'\x7fELF' or header[4] != 2
            or header[5] != 1 or int.from_bytes(header[18:20], 'little') != 183):
        raise ValueError('不是 ARM64 Linux 可执行文件或动态库：' + str(path))


def require_release_binary(path, revision):
    require_arm64(path)
    if not os.access(str(path), os.X_OK):
        raise ValueError('程序不可执行，请重新构建：' + str(path))
    if revision.encode('ascii') not in path.read_bytes():
        raise ValueError('程序未嵌入当前源码版本，请重新构建：' + str(path))


def require_static_ncnn(path):
    try:
        result = subprocess.run(['readelf', '-d', str(path)], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True)
    except OSError as error:
        raise ValueError('无法检查 object-gpu-runner 的动态依赖，请安装 binutils') from error
    if result.returncode:
        raise ValueError('无法检查 object-gpu-runner 的动态依赖，请安装 binutils')
    dependencies = re.findall(r'\(NEEDED\).*?\[(.*?)\]', result.stdout)
    if any(name.startswith('libncnn') for name in dependencies):
        raise ValueError('object-gpu-runner 动态依赖 ncnn，请使用静态链接版本')


def media_runtime_files(platform):
    files = MEDIA_REQUIRED_FILES + MEDIA_REQUIRED_LIBRARIES
    if platform == 'RK3566':
        files += RK3566_MEDIA_REQUIRED_FILES
    else:
        files += UNOQ_MEDIA_REQUIRED_FILES
    return files


def require_media_runtime(directory, platform, include_launcher=False):
    for name in media_runtime_files(platform):
        if not (directory / name).is_file():
            raise ValueError('媒体运行包缺少依赖：' + str(name))
    if include_launcher and not os.access(str(directory / 'run'), os.X_OK):
        raise ValueError('媒体运行脚本不可执行')
    if platform == 'RK3566' and not os.access(
            str(directory / RK3566_MEDIA_REQUIRED_FILES[0]), os.X_OK):
        raise ValueError('GStreamer 插件扫描器不可执行')


class StudioPageAssets(HTMLParser):
    def __init__(self):
        super().__init__()
        self.paths = set()

    def handle_starttag(self, tag, attributes):
        attrs = dict(attributes)
        if tag == 'script':
            reference = attrs.get('src')
        elif tag == 'link' and attrs.get('rel') in ('stylesheet', 'modulepreload'):
            reference = attrs.get('href')
        else:
            return
        if reference:
            url = urlsplit(reference)
            if not (url.scheme or url.netloc) and url.path:
                self.paths.add(unquote(url.path).lstrip('/'))


def require_studio_web(web):
    for name in ('index.html', 'debug.html'):
        page = web / name
        if not page.is_file() or not page.stat().st_size:
            raise ValueError('运行包缺少 Studio 网页入口：' + name)
        assets = StudioPageAssets()
        assets.feed(page.read_text(encoding='utf-8'))
        assets.close()
        for relative in sorted(assets.paths):
            asset = web / relative
            if not asset.is_file() or not asset.stat().st_size:
                raise ValueError('Studio 网页资源缺失：{} 引用 {}'.format(name, relative))


def copy_studio_web(web, destination, studio_revision):
    """Only package files emitted by the build of the pinned Studio commit."""
    try:
        metadata = json.loads((web / 'studio-build.json').read_text(encoding='utf-8'))
    except FileNotFoundError as error:
        raise ValueError('Studio 网页缺少构建清单，请从当前 Studio 提交重新构建') from error
    if not isinstance(metadata, dict) or metadata.get('studio_revision') != studio_revision:
        raise ValueError('Studio 网页构建版本与子模块提交不一致，请重新构建')
    files = metadata.get('files')
    if not isinstance(files, dict) or not {'index.html', 'debug.html'} <= files.keys():
        raise ValueError('Studio 网页构建清单缺少入口文件')
    for name, checksum in files.items():
        relative = PurePosixPath(name)
        if (relative.is_absolute() or not relative.parts or '..' in relative.parts or str(relative) != name
                or name == 'studio-build.json' or not isinstance(checksum, str) or not SHA_PATTERN.fullmatch(checksum)):
            raise ValueError('Studio 网页构建清单包含无效条目：' + name)
        source = (web / name).resolve()
        if web not in source.parents or not source.is_file():
            raise ValueError('Studio 网页构建文件缺失或位于构建目录之外：' + name)
        target = destination / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
        if digest_file(target) != checksum:
            raise ValueError('Studio 网页构建文件校验失败：' + name)
    require_studio_web(destination)
    (destination / 'studio-build.json').write_text(json.dumps(metadata) + '\n', encoding='utf-8')


def package(args):
    development = development_release(args.version)
    version(args.min_hardware)
    version(args.min_image)
    platform = args.platform
    names = assets_for(platform)
    root = args.repo.resolve()
    main_revision, studio_revision = revisions(root)
    require_release_branch(root, main_revision, 'develop' if development else 'main')
    binary_dir = args.binaries.resolve()
    web = args.web_build.resolve()
    assets = args.runtime_assets.resolve()
    key = args.signing_key.resolve()
    if not key.is_file():
        raise ValueError('找不到发布签名私钥')
    binary_names = tuple(name for name in binary_names_for(platform) if name != 'mediad')
    for binary in binary_names_for(platform):
        require_release_binary(binary_dir / binary, main_revision)
    if platform == 'UNOQ':
        require_static_ncnn(binary_dir / 'object-gpu-runner')
    sounds_source = root / 'assets/prompt-sounds'
    model_files = (('object-detection.rknn', 'librknnrt.so') if platform == 'RK3566'
                   else ('person-yolov6n-512.param', 'person-yolov6n-512.bin'))
    required_files = tuple(assets / 'models' / name for name in model_files)
    required_files += (assets / 'onnxruntime-linux-aarch64-1.28.0/lib/libonnxruntime.so.1.28.0',
                       *(sounds_source / name for name in SOUND_FILES))
    media_source = assets / MEDIA_ROOT
    media_files = media_runtime_files(platform)
    rest_source = root / ('deploy/rk3566/rest.csv' if platform == 'RK3566' else 'deploy/unoq/rest.csv')
    required_files += (*(media_source / name for name in media_files),
                       root / MEDIA_RUN_SOURCE, rest_source, root / TOFD_SYSUSERS_SOURCE,
                       root / (TOFD_UNOQ_SOURCE if platform == 'UNOQ' else TOFD_SOURCE),
                       root / (FAN_SERVICE_UNOQ_SOURCE if platform == 'UNOQ' else FAN_SERVICE_SOURCE))
    if platform == 'RK3566':
        required_files += (root / SERVO_GUARD_SOURCE, root / JOYCON_SETUP_SOURCE, root / JOYCON_WATCHDOG_SOURCE)
    for file in required_files:
        if not file.is_file():
            raise ValueError('缺少运行资源：' + str(file))
    require_media_runtime(media_source, platform)
    if not os.access(str(root / MEDIA_RUN_SOURCE), os.X_OK):
        raise ValueError('媒体运行脚本不可执行')
    require_arm64(assets / 'onnxruntime-linux-aarch64-1.28.0/lib/libonnxruntime.so.1.28.0')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='runtime-release-') as folder:
        payload = Path(folder) / 'payload'
        copy_studio_web(web, payload / STUDIO_WEB, studio_revision)
        rest = payload / REST_ACTION
        rest.parent.mkdir(parents=True)
        shutil.copyfile(rest_source, rest)
        for binary in binary_names:
            destination = payload / 'target/release' / binary
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(binary_dir / binary, destination)
        media_dest = payload / 'media-runtime-candidate'
        media_dest.mkdir()
        (media_dest / 'bin').mkdir()
        shutil.copy2(binary_dir / 'mediad', media_dest / 'bin/mediad')
        for name in ('lib', 'libexec'):
            shutil.copytree(media_source / name, media_dest / name, symlinks=True)
        shutil.copy2(root / MEDIA_RUN_SOURCE, media_dest / 'run')
        if platform == 'UNOQ':
            shutil.copytree(media_source / 'unoq-libcamera', media_dest / 'unoq-libcamera', symlinks=True)
        shutil.copytree(assets / 'onnxruntime-linux-aarch64-1.28.0',
                        payload / 'onnxruntime-linux-aarch64-1.28.0', symlinks=True)
        (payload / 'models').mkdir()
        for name in model_files:
            shutil.copy2(assets / 'models' / name, payload / 'models' / name)
        if platform == 'RK3566':
            require_arm64(assets / 'models/librknnrt.so')
        sounds = payload / 'target/prompt-sounds'
        sounds.mkdir(parents=True, exist_ok=True)
        for name in SOUND_FILES:
            shutil.copy2(sounds_source / name, sounds / name)
        archive = output / names['archive']
        if archive.exists():
            raise ValueError('发布输出目录中已存在同平台运行包：' + str(archive))
        with tarfile.open(str(archive), 'w:gz', compresslevel=4) as tar:
            tar.add(str(payload), arcname='payload', recursive=True)
        verification = Path(folder) / 'verification'
        verification.mkdir()
        unpack(archive, verification, platform, main_revision, validate_static_ncnn=True)
    manifest = {
        'schema': 1,
        'tag': 'v' + args.version,
        'version': args.version,
        'architecture': 'aarch64',
        'source_revision': main_revision,
        'studio_revision': studio_revision,
        'min_hardware_version': args.min_hardware,
        'min_image_version': args.min_image,
        'archive': names['archive'],
        'size': archive.stat().st_size,
        'sha256': digest_file(archive),
    }
    if platform != 'RK3566':
        manifest['platform'] = platform
    validate_manifest(manifest, manifest['tag'], platform)
    path = output / names['manifest']
    path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    subprocess.run(['openssl', 'dgst', '-sha256', '-sign', str(key), '-out',
                    str(output / names['signature']), str(path)], check=True)
    verify_signature(root / PUBLIC_KEY, path, output / names['signature'])
    import offline_release
    offline_release.package(sys.modules[__name__], root, output, key, manifest)
    print('发布包：{}（{} 字节）'.format(archive, manifest['size']))
    print('源码：{}，Studio：{}'.format(main_revision, studio_revision))
    print('SHA-256：' + manifest['sha256'])
    print('目标设备：' + platform)
    print('GitHub Release title: v' + args.version)
    print('GitHub Release type: ' + ('pre-release' if development else 'release'))


def validate_manifest(data, tag, expected_platform=None):
    expected = {'schema', 'tag', 'version', 'architecture', 'source_revision', 'studio_revision',
                'min_hardware_version', 'min_image_version', 'archive', 'size', 'sha256'}
    if isinstance(data, dict) and data.get('platform') is not None:
        expected.add('platform')
    platform = data.get('platform', 'RK3566') if isinstance(data, dict) else None
    if not isinstance(data, dict) or set(data) != expected or data['schema'] != 1:
        raise ValueError('发布清单格式不正确')
    names = assets_for(platform)
    if expected_platform is not None and platform != expected_platform:
        raise ValueError('发布包与设备配置码不匹配')
    development_release(data['version'])
    version(data['min_hardware_version'])
    version(data['min_image_version'])
    if data['tag'] != tag or tag != 'v' + data['version']:
        raise ValueError('发布标签与版本不一致')
    if data['architecture'] != 'aarch64' or data['archive'] != names['archive']:
        raise ValueError('不支持的运行包架构或文件名')
    if not all(isinstance(data[name], str) and REVISION_PATTERN.fullmatch(data[name])
               for name in ('source_revision', 'studio_revision')):
        raise ValueError('发布清单中的源码版本无效')
    if not isinstance(data['sha256'], str) or not SHA_PATTERN.fullmatch(data['sha256']):
        raise ValueError('发布清单中的摘要无效')
    if type(data['size']) is not int or not 0 < data['size'] <= MAX_ARCHIVE:
        raise ValueError('发布清单中的包大小无效')


def verify_signature(public_key, manifest, signature):
    result = subprocess.run(['openssl', 'dgst', '-sha256', '-verify', str(public_key),
                             '-signature', str(signature), str(manifest)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        raise ValueError('发布清单签名校验失败')


def download(url, destination, limit, expected_size=None, progress=False, progress_callback=None,
             retry_callback=None):
    if progress and (expected_size is None or expected_size <= 0):
        raise ValueError('下载进度需要有效的文件大小')
    total = 0
    terminal = progress and sys.stdout.isatty()
    interval = 0.25 if terminal else 2.0

    def report(final=False):
        if progress_callback:
            progress_callback(total, expected_size)
        message = '下载进度：{:3d}% ({:.1f}/{:.1f} MiB)'.format(
            total * 100 // expected_size, total / (1024 * 1024), expected_size / (1024 * 1024))
        print(('\r' if terminal else '') + message,
              end='\n' if final or not terminal else '', flush=True)

    if progress:
        report()
    try:
        # The signed size bounds all writes. The caller verifies SHA-256 before use.
        attempts = 3 if expected_size is not None and urlsplit(url).scheme == 'https' else 1
        with destination.open('xb') as stream:
            for attempt in range(1, attempts + 1):
                last_report = time.monotonic()
                headers = {'Range': f'bytes={total}-'} if total else {}
                retry_error = None
                try:
                    response = urlopen(Request(url, headers=headers), timeout=60)
                except HTTPError as error:
                    error.close()
                    if error.code not in (408, 429, 500, 502, 503, 504):
                        raise
                    retry_error = error
                except (URLError, TimeoutError, ConnectionError, HTTPException) as error:
                    retry_error = error
                else:
                    with response:
                        status = getattr(response, 'status', None)
                        if total and status == 200:
                            # Some release hosts ignore Range and send the entire file.
                            stream.seek(0)
                            stream.truncate()
                            total = 0
                            if progress:
                                report()
                        elif status == 206:
                            if not headers or response.headers.get('Content-Range') != (
                                    f'bytes {total}-{expected_size - 1}/{expected_size}'):
                                raise ValueError('续传响应与发布清单不一致')
                        elif total:
                            raise ValueError('续传响应与发布清单不一致')
                        read = getattr(response, 'read1', response.read)
                        while True:
                            try:
                                chunk = read(1024 * 1024)
                            except (TimeoutError, ConnectionError, HTTPException, ssl.SSLEOFError) as error:
                                retry_error = error
                                break
                            if not chunk:
                                break
                            total += len(chunk)
                            if total > limit:
                                raise ValueError('下载文件超过允许大小')
                            stream.write(chunk)
                            now = time.monotonic()
                            if progress and total < expected_size and now - last_report >= interval:
                                report()
                                last_report = now
                    if retry_error is None and (expected_size is None or total == expected_size):
                        break
                if attempt == attempts:
                    if retry_error is not None:
                        raise retry_error
                    raise ValueError(f'运行包大小与发布清单不一致（已下载 {total} / {expected_size} 字节）')
                if retry_callback is not None:
                    retry_callback(total, expected_size, attempt + 1)
                time.sleep(attempt)
    except BaseException:
        if terminal:
            print(flush=True)
        raise
    if progress:
        report(final=True)


def components_for(platform):
    return INSTALL_COMPONENTS if platform == 'RK3566' else UNOQ_INSTALL_COMPONENTS


def package_components_for(platform):
    if platform == 'RK3566':
        return (ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD, STUDIO_WEB, REST_ACTION, MEDIA_ROOT, ONNX_RUNTIME,
                OBJECT_MODEL, RKNN_RUNTIME, *SOUND_COMPONENTS)
    return (ROBOTD, PADD, ROBOTCTL, WEBPADD, TOFD, OBJECT_GPU_RUNNER, STUDIO_WEB, REST_ACTION, MEDIA_ROOT,
            ONNX_RUNTIME, UNOQ_MODEL_PARAM, UNOQ_MODEL_BIN, UNOQ_CAMERA_RUNTIME, *SOUND_COMPONENTS)


def allowed_path(name, platform='RK3566'):
    if name == 'payload':
        return True
    if not name.startswith('payload/'):
        return False
    relative = name[len('payload/'):]
    return any(relative == component or relative.startswith(component + '/')
               or component.startswith(relative + '/') for component in package_components_for(platform))


def unpack(archive, stage, platform='RK3566', expected_revision=None, validate_static_ncnn=False):
    """Extract regular files and internal symlinks without following archive links."""
    with tarfile.open(str(archive), 'r|gz', bufsize=1024 * 1024) as tar:
        seen = set()
        symlinks = []
        total = 0
        for member in tar:
            path = PurePosixPath(member.name)
            if (path.is_absolute() or '..' in path.parts or str(path) != member.name
                    or not allowed_path(member.name, platform) or member.name in seen):
                raise ValueError('运行包包含无效路径：' + member.name)
            seen.add(member.name)
            if member.issym():
                target = posixpath.normpath(posixpath.join(posixpath.dirname(member.name), member.linkname))
                if member.linkname.startswith('/') or not target.startswith('payload/'):
                    raise ValueError('运行包包含越界链接：' + member.name)
                owner = max((part for part in DIRECTORIES
                             if member.name.startswith('payload/' + part + '/')),
                            key=len, default=None)
                if owner is None or not target.startswith('payload/' + owner + '/'):
                    raise ValueError('运行包链接超出资源目录：' + member.name)
                symlinks.append(member)
            elif member.isfile():
                total += member.size
                if member.size < 0 or total > MAX_ARCHIVE * 2:
                    raise ValueError('运行包解压后过大')
            elif not member.isdir():
                raise ValueError('运行包包含不支持的文件类型：' + member.name)
            target = stage.joinpath(*path.parts)
            if member.isdir():
                target.mkdir(parents=True, exist_ok=True)
            elif member.isfile():
                target.parent.mkdir(parents=True, exist_ok=True)
                with tar.extractfile(member) as source, target.open('xb') as destination:
                    shutil.copyfileobj(source, destination, 1024 * 1024)
                    destination.flush()
                    os.fchmod(destination.fileno(), 0o755 if member.mode & 0o111 else 0o644)
                    os.fsync(destination.fileno())
        # Never create a symlink until every regular file has been extracted and
        # every archive path has been checked against the full set of links.
        link_names = {member.name for member in symlinks}
        for name in seen:
            if any(str(parent) in link_names for parent in PurePosixPath(name).parents):
                raise ValueError('运行包文件位于链接目录下：' + name)
        for member in symlinks:
            target = stage.joinpath(*PurePosixPath(member.name).parts)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.symlink_to(member.linkname)
        for member in symlinks:
            target = stage.joinpath(*PurePosixPath(member.name).parts)
            owner = max((part for part in DIRECTORIES
                         if member.name.startswith('payload/' + part + '/')),
                        key=len, default=None)
            resolved = target.resolve(strict=True)
            owner_root = (stage / 'payload' / owner).resolve() if owner is not None else None
            if (owner_root is None or os.path.commonpath((str(resolved), str(owner_root)))
                    != str(owner_root)):
                raise ValueError('运行包链接缺少目标或超出资源目录：' + member.name)
        payload = stage / 'payload'
        required = package_components_for(platform)
        for component in required:
            target = payload / component
            directory = component == MEDIA_ROOT or component in DIRECTORIES
            if target.is_symlink() or (not target.is_dir() if directory else not target.is_file()):
                raise ValueError('运行包缺少必要文件：' + component)
        for component in binary_components_for(platform):
            require_arm64(payload / component)
            if not os.access(str(payload / component), os.X_OK):
                raise ValueError('运行包中的程序不可执行：' + component)
            if expected_revision is not None:
                require_release_binary(payload / component, expected_revision)
        if platform == 'UNOQ' and validate_static_ncnn:
            require_static_ncnn(payload / OBJECT_GPU_RUNNER)
        for directory, _, files in os.walk(str(payload), followlinks=False):
            for name in files:
                target = Path(directory) / name
                if target.is_symlink():
                    continue
                with target.open('rb') as stream:
                    header = stream.read(6)
                if header.startswith(b'\x7fELF'):
                    require_arm64(target)
        media_components = MEDIA_COMPONENTS if platform == 'RK3566' else UNOQ_MEDIA_COMPONENTS
        for component in media_components:
            target = payload / component
            expected_dir = component.rsplit('/', 1)[-1] in ('bin', 'lib', 'libexec', 'unoq-libcamera')
            if target.is_symlink() or (not target.is_dir() if expected_dir else not target.is_file()):
                raise ValueError('运行包缺少摄像头运行文件：' + component)
        require_media_runtime(payload / MEDIA_ROOT, platform, include_launcher=True)
        require_studio_web(payload / STUDIO_WEB)
        for directory, _, _ in os.walk(str(payload), topdown=False, followlinks=False):
            sync_directory(Path(directory))
        sync_directory(stage)


def fingerprint(path):
    digest = hashlib.sha256()

    def visit(item, name):
        info = item.lstat()
        digest.update(name.encode('utf-8') + b'\0')
        if stat.S_ISLNK(info.st_mode):
            digest.update(b'L' + os.readlink(str(item)).encode('utf-8') + b'\0')
        elif stat.S_ISDIR(info.st_mode):
            digest.update(b'D')
            for child in sorted(item.iterdir(), key=lambda value: value.name):
                visit(child, name + '/' + child.name)
        elif stat.S_ISREG(info.st_mode):
            digest.update(b'F' + str(info.st_mode & 0o777).encode('ascii') + b'\0')
            with item.open('rb') as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                    digest.update(chunk)
        elif stat.S_ISSOCK(info.st_mode):
            digest.update(b'S')
        else:
            raise ValueError('运行文件包含不支持的文件类型：' + str(item))

    visit(path, '.')
    return digest.hexdigest()


def exists(path):
    return path.exists() or path.is_symlink()


def sync_directory(path):
    descriptor = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_journal(stage, state):
    temporary = stage / 'journal.tmp'
    with temporary.open('w', encoding='utf-8') as stream:
        json.dump(state, stream, sort_keys=True)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(str(temporary), str(stage / 'journal.json'))
    sync_directory(stage)


def write_marker(root, stage, manifest, status):
    temporary = stage / 'marker.tmp'
    marker = dict(manifest, install_status=status)
    with temporary.open('w', encoding='utf-8') as stream:
        json.dump(marker, stream, indent=2, sort_keys=True)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(str(temporary), str(root / MARKER))
    sync_directory(root)


def check_incomplete_version(root, requested):
    marker = root / MARKER
    if not exists(marker):
        return
    if marker.is_symlink() or not marker.is_file():
        raise ValueError('安装状态文件无效：' + str(marker))
    data = json.loads(marker.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('安装状态文件格式无效')
    if data.get('install_status') == 'installing' and data.get('version') != requested:
        raise ValueError('上次安装未完成，请先重新安装版本 {}'.format(data.get('version', '未知')))


def safe_parent(root, destination):
    parent = root
    for part in destination.parent.relative_to(root).parts:
        parent = parent / part
        if parent.is_symlink():
            raise ValueError('安装路径不能包含符号链接：' + str(parent))
        try:
            parent.mkdir(exist_ok=True)
        except PermissionError:
            create_privileged_parent(root, parent)


def create_privileged_parent(root, parent):
    """Create only a missing managed parent, leaving existing ownership alone."""
    try:
        name = parent.relative_to(root).as_posix()
    except ValueError as error:
        raise ValueError('安装目录超出运行目录：' + str(parent)) from error
    if root != SYSTEMD_ROOT or name not in PRIVILEGED_NEW_PARENTS:
        raise ValueError('不允许提权创建非运行包目录：' + str(parent))
    code = r'''
import os, re, sys
from pathlib import Path
root, name = sys.argv[1:]
if root != {root!r} or name not in {names!r}:
    raise ValueError('invalid runtime parent')
target = Path(root) / name
encoded_root, encoded_target = os.fsencode(root), os.fsencode(str(target))
with open('/proc/self/mountinfo', 'rb') as stream:
    for line in stream:
        fields = line.split()
        if len(fields) < 5:
            raise ValueError('invalid mount information')
        mount = re.sub(rb'\\([0-7]{{3}})', lambda m: bytes([int(m[1], 8)]), fields[4])
        if (mount == encoded_target or (mount.startswith(encoded_root + b'/')
                and encoded_target.startswith(mount + b'/'))):
            raise ValueError('runtime parent is inside a mount point')
flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
fd = os.open('/', flags)
try:
    for part in target.parent.parts[1:]:
        next_fd = os.open(part, flags, dir_fd=fd)
        os.close(fd)
        fd = next_fd
    os.mkdir(target.name, 0o755, dir_fd=fd)
    child = os.open(target.name, flags, dir_fd=fd)
    try:
        os.fchown(child, {uid!r}, {gid!r})
        os.fchmod(child, 0o755)
    finally:
        os.close(child)
finally:
    os.close(fd)
'''.format(root=str(SYSTEMD_ROOT), names=tuple(sorted(PRIVILEGED_NEW_PARENTS)),
           uid=os.getuid(), gid=os.getgid())
    try:
        result = subprocess.run(privileged_prefix() + [sys.executable, '-c', code, str(root), name],
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('无法创建运行目录 {}：{}'.format(parent, error)) from error
    if result.returncode:
        detail = result.stderr.strip()
        raise ValueError('无法创建运行目录 {}{}'.format(parent, '：' + detail if detail else ''))


def cleanup_stage(stage, root):
    if (stage.parent != root or stage.is_symlink() or not stage.is_dir()
            or stage.stat().st_uid != os.getuid()
            or not re.fullmatch(r'\.runtime-transaction-[A-Za-z0-9_]+', stage.name)):
        raise ValueError('安装事务目录异常：' + str(stage))
    if exists(stage / 'old'):
        raise ValueError('发现旧版安装事务，请先检查：' + str(stage))
    shutil.rmtree(stage)


def pending(root):
    result = []
    for stage in sorted(root.glob(TRANSACTION_PREFIX + '*')):
        if stage.is_symlink() or not stage.is_dir() or stage.stat().st_uid != os.getuid():
            raise ValueError('安装事务目录异常：' + str(stage))
        journal = stage / 'journal.json'
        if journal.is_symlink():
            raise ValueError('安装事务记录无效：' + str(stage))
        if not journal.exists():
            # A power loss before the first atomic journal write leaves only its
            # temporary file; no installed path has been touched yet.
            entries = list(stage.iterdir())
            if any(item.name != 'journal.tmp' or item.is_symlink() or not item.is_file()
                   for item in entries):
                raise ValueError('无法读取安装事务：' + str(stage))
            state = {'schema': 2, 'status': 'preparing', 'version': None}
        else:
            try:
                state = json.loads(journal.read_text(encoding='utf-8'))
            except (OSError, ValueError) as error:
                raise ValueError('无法读取安装事务：' + str(stage)) from error
        result.append((stage, state))
    return result


def discard_pending(stage, root, state, requested):
    if not isinstance(state, dict) or state.get('schema') != 2:
        raise ValueError('安装事务记录无效：' + str(stage))
    status = state.get('status')
    if status not in ('preparing', 'applying', 'committed'):
        raise ValueError('安装事务状态无效：' + str(stage))
    if status == 'applying' and state.get('version') != requested:
        raise ValueError('上次安装未完成，请先重新安装版本 {}'.format(state.get('version', '未知')))
    cleanup_stage(stage, root)


def check_mounted_directory(root, destination):
    """Reject mounts inside or below the root on the path to a managed tree."""
    encoded_root, encoded = os.fsencode(str(root)), os.fsencode(str(destination))
    try:
        with MOUNT_INFO.open('rb') as stream:
            for line in stream:
                fields = line.split()
                if len(fields) < 5:
                    raise ValueError('挂载信息格式无效')
                mount = re.sub(rb'\\([0-7]{3})', lambda match: bytes([int(match[1], 8)]), fields[4])
                if (mount == encoded or mount.startswith(encoded + b'/')
                        or (mount.startswith(encoded_root + b'/') and encoded.startswith(mount + b'/'))):
                    raise ValueError('运行目录包含挂载点：' + str(destination))
    except OSError as error:
        raise ValueError('无法检查运行目录挂载状态：' + str(destination)) from error


def remove_privileged_directory(root, destination):
    """Remove only a managed runtime directory left root-owned by old installs."""
    try:
        name = destination.relative_to(root).as_posix()
    except ValueError as error:
        raise ValueError('安装目标超出运行目录：' + str(destination)) from error
    if root != SYSTEMD_ROOT or name not in REPLACEABLE_DIRECTORIES:
        raise ValueError('不允许清理非运行包目录：' + str(destination))

    # Resolve each parent using O_NOFOLLOW and keep the directory fd open until
    # rmtree finishes.  The fd-anchored rmtree does not follow links in the tree.
    # Reject nested mount points, including same-device bind mounts, so root
    # cannot remove files mounted from outside this managed directory.
    code = r'''
import os, re, shutil, stat, sys
from pathlib import Path
root, name = sys.argv[1:]
if root != {root!r} or name not in {names!r}:
    raise ValueError('invalid runtime directory')
target = Path(root) / name
encoded_root, encoded = os.fsencode(root), os.fsencode(str(target))
with open('/proc/self/mountinfo', 'rb') as stream:
    for line in stream:
        fields = line.split()
        if len(fields) < 5:
            raise ValueError('invalid mount information')
        mount = re.sub(rb'\\([0-7]{{3}})', lambda m: bytes([int(m[1], 8)]), fields[4])
        if (mount == encoded or mount.startswith(encoded + b'/')
                or (mount.startswith(encoded_root + b'/') and encoded.startswith(mount + b'/'))):
            raise ValueError('runtime directory contains a mount point')
flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
fd = os.open('/', flags)
try:
    for part in target.parent.parts[1:]:
        next_fd = os.open(part, flags, dir_fd=fd)
        os.close(fd)
        fd = next_fd
    entry = os.stat(target.name, dir_fd=fd, follow_symlinks=False)
    if not stat.S_ISDIR(entry.st_mode):
        raise ValueError('runtime directory is not a directory')
    if not shutil.rmtree.avoids_symlink_attacks:
        raise ValueError('safe directory removal is unavailable')
    shutil.rmtree('/proc/self/fd/' + str(fd) + '/' + target.name)
finally:
    os.close(fd)
'''.format(root=str(SYSTEMD_ROOT), names=tuple(sorted(REPLACEABLE_DIRECTORIES)))
    try:
        result = subprocess.run(privileged_prefix() + [sys.executable, '-c', code, str(root), name],
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('无法清理旧版运行目录 {}：{}'.format(destination, error)) from error
    if result.returncode:
        detail = result.stderr.strip()
        raise ValueError('无法清理旧版运行目录 {}{}'.format(
            destination, '：' + detail if detail else ''))


def replace_privileged_component(root, source, destination, symlink_target=None):
    """Move one staged runtime component into a root-owned managed parent."""
    try:
        name = destination.relative_to(root).as_posix()
        source_parts = source.relative_to(root).parts
    except ValueError as error:
        raise ValueError('安装源或目标超出运行目录') from error
    expected_parts = PurePosixPath(name).parts
    is_camera = name == CAMERA_LAUNCHER.as_posix()
    symlink_target = symlink_target or CAMERA_LINK_TARGET
    valid_source = (len(source_parts) == 2 and source_parts[1] == 'camera-launch.tmp' if is_camera else
                    len(source_parts) == len(expected_parts) + 2 and source_parts[1] == 'payload'
                    and source_parts[2:] == expected_parts)
    if (root != SYSTEMD_ROOT or name not in PRIVILEGED_REPLACE_COMPONENTS
            or not source_parts or not valid_source
            or not re.fullmatch(r'\.runtime-transaction-[A-Za-z0-9_]+', source_parts[0])
            ):
        raise ValueError('不允许提权替换非运行包文件：' + str(destination))

    # Open both paths relative to directory fds, without traversing symlinks.
    # The staged source must belong to the invoking user and match the exact
    # destination. This never grants write access to the parent directory.
    code = r'''
import os, re, stat, sys
from pathlib import Path
root, name, transaction = sys.argv[1:]
if (root != {root!r} or name not in {names!r}
        or not re.fullmatch(r'\.runtime-transaction-[A-Za-z0-9_]+', transaction)):
    raise ValueError('invalid runtime component')
target = Path(root) / name
encoded_root, encoded_target = os.fsencode(root), os.fsencode(str(target))
with open('/proc/self/mountinfo', 'rb') as stream:
    for line in stream:
        fields = line.split()
        if len(fields) < 5:
            raise ValueError('invalid mount information')
        mount = re.sub(rb'\\([0-7]{{3}})', lambda m: bytes([int(m[1], 8)]), fields[4])
        if (mount == encoded_target or (mount.startswith(encoded_root + b'/')
                and encoded_target.startswith(mount + b'/'))):
            raise ValueError('runtime component is inside a mount point')
flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
fds = []
def open_at(parent, name):
    fd = os.open(name, flags, dir_fd=parent)
    fds.append(fd)
    return fd
try:
    fd = os.open('/', flags)
    fds.append(fd)
    for part in Path(root).parts[1:]:
        fd = open_at(fd, part)
    source_fd = open_at(fd, transaction)
    if os.fstat(source_fd).st_uid != {uid!r}:
        raise ValueError('invalid transaction owner')
    is_camera = name == {camera!r}
    if not is_camera:
        source_fd = open_at(source_fd, 'payload')
    destination_fd = fd
    for part in Path(name).parts[:-1]:
        if not is_camera:
            source_fd = open_at(source_fd, part)
        destination_fd = open_at(destination_fd, part)
    leaf = Path(name).name
    source_leaf = 'camera-launch.tmp' if is_camera else leaf
    item = os.stat(source_leaf, dir_fd=source_fd, follow_symlinks=False)
    is_directory = name in {directories!r}
    valid_type = (stat.S_ISLNK(item.st_mode) and os.readlink(source_leaf, dir_fd=source_fd) == {link!r}
                  if is_camera else stat.S_ISDIR(item.st_mode) if is_directory else stat.S_ISREG(item.st_mode))
    if item.st_uid != {uid!r} or not valid_type:
        raise ValueError('invalid staged runtime component')
    try:
        current = os.stat(leaf, dir_fd=destination_fd, follow_symlinks=False)
    except FileNotFoundError:
        current = None
    if current is not None and (is_directory or not (stat.S_ISLNK(current.st_mode)
                                                     if is_camera else stat.S_ISREG(current.st_mode))):
        raise ValueError('invalid runtime destination')
    os.replace(source_leaf, leaf, src_dir_fd=source_fd, dst_dir_fd=destination_fd)
finally:
    for descriptor in reversed(fds):
        os.close(descriptor)
'''.format(root=str(SYSTEMD_ROOT), names=tuple(sorted(PRIVILEGED_REPLACE_COMPONENTS)),
           directories=tuple(sorted(REPLACEABLE_DIRECTORIES)), uid=os.getuid(),
           camera=CAMERA_LAUNCHER.as_posix(), link=symlink_target)
    try:
        result = subprocess.run(privileged_prefix() + [sys.executable, '-c', code,
                                str(root), name, source_parts[0]],
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('无法安装运行文件 {}：{}'.format(destination, error)) from error
    if result.returncode:
        detail = result.stderr.strip()
        raise ValueError('无法安装运行文件 {}{}'.format(
            destination, '：' + detail if detail else ''))


def replace_component(root, source, destination):
    safe_parent(root, destination)
    if destination.is_symlink():
        raise ValueError('安装目标不能是符号链接：' + str(destination))
    if exists(destination):
        if source.is_dir() and destination.is_dir():
            if destination.relative_to(root).as_posix() not in REPLACEABLE_DIRECTORIES:
                raise ValueError('不允许清理非运行包目录：' + str(destination))
            check_mounted_directory(root, destination)
            try:
                shutil.rmtree(destination)
            except PermissionError:
                remove_privileged_directory(root, destination)
        elif not source.is_file() or not destination.is_file():
            raise ValueError('安装目标类型不匹配：' + str(destination))
    try:
        os.replace(str(source), str(destination))
    except PermissionError:
        replace_privileged_component(root, source, destination)
    sync_directory(destination.parent)


def remove_privileged_file(root, destination):
    """Remove only the known obsolete runtime artifacts, never user files."""
    try:
        name = destination.relative_to(root).as_posix()
    except ValueError as error:
        raise ValueError('旧运行文件超出运行目录：' + str(destination)) from error
    if root != SYSTEMD_ROOT or name not in PRIVILEGED_OBSOLETE_FILES:
        raise ValueError('不允许清理非运行包文件：' + str(destination))
    code = r'''
import os, re, stat, sys
from pathlib import Path
root, name = sys.argv[1:]
if root != {root!r} or name not in {names!r}:
    raise ValueError('invalid obsolete runtime file')
target = Path(root) / name
encoded_root, encoded_target = os.fsencode(root), os.fsencode(str(target))
with open('/proc/self/mountinfo', 'rb') as stream:
    for line in stream:
        fields = line.split()
        if len(fields) < 5:
            raise ValueError('invalid mount information')
        mount = re.sub(rb'\\([0-7]{{3}})', lambda m: bytes([int(m[1], 8)]), fields[4])
        if (mount == encoded_target or (mount.startswith(encoded_root + b'/')
                and encoded_target.startswith(mount + b'/'))):
            raise ValueError('obsolete runtime file is inside a mount point')
flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
fd = os.open('/', flags)
try:
    for part in target.parent.parts[1:]:
        next_fd = os.open(part, flags, dir_fd=fd)
        os.close(fd)
        fd = next_fd
    if not stat.S_ISREG(os.stat(target.name, dir_fd=fd, follow_symlinks=False).st_mode):
        raise ValueError('obsolete runtime file is not regular')
    os.unlink(target.name, dir_fd=fd)
finally:
    os.close(fd)
'''.format(root=str(SYSTEMD_ROOT), names=tuple(sorted(PRIVILEGED_OBSOLETE_FILES)))
    try:
        result = subprocess.run(privileged_prefix() + [sys.executable, '-c', code, str(root), name],
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('无法清理旧版运行文件 {}：{}'.format(destination, error)) from error
    if result.returncode:
        detail = result.stderr.strip()
        raise ValueError('无法清理旧版运行文件 {}{}'.format(
            destination, '：' + detail if detail else ''))


def install_missing_file(root, source, destination):
    """Install a packaged default without overwriting an existing user file."""
    safe_parent(root, destination)
    if exists(destination):
        if destination.is_symlink() or destination.is_file():
            return False
        raise ValueError('已有设备文件类型无效：' + str(destination))
    try:
        # The staging directory is created on the installation filesystem.
        # link() atomically refuses to replace a file created by another process.
        os.link(str(source), str(destination), follow_symlinks=False)
    except FileExistsError:
        if destination.is_symlink() or destination.is_file():
            return False
        raise ValueError('已有设备文件类型无效：' + str(destination))
    sync_directory(destination.parent)
    return True


def install_rest_action(root, source):
    destination = root / REST_ACTION
    old_default = root / 'deploy/unoq/rest.csv'
    if (not destination.is_symlink() and destination.is_file() and old_default.is_file()
            and digest_file(destination) == digest_file(old_default)):
        replace_component(root, source, destination)
        return True
    return install_missing_file(root, source, destination)


def camera_link_for(platform):
    return UNOQ_CAMERA_LINK_TARGET if platform == 'UNOQ' else CAMERA_LINK_TARGET


def check_camera_launcher(root, platform='RK3566'):
    script = root / (UNOQ_CAMERA_SCRIPT if platform == 'UNOQ' else CAMERA_SCRIPT)
    if (script.is_symlink() or not script.is_file() or script.resolve() != script
            or not os.access(str(script), os.X_OK)):
        raise ValueError('摄像头启动脚本不存在或不可执行：' + str(script))
    launcher = root / CAMERA_LAUNCHER
    for directory in (root / 'target', launcher.parent):
        if directory.is_symlink() or (directory.exists() and not directory.is_dir()):
            raise ValueError('摄像头启动路径无效：' + str(directory))
    if exists(launcher) and not launcher.is_symlink():
        raise ValueError('摄像头启动入口不是符号链接，请检查：' + str(launcher))


def sync_camera_launcher(root, stage, platform='RK3566'):
    check_camera_launcher(root, platform)
    launcher = root / CAMERA_LAUNCHER
    link_target = camera_link_for(platform)
    safe_parent(root, launcher)
    if launcher.is_symlink() and os.readlink(str(launcher)) == link_target:
        return
    temporary = stage / 'camera-launch.tmp'
    try:
        os.symlink(link_target, str(temporary))
        try:
            os.replace(str(temporary), str(launcher))
        except PermissionError:
            replace_privileged_component(root, temporary, launcher, link_target)
        sync_directory(launcher.parent)
    finally:
        if temporary.is_symlink():
            temporary.unlink()


def check_obsolete_media_metadata(root):
    directory = root / 'media-runtime-candidate'
    if directory.is_symlink() or (directory.exists() and not directory.is_dir()):
        raise ValueError('摄像头运行目录无效：' + str(directory))
    for name in OBSOLETE_MEDIA_METADATA:
        path = directory / name
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise ValueError('旧摄像头构建信息不是普通文件：' + str(path))


def remove_obsolete_media_metadata(root):
    check_obsolete_media_metadata(root)
    directory = root / 'media-runtime-candidate'
    changed = False
    for name in OBSOLETE_MEDIA_METADATA:
        path = directory / name
        if path.exists():
            try:
                path.unlink()
            except PermissionError:
                remove_privileged_file(root, path)
            changed = True
    if changed:
        sync_directory(directory)


def check_obsolete_debug_programs(root):
    directory = root / 'target/debug'
    if directory.is_symlink() or (directory.exists() and not directory.is_dir()):
        raise ValueError('旧程序目录无效：' + str(directory))
    for name in OBSOLETE_DEBUG_FILES:
        path = root / name
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise ValueError('旧程序不是普通文件：' + str(path))


def remove_obsolete_debug_programs(root):
    check_obsolete_debug_programs(root)
    directory = root / 'target/debug'
    changed = False
    for name in OBSOLETE_DEBUG_FILES:
        path = root / name
        if path.exists():
            try:
                path.unlink()
            except PermissionError:
                remove_privileged_file(root, path)
            changed = True
    if changed:
        sync_directory(directory)


def check_processes():
    for name in binary_names_for('UNOQ'):
        if name == TOFD_TARGET.stem:
            # systemd stops the service with robotd before replacing its files.
            continue
        result = subprocess.run(['pgrep', '-x', name], stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        if result.returncode == 0:
            raise ValueError(name + ' 正在运行，请先按现有方式停止程序')
        if result.returncode != 1:
            raise ValueError('无法确认进程状态：' + name)
    for process in Path('/proc').glob('[0-9]*'):
        try:
            arguments = (process / 'cmdline').read_bytes().split(b'\0')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if any(argument.endswith(b'/console/server.py') for argument in arguments):
            raise ValueError('Studio 正在运行，请先按现有方式停止程序')


def ensure_robot_lock():
    """Create the standard lock after a reboot without replacing an existing inode."""
    try:
        descriptor = os.open(str(ROBOT_LOCK), os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o644)
    except FileExistsError:
        return
    except PermissionError:
        code = ('import os,sys\n'
                'try: f=os.open(sys.argv[1],os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o644)\n'
                'except FileExistsError: pass\n'
                'else: os.close(f)\n')
        result = subprocess.run(['sudo', '-n', 'python3', '-c', code, str(ROBOT_LOCK)],
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        if result.returncode:
            raise ValueError('无法创建机器人锁文件，请先配置设备 sudo 权限')
    else:
        os.close(descriptor)


@contextlib.contextmanager
def exclusive_lock(path, create=False):
    flags = os.O_RDONLY
    if create:
        flags = os.O_RDWR | os.O_CREAT
    descriptor = os.open(str(path), flags | os.O_NOFOLLOW, 0o600)
    try:
        if create and os.geteuid() == 0 and path.parent == SYSTEMD_ROOT:
            owner = SYSTEMD_ROOT.stat()
            os.fchown(descriptor, owner.st_uid, owner.st_gid)
            os.fchmod(descriptor, 0o600)
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    except BlockingIOError as error:
        raise ValueError('运行程序或其他安装操作正在占用：' + str(path)) from error
    finally:
        os.close(descriptor)


def smoke(root, platform='RK3566'):
    for name in binary_components_for(platform):
        argument = '--version' if name == OBJECT_GPU_RUNNER else '--help'
        env = None
        if name == MEDIA_ROOT + '/bin/mediad':
            env = dict(os.environ, LD_LIBRARY_PATH=str(root / MEDIA_ROOT / 'lib'))
        result = subprocess.run([str(root / name), argument], env=env, stdout=subprocess.DEVNULL,
                                stderr=subprocess.PIPE, timeout=20)
        if result.returncode:
            raise ValueError('运行程序启动检查失败：' + name)


def git_blob(root, revision, path):
    result = subprocess.run(['git', '-C', str(root), '-c', 'safe.directory=' + str(root),
                             'show', '{}:{}'.format(revision, path.as_posix())],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
    return result.stdout


def privileged_prefix():
    return [] if os.geteuid() == 0 else ['sudo', '-n']


def check_systemd_privilege():
    if not privileged_prefix():
        return
    result = subprocess.run(['sudo', '-n', 'true'], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    if result.returncode:
        raise ValueError('无法获取开机配置所需的 sudo 权限')


def reload_systemd():
    result = subprocess.run(privileged_prefix() + ['systemctl', 'daemon-reload'],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        detail = result.stderr.decode('utf-8', errors='replace').strip()
        raise ValueError('开机配置重载失败' + (': ' + detail if detail else ''))


def write_system_file(target, content, mode):
    if not content or len(content) > 64 * 1024:
        raise ValueError('开机配置文件内容无效')
    if mode not in (0o644, 0o755):
        raise ValueError('开机配置文件权限无效')
    code = (
        'import os,sys,tempfile\n'
        'from pathlib import Path\n'
        'target=Path(sys.argv[1]); parent=target.parent\n'
        'names=("source.conf","recording.conf","skip-mounted.conf","robot-bluetooth-auto-trust.py",'
        '"bluetooth_sixaxis.py","usbmount-if-needed","wonderduck-prompt-sounds.service",'
        '"10-help-text","00-header","wonderduck-fan.service","wonderduck-servo-guard.service",'
        '"wonderduck-joycon-setup.service","wonderduck-joycon-watchdog.service")\n'
        f'tofd_targets={tuple(map(str, (TOFD_TARGET, TOFD_SYSUSERS_TARGET)))!r}\n'
        f'fan_targets={tuple(map(str, (FAN_SERVICE_TARGET,)))!r}\n'
        'if not target.is_absolute() or (target.name not in names and str(target) not in tofd_targets + fan_targets): sys.exit(2)\n'
        'if any(p.is_symlink() for p in target.parents): sys.exit(2)\n'
        'parent.mkdir(mode=0o755,parents=True,exist_ok=True)\n'
        'fd,name=tempfile.mkstemp(prefix="."+target.name+".",dir=str(parent))\n'
        'try:\n'
        ' with os.fdopen(fd,"wb") as stream:\n'
        '  stream.write(sys.stdin.buffer.read()); stream.flush(); os.fchmod(stream.fileno(),int(sys.argv[2],8)); os.fsync(stream.fileno())\n'
        ' os.replace(name,str(target))\n'
        ' fd=os.open(str(parent),os.O_RDONLY|os.O_DIRECTORY)\n'
        ' try: os.fsync(fd)\n'
        ' finally: os.close(fd)\n'
        'finally:\n'
        ' if os.path.exists(name): os.unlink(name)\n'
    )
    result = subprocess.run(privileged_prefix() + [sys.executable, '-c', code, str(target), format(mode, 'o')],
                            input=content, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        detail = result.stderr.decode('utf-8', errors='replace').strip()
        raise ValueError('开机配置安装失败' + (': ' + detail if detail else ''))


def sync_system_files(files):
    for target, content, mode in files:
        write_system_file(target, content, mode)
    reload_systemd()


def enable_tofd_service():
    # robotd brings the service up after the files are committed. Stopping
    # robotd for an update also stops tofd before files can be restored.
    commands = (
        (['systemd-sysusers', str(TOFD_SYSUSERS_TARGET)], 'ToF 服务账户创建失败'),
        (['systemctl', 'enable', TOFD_TARGET.name], 'ToF 服务启用失败'),
    )
    for arguments, message in commands:
        try:
            result = subprocess.run(privileged_prefix() + arguments,
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=35)
        except (OSError, subprocess.SubprocessError) as error:
            raise ValueError('{}：{}'.format(message, error)) from error
        if result.returncode:
            detail = result.stderr.decode('utf-8', errors='replace').strip()
            raise ValueError(message + ('：' + detail if detail else ''))


def sync_fan_service(platform):
    from fan_control import supported_configuration

    config = supported_configuration(FAN_CONTROL_CONFIG, DEVICE_VERSION)
    backend = 'unoq' if platform == 'UNOQ' else 'gpio'
    if config is not None and config['backend'] == backend:
        commands = (
            (['systemctl', 'enable', FAN_SERVICE_TARGET.name], '风扇服务启用失败'),
            (['systemctl', 'restart', FAN_SERVICE_TARGET.name], '风扇服务启动失败'),
        )
    else:
        commands = ((['systemctl', 'disable', '--now', FAN_SERVICE_TARGET.name], '风扇服务停用失败'),)
    for arguments, message in commands:
        try:
            result = subprocess.run(privileged_prefix() + arguments,
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
        except (OSError, subprocess.SubprocessError) as error:
            raise ValueError('{}：{}'.format(message, error)) from error
        if result.returncode:
            detail = result.stderr.decode('utf-8', errors='replace').strip()
            raise ValueError(message + ('：' + detail if detail else ''))


def sync_prompt_service():
    # The sound service is independent of robotd, so its low-battery warning
    # survives a robotd restart. Restart it to pick up the newly installed scripts.
    for action in (['enable'], ['restart']):
        result = subprocess.run(privileged_prefix() + ['systemctl'] + action + [PROMPT_SERVICE_TARGET.name],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
        if result.returncode:
            detail = result.stderr.decode('utf-8', errors='replace').strip()
            raise ValueError('提示音服务安装失败' + (': ' + detail if detail else ''))


def sync_robot_extras():
    # The Joy-Con setup unit is a boot oneshot that runs deploy/joycon/install.sh
    # (apt, DKMS, joycond) when its check fails, so the release never runs apt.
    # That script enables the watchdog once support is installed; here it only
    # picks up a new scripts/joycon.py if it is already running.
    commands = (
        (['systemctl', 'enable', SERVO_GUARD_TARGET.name], '舵机保护服务启用失败'),
        (['systemctl', 'restart', SERVO_GUARD_TARGET.name], '舵机保护服务启动失败'),
        (['systemctl', 'enable', JOYCON_SETUP_TARGET.name], 'Joy-Con 安装服务启用失败'),
        (['systemctl', 'try-restart', JOYCON_WATCHDOG_TARGET.name], 'Joy-Con 看门狗重启失败'),
    )
    for arguments, message in commands:
        try:
            result = subprocess.run(privileged_prefix() + arguments,
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
        except (OSError, subprocess.SubprocessError) as error:
            raise ValueError('{}：{}'.format(message, error)) from error
        if result.returncode:
            detail = result.stderr.decode('utf-8', errors='replace').strip()
            raise ValueError(message + ('：' + detail if detail else ''))


def staged_update_archive(root, url):
    location = urlsplit(url)
    if location.scheme != 'file' or location.netloc not in ('', 'localhost'):
        return None
    archive = Path(url2pathname(location.path))
    transaction = archive.parent.parent
    # The updater owns this private directory until installation finishes.
    # Keep copying for callers supplying unrelated local or network URLs.
    if (transaction.parent != root or not transaction.name.startswith('.software-update-')
            or transaction.is_symlink() or archive.parent.is_symlink() or archive.is_symlink()):
        return None
    info = transaction.stat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        return None
    return archive


def install(args):
    tag = 'v' + args.version
    channel = getattr(args, 'channel', 'main')
    if channel == 'main':
        version(args.version)
    elif channel != 'develop' or not development_release(args.version):
        raise ValueError('开发版格式为 0.1.0-dev.1.1')
    root = args.repo.resolve()
    offline = getattr(args, 'offline', False)
    if offline and (not args.base_url or urlsplit(args.base_url).scheme != 'file'):
        raise ValueError('离线更新需要本地构建包')
    if os.uname().machine != 'aarch64':
        raise ValueError('运行包仅支持 ARM64 设备')
    platform = device_platform(DEVICE_VERSION, DEVICE_COMPATIBLE)
    if platform is None:
        raise ValueError('无法从设备配置码或设备树确认板型')
    names = assets_for(platform)
    install_components = components_for(platform)
    if root != SYSTEMD_ROOT:
        raise ValueError('开机配置只支持安装目录：' + str(SYSTEMD_ROOT))
    ensure_robot_lock()
    with exclusive_lock(root / '.runtime-install.lock', create=True):
        transactions = pending(root)
        if transactions:
            with exclusive_lock(ROBOT_LOCK):
                check_processes()
                for stage, state in transactions:
                    discard_pending(stage, root, state, args.version)
                    print('已清理上次中断的安装暂存文件')
        check_incomplete_version(root, args.version)
        main_revision, studio_revision = revisions(root)
        if not offline and not getattr(args, 'source_verified', False):
            require_release_branch(root, main_revision, channel)
        check_camera_launcher(root, platform)
        check_obsolete_media_metadata(root)
        check_obsolete_debug_programs(root)
        with exclusive_lock(ROBOT_LOCK):
            check_processes()
        stage = None
        state = {'schema': 2, 'status': 'preparing', 'version': args.version}
        try:
            stage = Path(tempfile.mkdtemp(prefix=TRANSACTION_PREFIX, dir=str(root)))
            write_journal(stage, state)
            source_base = release_download_base(root, args.base_url)
            base = source_base.rstrip('/') + '/' + quote(tag, safe='') + '/'
            manifest_path, signature_path = stage / names['manifest'], stage / names['signature']
            download(base + names['manifest'], manifest_path, 64 * 1024)
            download(base + names['signature'], signature_path, 4096)
            verify_signature(root / PUBLIC_KEY, manifest_path, signature_path)
            manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
            validate_manifest(manifest, tag, platform)
            if (main_revision, studio_revision) != (manifest['source_revision'], manifest['studio_revision']):
                raise ValueError('源码版本与发布包不一致，请先检出发布标签并更新子模块')
            tofd_source = TOFD_UNOQ_SOURCE if platform == 'UNOQ' else TOFD_SOURCE
            fan_source = FAN_SERVICE_UNOQ_SOURCE if platform == 'UNOQ' else FAN_SERVICE_SOURCE
            sources = ((tofd_source, TOFD_TARGET, 0o644),
                       (TOFD_SYSUSERS_SOURCE, TOFD_SYSUSERS_TARGET, 0o644),
                       (fan_source, FAN_SERVICE_TARGET, 0o644),
                       (LOGIN_HEADER_SOURCE, LOGIN_HEADER_TARGET, 0o755),
                       (LOGIN_HELP_SOURCE, LOGIN_HELP_TARGET, 0o755))
            if platform == 'RK3566':
                sources += (
                    (BLUETOOTH_SIXAXIS_SOURCE, BLUETOOTH_SIXAXIS_TARGET, 0o644),
                    (BLUETOOTH_TRUST_SOURCE, BLUETOOTH_TRUST_TARGET, 0o755),
                    (USBMOUNT_GUARD_SOURCE, USBMOUNT_GUARD_TARGET, 0o755),
                    (USBMOUNT_DROPIN_SOURCE, USBMOUNT_DROPIN_TARGET, 0o644),
                    (SYSTEMD_SOURCE, SYSTEMD_DROPIN, 0o644),
                    (PADD_SOURCE, PADD_DROPIN, 0o644),
                    (WEBPADD_SOURCE, WEBPADD_DROPIN, 0o644),
                    (PROMPT_SERVICE_SOURCE, PROMPT_SERVICE_TARGET, 0o644),
                    (SERVO_GUARD_SOURCE, SERVO_GUARD_TARGET, 0o644),
                    (JOYCON_SETUP_SOURCE, JOYCON_SETUP_TARGET, 0o644),
                    (JOYCON_WATCHDOG_SOURCE, JOYCON_WATCHDOG_TARGET, 0o644),
                )
            system_files = tuple((target, git_blob(root, manifest['source_revision'], source), mode)
                                 for source, target, mode in sources)
            if any(not content or len(content) > 64 * 1024 for _, content, _ in system_files):
                raise ValueError('开机配置文件内容无效')
            check_systemd_privilege()
            device = json.loads(DEVICE_VERSION.read_text(encoding='utf-8'))
            if version(device['hardware_version']) < version(manifest['min_hardware_version']):
                raise ValueError('当前硬件版本低于运行包要求')
            if version(device['image_version']) < version(manifest['min_image_version']):
                raise ValueError('当前镜像版本低于运行包要求')
            archive_url = base + manifest['archive']
            archive = staged_update_archive(root, archive_url)
            if archive is not None:
                if not archive.is_file() or archive.stat().st_size != manifest['size']:
                    raise ValueError('运行包大小与发布清单不一致')
            else:
                archive = stage / manifest['archive']
                print('正在下载运行包（{} 字节）'.format(manifest['size']), flush=True)
                download(archive_url, archive, manifest['size'], manifest['size'], progress=True)
            if digest_file(archive) != manifest['sha256']:
                raise ValueError('运行包 SHA-256 不匹配')
            unpack(archive, stage, platform, manifest['source_revision'])
            fingerprints = {name: fingerprint(stage / 'payload' / name) for name in install_components}
            with exclusive_lock(ROBOT_LOCK):
                check_processes()
                check_incomplete_version(root, args.version)
                if revisions(root) != (manifest['source_revision'], manifest['studio_revision']):
                    raise ValueError('源码版本在安装期间发生变化')
                check_camera_launcher(root, platform)
                check_obsolete_media_metadata(root)
                check_obsolete_debug_programs(root)
                state['status'] = 'applying'
                write_journal(stage, state)
                write_marker(root, stage, manifest, 'installing')
                installed = []
                for name in install_components:
                    source = stage / 'payload' / name
                    if name == OBJECT_MODEL:
                        if not install_missing_file(root, source, root / name):
                            continue
                    elif name == REST_ACTION:
                        if not install_rest_action(root, source):
                            continue
                    else:
                        replace_component(root, source, root / name)
                    installed.append(name)
                for name in installed:
                    if fingerprint(root / name) != fingerprints[name]:
                        raise ValueError('安装后文件校验失败：' + name)
                remove_obsolete_media_metadata(root)
                smoke(root, platform)
                sync_camera_launcher(root, stage, platform)
                sync_system_files(system_files)
                enable_tofd_service()
                sync_fan_service(platform)
                if platform == 'RK3566':
                    sync_prompt_service()
                    sync_robot_extras()
                remove_obsolete_debug_programs(root)
                write_marker(root, stage, manifest, 'installed')
                state['status'] = 'committed'
                write_journal(stage, state)
            cleanup_stage(stage, root)
            print('运行包 {} 安装完成；请按现有方式启动机器人。'.format(args.version))
        except BaseException as error:
            if stage is not None and stage.exists():
                cleanup_stage(stage, root)
            if isinstance(error, Exception) and state['status'] == 'applying':
                raise ValueError('安装未完成，请重新安装版本 {}：{}'.format(args.version, error)) from error
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    make = commands.add_parser('package', help='打包并签名 ARM64 运行文件')
    make.add_argument('--version', required=True)
    make.add_argument('--platform', choices=('RK3566', 'UNOQ'), default='RK3566')
    make.add_argument('--repo', type=Path, default=ROOT)
    make.add_argument('--binaries', type=Path, required=True,
                      help='存放当前源码构建的程序，含 robotd、padd、robotctl、webpadd、tofd 和 mediad；UNO Q 还需 object-gpu-runner')
    make.add_argument('--web-build', type=Path, required=True)
    make.add_argument('--runtime-assets', type=Path, required=True)
    make.add_argument('--signing-key', type=Path, required=True)
    make.add_argument('--output', type=Path, required=True)
    make.add_argument('--min-hardware', default='1.0.0')
    make.add_argument('--min-image', default='1.0.0')
    apply = commands.add_parser('install', help='下载并安装指定发布版本')
    apply.add_argument('--version', required=True)
    apply.add_argument('--repo', type=Path, default=ROOT)
    apply.add_argument('--base-url', help='Override the release download base URL')
    apply.add_argument('--offline', action='store_true', help=argparse.SUPPRESS)
    apply.add_argument('--source-verified', action='store_true', help=argparse.SUPPRESS)
    apply.add_argument('--channel', choices=('main', 'develop'), default='main')
    args = parser.parse_args()
    try:
        (package if args.command == 'package' else install)(args)
    except (OSError, ValueError, KeyError, subprocess.SubprocessError, tarfile.TarError) as error:
        print('运行包操作失败：' + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
