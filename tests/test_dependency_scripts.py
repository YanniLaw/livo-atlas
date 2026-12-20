"""Check deployment decisions without calling the host package manager."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


class DependencyScriptsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.calls = self.root / 'calls'
        self.env = dict(PATH=f'{self.root}:/usr/bin:/bin', HOME=tmp.name,
                        ROS_VERSION='2', ROS_DISTRO='jazzy', RELEASE='24.04',
                        Sophus_DIR=tmp.name, AMENT_PREFIX_PATH=tmp.name,
                        CALLS=str(self.calls))
        self.stub('lsb_release', 'if [[ $1 == -is ]]; then echo "${OS-Ubuntu}"; else echo "$RELEASE"; fi')
        self.stub('dpkg-query', """
            package=${!#}
            if [[ "$package" == "$MISSING" ]]; then exit 1; fi
            if [[ $package == ros-*-gtsam ]]; then
              echo "installed ${GTSAM_VERSION-4.2.0}"
            else
              echo 'installed 1.0'
            fi
        """)
        self.stub('apt-cache', 'echo "  Candidate: ${CANDIDATE-4.2.0}"')
        self.stub('sudo', 'exec "$@"')
        self.stub('apt-get', 'echo "$*" >> "$CALLS"; exit "${INSTALL_STATUS-0}"')
        self.stub('pkg-config', 'exit 1')
        (self.root / 'SophusConfig.cmake').write_text(
            f'set( Sophus_INCLUDE_DIRS  "{self.root};/usr/include/eigen3" )\n'
            f'set( Sophus_LIBRARIES    "{self.root}/libSophus.so" )\n')
        (self.root / 'sophus').mkdir()
        (self.root / 'sophus/se3.h').touch()
        (self.root / 'libSophus.so').touch()
        self.driver = self.root / 'share/livox_ros_driver2'
        (self.driver / 'cmake').mkdir(parents=True)
        (self.driver / 'cmake/livox_ros_driver2Config.cmake').touch()
        (self.driver / 'msg').mkdir()
        for name in ('CustomMsg', 'CustomPoint'):
            (self.driver / f'msg/{name}.msg').touch()

    def stub(self, command, body):
        path = self.root / command
        path.write_text('#!/bin/bash\n' + body + '\n')
        path.chmod(0o755)

    def invoke(self, script='check', *args, **env):
        return subprocess.run(
            ['bash', str(SCRIPTS / f'{script}_dependencies.sh'), *args],
            env={**self.env, **env}, cwd=self.root, text=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=15)

    def test_supported_platforms_and_repeat_install(self):
        self.assertEqual(self.invoke().returncode, 0)
        for _ in range(2):
            result = self.invoke('install', RELEASE='20.04', ROS_VERSION='1',
                                 ROS_DISTRO='noetic', AMENT_PREFIX_PATH='')
            self.assertEqual(result.returncode, 0, result.stdout)
        self.assertFalse(self.calls.exists())

    def test_cyclone_dds_is_a_jazzy_runtime_dependency(self):
        package = 'ros-jazzy-rmw-cyclonedds-cpp'
        self.assertEqual(self.invoke(MISSING=package).returncode, 1)
        preview = self.invoke('install', '--dry-run', MISSING=package)
        self.assertEqual(preview.returncode, 0, preview.stdout)
        self.assertIn('apt-get install ' + package, preview.stdout)
        noetic = self.invoke(RELEASE='20.04', ROS_VERSION='1', ROS_DISTRO='noetic',
                             MISSING='ros-noetic-rmw-cyclonedds-cpp')
        self.assertEqual(noetic.returncode, 0, noetic.stdout)
        self.assertFalse(self.calls.exists())

    def test_workspace_middleware_default_and_override(self):
        hook = SCRIPTS.parent / 'cmake/ros2_middleware.sh'
        for existing, expected in [(None, 'rmw_cyclonedds_cpp'),
                                   ('rmw_fastrtps_cpp', 'rmw_fastrtps_cpp')]:
            env = dict(self.env)
            if existing:
                env['RMW_IMPLEMENTATION'] = existing
            result = subprocess.check_output(
                ['sh', '-ec', '. "$1" && printenv RMW_IMPLEMENTATION', 'sh', str(hook)],
                env=env, text=True)
            self.assertEqual(result.strip(), expected)

    def test_unsupported_environment_or_option_never_installs(self):
        for env in ({'OS': 'Other'}, {'ROS_DISTRO': 'humble'}, {'RELEASE': '20.04'},
                    {'ROS_VERSION': '1'}, {'ROS_DISTRO': ''}):
            self.assertEqual(self.invoke('install', **env).returncode, 2)
        self.assertEqual(self.invoke('install', '--unknown').returncode, 2)
        self.assertFalse(self.calls.exists())

    def test_check_and_preview_preserve_the_machine(self):
        self.env['MISSING'] = 'libpcl-dev'
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertIn('libpcl-dev', result.stdout)
        preview = self.invoke('install', '--dry-run')
        self.assertEqual(preview.returncode, 0, preview.stdout)
        self.assertIn('libpcl-dev', preview.stdout)
        self.assertFalse(self.calls.exists())

    def test_missing_candidate_and_install_failure_are_reported(self):
        self.env['MISSING'] = 'ros-jazzy-gtsam'
        result = self.invoke('install', CANDIDATE='(none)')
        self.assertEqual(result.returncode, 1)
        self.assertIn('GTSAM_DIR', result.stdout)
        self.assertFalse(self.calls.exists())
        result = self.invoke('install', INSTALL_STATUS='100')
        self.assertEqual(result.returncode, 1)
        self.assertEqual(self.calls.read_text().split(), ['install', 'ros-jazzy-gtsam'])

    def test_denied_install_does_not_retry(self):
        if os.geteuid() == 0:
            self.skipTest('A root install does not use sudo')
        self.stub('sudo', 'exit 1')
        result = self.invoke('install', MISSING='libopencv-dev')
        self.assertEqual(result.returncode, 1)
        self.assertIn('CMAKE_PREFIX_PATH', result.stdout)
        self.assertFalse(self.calls.exists())

    def test_modern_sophus_and_incomplete_driver_are_not_accepted(self):
        (self.root / 'sophus/se3.h').rename(self.root / 'sophus/se3.hpp')
        (self.driver / 'msg/CustomMsg.msg').unlink()
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertIn('Sophus_DIR', result.stdout)
        self.assertIn('livox_ros_driver2', result.stdout)
        self.assertFalse(self.calls.exists())

    def test_old_gtsam_package_is_not_accepted_or_installed(self):
        self.assertEqual(self.invoke(GTSAM_VERSION='4.1.1-1').returncode, 1)
        result = self.invoke('install', MISSING='ros-jazzy-gtsam', CANDIDATE='4.1.1-1')
        self.assertEqual(result.returncode, 1)
        self.assertFalse(self.calls.exists())

    def test_explicit_gtsam_configuration_takes_precedence(self):
        self.env.update(GTSAM_DIR=str(self.root), MISSING='ros-jazzy-gtsam')
        (self.root / 'GTSAMConfig.cmake').touch()
        version = self.root / 'GTSAMConfigVersion.cmake'
        version.write_text('set(PACKAGE_VERSION "4.1.1")\n')
        self.assertEqual(self.invoke().returncode, 1)
        version.write_text('set(PACKAGE_VERSION "4.2.0")\n')
        self.assertEqual(self.invoke().returncode, 0)
