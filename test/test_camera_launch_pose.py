# Copyright (c) 2026, XGC2 contributors
# SPDX-License-Identifier: BSD-3-Clause
"""Exercise the process definition and real launch CLI without contacting a ROS master."""
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_pose_fixtures import ROLES, manual, uncalibrated


ROOT = Path(__file__).resolve().parents[1]
INSTALLED = os.getenv('XGC_TEST_INSTALLED_CAMERA') == '1'
DEFINITIONS = Path('/usr/share/xgc2/process-definitions') if INSTALLED else ROOT / 'process-definitions'
DEFINITION = json.loads((DEFINITIONS / 'gazebo-static-camera.json').read_text())['definitions'][0]
POSE = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


class CameraLaunchPoseTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def launch(self, mode, invalid=False, extra=(), **inputs):
        values = {key: spec.get('default', '') for key, spec in DEFINITION['parameters']['properties'].items()}
        values.update(poseSource=mode, calibrationRoot=str(self.root), mediaControlEndpoint='/offline/test.sock',
                      mediaControlTargetId='test', **inputs)
        def expand(match):
            value = values[match.group(1)]
            return value if isinstance(value, str) else json.dumps(value)
        command = DEFINITION['command']
        self.assertEqual(command['executable'], '/opt/ros/noetic/lib/gazebo_sim_camera/gazebo_camera_from_extrinsic.py')
        args = [re.sub(r'\$\{(\w+)\}', expand, word) for word in command['args']]
        separator = args.index('--')
        self.assertEqual(args[separator+1:separator+5], ['/opt/ros/noetic/bin/roslaunch', '--wait',
                                                        'gazebo_sim_camera', 'static_camera.launch'])
        # Only substitute the receiver, leaving the real wrapper, validation and execv in place.
        args[separator+1:separator+2] = [sys.executable, '-c', 'import json,sys; print(json.dumps(sys.argv[1:]))']
        wrapper = Path(command['executable'])
        program = [str(wrapper)] if INSTALLED else [sys.executable, str(ROOT / 'scripts' / wrapper.name)]
        proc = subprocess.run([*program, *args, *extra], text=True, capture_output=True, timeout=10)
        if invalid:
            self.assertNotEqual(proc.returncode, 0)
            self.assertNotIn('static_camera.launch', proc.stdout)
            return
        self.assertEqual(proc.returncode, 0, proc.stderr)
        forwarded = json.loads(proc.stdout.splitlines()[-1])
        self.assertEqual(forwarded[:3], ['--wait', 'gazebo_sim_camera', 'static_camera.launch'])
        pairs = [word.split(':=', 1) for word in forwarded[3:]]
        self.assertEqual(len(pairs), len(dict(pairs)), 'duplicate launch arguments')
        return dict(pairs)

    def test_authored_does_not_read_selection_or_replace_pose(self):
        values = self.launch('authored', x=7.5, yaw=-0.75)
        self.assertEqual(tuple(float(values[k]) for k in POSE), (7.5, 0, 1.5, 0, 0, -0.75))
        self.assertNotIn('resolved_extrinsic_json', values)
        self.assertFalse(list(self.root.iterdir()))

    def test_resolved_wrapper_passes_same_bytes_to_estimate_and_spawns_optical_pose_once(self):
        # 1 + (10 - 4) = 7. The frozen pose already includes the world offset.
        wire = json.dumps(manual('usb_cam', 'frozen-launch', [4, 0, 0], [10, 0, 0], [1, 2, 3], [7, 2, 3]))
        roles = json.dumps(ROLES, sort_keys=True)
        result = self.launch('resolved', resolvedExtrinsicJson=wire, frameRolesJson=roles)
        self.assertEqual(result['resolved_extrinsic_json'], wire)
        self.assertEqual(result['frame_roles_json'], roles)
        for axis, expected in zip(('x', 'y', 'z'), (7, 2, 2.933)):
            self.assertAlmostEqual(float(result[axis]), expected)
        self.assertFalse(list(self.root.iterdir()))

    def test_unselected_frozen_camera_keeps_authored_pose(self):
        wire = json.dumps(uncalibrated('usb_cam', 'unselected', [0, 0, 0]))
        result = self.launch('resolved', resolvedExtrinsicJson=wire)
        self.assertEqual(float(result['x']), -4)
        self.assertEqual(result['resolved_extrinsic_json'], wire)

    def test_invalid_resolution_never_reaches_launch(self):
        frozen = manual('usb_cam', 'test', [4, 0, 0], [10, 0, 0], [1, 2, 3], [7, 2, 3])
        wire = json.dumps(frozen)
        self.launch('resolved', invalid=True, resolvedExtrinsicJson=wire, opticalFrame='wrong_camera_frame')
        self.launch('resolved', invalid=True, resolvedExtrinsicJson=wire, extra=['resolved_extrinsic_json:={}'])
        frozen['resolvedOpticalPose']['translation'][0] += 6
        self.launch('resolved', invalid=True, resolvedExtrinsicJson=json.dumps(frozen))

    def test_explicit_versioned_file_both_partitions_and_wrong_identity(self):
        for mode in ('sim', 'phy'):
            with self.subTest(mode=mode):
                path = self.root/mode/'usb_cam'/'extrinsics-2026-08-31_01-00-00.yaml'
                path.parent.mkdir(parents=True)
                document = {'schema': 'xgc2.camera.extrinsic.v1', 'calibration_mode': mode,
                            'camera_name': 'usb_cam', 'frame_convention': 'parent_T_camera_optical',
                            'parent_frame': 'world', 'child_frame': ROLES['opticalFrames'][mode],
                            'translation': [1, 2, 3], 'quaternion_xyzw': [0, 0, 0, 1]}
                path.write_text(json.dumps(document))
                values = self.launch('file', extrinsicFile=str(path))
                self.assertNotIn('resolved_extrinsic_json', values)
                for axis, expected in zip(('x', 'y', 'z'), (1, 2, 2.933)):
                    self.assertAlmostEqual(float(values[axis]), expected)
                for axis, expected in zip(('roll', 'pitch', 'yaw'), (0., -math.pi / 2, math.pi / 2)):
                    self.assertAlmostEqual(float(values[axis]), expected, delta=1e-12)
                alias = path.with_name('extrinsics-2026-09-01_01-00-00.yaml')
                alias.symlink_to(path)
                self.launch('file', invalid=True, extrinsicFile=str(alias))
                document['camera_name'] = 'different'
                path.write_text(json.dumps(document))
                self.launch('file', invalid=True, extrinsicFile=str(path))


if __name__ == '__main__':
    unittest.main()
