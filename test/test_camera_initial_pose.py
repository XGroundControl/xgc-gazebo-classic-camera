# Copyright (c) 2026, XGC2 contributors
# SPDX-License-Identifier: BSD-3-Clause
"""Gazebo model geometry, launch arguments and explicit optical pose validation."""
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
if os.environ.get("XGC_TEST_INSTALLED_CAMERA") == "1":
    sys.path.insert(0, "/opt/ros/noetic/lib/gazebo_sim_camera")
else:
    sys.path.insert(0, str(ROOT / "scripts"))

from camera_initial_pose import (
    GAZEBO_LINK_TO_OPTICAL_TRANSLATION as OFFSET,
    gazebo_camera_link_pose_from_optical, replace_roslaunch_pose_arguments,
    resolve_gazebo_camera_pose_from_file,
)
from xgc_camera_contract.transforms import (
    link_to_optical_rotation, quaternion_to_rotation_matrix,
    rotation_matrix_to_quaternion, rpy_matrix,
)
from xgc_camera_contract.validation import CalibrationError

VERSION = "extrinsics-2026-12-24_10-00-00.yaml"


class GazeboGeometryTest(unittest.TestCase):
    def test_optical_link_chain_reconstructs_translation_and_rotation(self):
        for angles in [(0.,0.,0.), (.2,-.1,2.), (math.pi,0.,0.), (0.,math.pi,0.), (0.,0.,math.pi)]:
            rotation = rpy_matrix(*angles)
            unit = rotation_matrix_to_quaternion(rotation)
            np.testing.assert_allclose(quaternion_to_rotation_matrix(unit), rotation, atol=1e-9)
            xyz = [1., 2., 3.]
            pose = gazebo_camera_link_pose_from_optical(xyz, unit, OFFSET)
            link = rpy_matrix(pose["roll"], pose["pitch"], pose["yaw"])
            np.testing.assert_allclose(link.dot(link_to_optical_rotation()), rotation, atol=1e-9)
            np.testing.assert_allclose(link.dot(OFFSET) + [pose[k] for k in ("x","y","z")], xyz, atol=1e-9)
            args = [name + ":=0" for name in ("x","y","z","roll","pitch","yaw")]
            self.assertEqual(len(replace_roslaunch_pose_arguments(args, pose)), 6)
            with self.assertRaises(CalibrationError):
                replace_roslaunch_pose_arguments(args + ["x:=1"], pose)

    def test_tiny_roslaunch_numbers_use_plain_decimal(self):
        arguments = replace_roslaunch_pose_arguments(
            ["x:=0", "y:=0", "z:=0", "roll:=0", "pitch:=0", "yaw:=0"],
            {"x": -4.0, "y": 1.2e-12, "z": 1.5, "roll": -7.2e-13,
             "pitch": 0.35, "yaw": -5.3e-13},
        )
        self.assertFalse(any("e" in value.lower() for value in arguments))
        self.assertIn("y:=0.0000000000012", arguments)
        self.assertIn("roll:=-0.00000000000072", arguments)
        self.assertIn("yaw:=-0.00000000000053", arguments)

    def test_missing_yaw_and_nonfinite_launch_values_are_rejected(self):
        args = [name + ":=0" for name in ("x", "y", "z", "roll", "pitch", "yaw")]
        pose = gazebo_camera_link_pose_from_optical([1., 2., 3.], [0., 0., 0., 1.], OFFSET)
        with self.assertRaisesRegex(CalibrationError, "yaw"):
            replace_roslaunch_pose_arguments(args[:-1], pose)
        with self.assertRaises(CalibrationError):
            replace_roslaunch_pose_arguments(args, dict(pose, x=float("nan")))

    def test_nonfinite_translation_or_model_offset_is_rejected(self):
        for xyz, offset in (([1., 2., 3.], [math.nan, 0., 0.]), ([math.inf, 2., 3.], OFFSET)):
            with self.assertRaises(CalibrationError):
                gazebo_camera_link_pose_from_optical(xyz, [0., 0., 0., 1.], offset)


class ExplicitFileTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.file = self.root / "phy" / "usb_cam" / VERSION
        self.file.parent.mkdir(parents=True)
        self.document = {"schema":"xgc2.camera.extrinsic.v1", "calibration_mode":"phy", "camera_name":"usb_cam",
                         "frame_convention":"parent_T_camera_optical", "parent_frame":"world", "child_frame":"phy_optical",
                         "translation":{"x":1., "y":2., "z":3.}, "quaternion_xyzw":[0.,0.,0.,1.]}
        self.file.write_text(yaml.safe_dump(self.document))

    def pose(self, path):
        return resolve_gazebo_camera_pose_from_file(self.root, "usb_cam", "world",
            ["sim_optical", "phy_optical"], OFFSET, str(path))

    def test_explicit_file_selection_never_falls_back_to_latest(self):
        expected = gazebo_camera_link_pose_from_optical([1.,2.,3.], [0.,0.,0.,1.], OFFSET)
        latest = self.file.with_name("extrinsics.yaml")
        latest.write_text("not-a-pose")
        self.assertEqual(self.pose(self.file), (expected, str(self.file)))
        with self.assertRaises(CalibrationError):
            self.pose(latest)
        with self.assertRaises(CalibrationError):
            self.pose("")
        self.file.unlink()
        with self.assertRaises(CalibrationError):
            self.pose(self.file)

    def test_mode_camera_frame_and_values_must_match(self):
        for key, val in (("calibration_mode","sim"), ("camera_name","other"), ("parent_frame","map"),
                         ("child_frame","other_optical"), ("translation",[1, True, 0]),
                         ("translation",[1, float("nan"), 2]), ("quaternion_xyzw",[0]*4)):
            self.file.write_text(yaml.safe_dump(dict(self.document, **{key:val})))
            with self.subTest(field=key), self.assertRaises(CalibrationError):
                self.pose(self.file)


if __name__ == "__main__":
    unittest.main()
