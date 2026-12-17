import json
from pathlib import Path
import tempfile
import unittest

from unitree_extrinsics_validator import (
    build_demo_extrinsics_json,
    cli_main,
    validate_extrinsics_dict,
    validate_extrinsics_json_text,
    validate_urdf_tf_text,
)


def _valid_rig(**overrides) -> dict:
    d = {
        "rig_name": "test_rig",
        "root_frame": "base_link",
        "transforms": [
            {"parent": "base_link", "child": "imu_link", "xyz": [0.0, 0.0, 0.05], "quat": [0.0, 0.0, 0.0, 1.0]},
            {"parent": "base_link", "child": "lidar_link", "xyz": [0.25, 0.0, 0.18], "quat": [0.0, 0.0, 0.0, 1.0]},
        ],
    }
    d.update(overrides)
    return d


class TestExtrinsicsValidator(unittest.TestCase):
    def test_01_demo_rig_passes(self) -> None:
        report = validate_extrinsics_json_text(build_demo_extrinsics_json())
        self.assertEqual(report.status, "PASS")
        self.assertEqual(report.frame_count, 4)
        self.assertEqual(report.reachable_frames, 4)

    def test_02_unnormalized_quaternion_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": [0, 0, 0.05], "quat": [0.0, 0.0, 0.5, 1.0]}
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.quaternion_failures, 1)

    def test_03_improper_reflection_matrix_det_minus_1_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {
                    "parent": "base_link",
                    "child": "imu_link",
                    "xyz": [0, 0, 0.05],
                    "rotation_matrix": [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
                }
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.so3_failures, 1)
        self.assertTrue(any("determinant=-1" in r for r in report.reject_reasons))

    def test_04_non_orthogonal_rotation_matrix_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {
                    "parent": "base_link",
                    "child": "imu_link",
                    "xyz": [0, 0, 0.05],
                    "rotation_matrix": [[1.0, 0.2, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                }
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.so3_failures, 1)

    def test_05_excessive_mounting_envelope_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": [2.2, 0.0, 0.0], "quat": [0, 0, 0, 1]}
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.envelope_or_clearance_failures, 1)

    def test_06_overlapping_sensors_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": [0.20, 0.0, 0.10], "quat": [0, 0, 0, 1]},
                {"parent": "base_link", "child": "lidar_link", "xyz": [0.204, 0.0, 0.10], "quat": [0, 0, 0, 1]},
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.envelope_or_clearance_failures, 1)
        self.assertTrue(any("overlap" in r for r in report.reject_reasons))

    def test_07_self_loop_and_multi_parent_cycle_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": [0, 0, 0.05], "quat": [0, 0, 0, 1]},
                {"parent": "lidar_link", "child": "lidar_link", "xyz": [0, 0, 0], "quat": [0, 0, 0, 1]},
                {"parent": "imu_link", "child": "cam_link", "xyz": [0.1, 0, 0], "quat": [0, 0, 0, 1]},
                {"parent": "base_link", "child": "cam_link", "xyz": [0.2, 0, 0], "quat": [0, 0, 0, 1]},
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertGreaterEqual(report.topology_errors, 2)

    def test_08_disconnected_unreachable_island_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": [0, 0, 0.05], "quat": [0, 0, 0, 1]},
                {"parent": "floating_parent", "child": "cam_link", "xyz": [0.1, 0, 0], "quat": [0, 0, 0, 1]},
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertTrue(any("Unreachable" in r for r in report.reject_reasons))

    def test_09_urdf_tf_xml_validation_passes_and_warns_without_imu(self) -> None:
        urdf = (
            '<robot name="go2_cam">'
            '<joint name="j1" type="fixed"><parent link="base_link"/><child link="cam_link"/>'
            '<origin xyz="0.32 0.0 0.05" rpy="0.0 0.25 0.0"/></joint>'
            "</robot>"
        )
        report = validate_urdf_tf_text(urdf)
        self.assertEqual(report.status, "WARN")
        self.assertTrue(any("No IMU frame" in w for w in report.warnings))

    def test_10_nan_translation_fails_closed(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "base_link", "child": "imu_link", "xyz": ["nan", 0.0, 0.0], "quat": [0, 0, 0, 1]}
            ]
        )
        with self.assertRaises(ValueError):
            validate_extrinsics_dict(rig)

    def test_11_root_as_child_cycle_rejected(self) -> None:
        rig = _valid_rig(
            transforms=[
                {"parent": "imu_link", "child": "base_link", "xyz": [0, 0, 0.1], "quat": [0, 0, 0, 1]}
            ]
        )
        report = validate_extrinsics_dict(rig)
        self.assertEqual(report.status, "REJECT")
        self.assertGreaterEqual(report.topology_errors, 1)

    def test_12_cli_demo_validate_strict_and_json_output(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            urdf_p = Path(tmp) / "cam_only.urdf"
            out_json = Path(tmp) / "report.json"
            urdf_p.write_text(
                '<robot name="go2_head"><joint name="j1" type="fixed"><parent link="base_link"/><child link="cam_link"/><origin xyz="0.3 0 0.1" rpy="0 0 0"/></joint></robot>',
                encoding="utf-8",
            )
            self.assertEqual(cli_main(["demo"]), 0)
            self.assertEqual(cli_main(["validate", "--input", str(urdf_p), "--format", "json", "--out", str(out_json)]), 0)
            payload = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertEqual(payload["status"], "WARN")
            self.assertEqual(cli_main(["validate", "--input", str(urdf_p), "--strict"]), 1)


if __name__ == "__main__":
    unittest.main()
