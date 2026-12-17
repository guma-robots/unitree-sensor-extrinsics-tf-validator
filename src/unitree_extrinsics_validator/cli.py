"""CLI entrypoint for Unitree Sensor Extrinsics TF Validator."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import List, Optional

from .validator import build_demo_extrinsics_json, validate_extrinsics_file, validate_extrinsics_json_text


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="unitree-extrinsics-validate",
        description="Zero-dependency Unitree Go2/B2/G1/R1 camera-LiDAR-IMU extrinsic TF tree, quaternion & SO(3) validator.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_val = sub.add_parser("validate", help="Validate a JSON or URDF extrinsic TF file.")
    p_val.add_argument("--input", "-i", required=True, help="Path to .json or .urdf TF definition.")
    p_val.add_argument("--root-frame", default="base_link", help="Root frame for URDF inputs (default base_link).")
    p_val.add_argument("--max-radius-m", type=float, default=1.5, help="Max mounting translation norm in meters (default 1.5).")
    p_val.add_argument("--min-clearance-m", type=float, default=0.015, help="Min sensor-to-sensor clearance in meters (default 0.015).")
    p_val.add_argument("--strict", action="store_true", help="Exit non-zero on WARN as well as REJECT.")
    p_val.add_argument("--format", choices=["text", "json"], default="text")
    p_val.add_argument("--out", help="Optional output file path.")

    p_demo = sub.add_parser("demo", help="Validate built-in Unitree B2 Mid-360 + RealSense + IMU demo TF tree.")
    p_demo.add_argument("--format", choices=["text", "json"], default="text")
    p_demo.add_argument("--out", help="Optional output file path.")
    return parser


def _emit(payload: str, out_path: Optional[str]) -> None:
    if out_path:
        dest = Path(out_path)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(payload + "\n", encoding="utf-8")
    else:
        print(payload)


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    try:
        if args.command == "demo":
            report = validate_extrinsics_json_text(build_demo_extrinsics_json())
            strict_fail = False
        else:
            kwargs = {
                "max_mount_radius_m": args.max_radius_m,
                "min_sensor_clearance_m": args.min_clearance_m,
            }
            if Path(args.input).suffix.lower() in {".urdf", ".xml"}:
                kwargs["root_frame"] = args.root_frame
            report = validate_extrinsics_file(args.input, **kwargs)
            strict_fail = bool(args.strict and report.status == "WARN")
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    output = json.dumps(report.to_dict(), indent=2, ensure_ascii=False) if args.format == "json" else report.to_text()
    _emit(output, getattr(args, "out", None))

    if report.status == "REJECT" or strict_fail:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
