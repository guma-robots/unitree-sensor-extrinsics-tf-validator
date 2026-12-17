"""Public exports for unitree_extrinsics_validator."""

from typing import List, Optional

from .validator import (
    ExtrinsicsAuditReport,
    build_demo_extrinsics_json,
    validate_extrinsics_dict,
    validate_extrinsics_file,
    validate_extrinsics_json_text,
    validate_urdf_tf_text,
)


def cli_main(argv: Optional[List[str]] = None) -> int:
    from .cli import main

    return main(argv)


__all__ = [
    "ExtrinsicsAuditReport",
    "build_demo_extrinsics_json",
    "cli_main",
    "validate_extrinsics_dict",
    "validate_extrinsics_file",
    "validate_extrinsics_json_text",
    "validate_urdf_tf_text",
]
__version__ = "1.0.0"
