"""Zero-dependency camera-LiDAR-IMU extrinsic TF tree, quaternion & SO(3) validator."""

from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple
import xml.etree.ElementTree as ET


@dataclass
class ExtrinsicsAuditReport:
    rig_name: str
    root_frame: str
    frame_count: int
    edge_count: int
    reachable_frames: int
    quaternion_failures: int
    so3_failures: int
    envelope_or_clearance_failures: int
    topology_errors: int
    status: str  # PASS | WARN | REJECT
    warnings: List[str] = field(default_factory=list)
    reject_reasons: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def to_text(self) -> str:
        lines = [
            f"Unitree Sensor Extrinsics TF Audit [{self.status}]",
            f"  Rig / Root Frame : {self.rig_name} | root={self.root_frame} | frames={self.frame_count} (reachable={self.reachable_frames}) | edges={self.edge_count}",
            f"  Defect Counters  : quat={self.quaternion_failures}, so3={self.so3_failures}, envelope={self.envelope_or_clearance_failures}, topology={self.topology_errors}",
        ]
        for w in self.warnings:
            lines.append(f"  [WARN]   {w}")
        for r in self.reject_reasons:
            lines.append(f"  [REJECT] {r}")
        return "\n".join(lines)


def _finite_float(val: Any, context: str) -> float:
    try:
        f = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{context}: expected finite number, got '{val}'.") from exc
    if not math.isfinite(f):
        raise ValueError(f"{context}: non-finite NaN/Inf value (fail-closed).")
    return f


def _parse_vec(raw: Any, length: int, context: str) -> List[float]:
    if isinstance(raw, str):
        parts = raw.strip().split()
        if len(parts) != length:
            raise ValueError(f"{context}: expected {length} floats, got {len(parts)}.")
        return [_finite_float(p, f"{context}[{i}]") for i, p in enumerate(parts)]
    if isinstance(raw, (list, tuple)) and len(raw) == length:
        return [_finite_float(v, f"{context}[{i}]") for i, v in enumerate(raw)]
    raise ValueError(f"{context}: expected sequence or whitespace string of length {length}.")


def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> List[List[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> List[List[float]]:
    return [
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ]


def _check_so3(R: Sequence[Sequence[float]], tol: float) -> Optional[str]:
    # Orthogonality error ||R^T R - I||_F
    frob_sq = 0.0
    for i in range(3):
        for j in range(3):
            dot = R[0][i] * R[0][j] + R[1][i] * R[1][j] + R[2][i] * R[2][j]
            target = 1.0 if i == j else 0.0
            diff = dot - target
            frob_sq += diff * diff
    ortho_err = math.sqrt(frob_sq)
    if ortho_err > tol:
        return f"orthogonality error ||R^T R - I||_F={ortho_err:.3e} > {tol:.1e}"
    det = (
        R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
        - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
        + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0])
    )
    if abs(det - 1.0) > tol:
        return f"determinant={det:.6f} != +1 (proper rotation violated)"
    return None


def _evaluate_edges(
    rig_name: str,
    root_frame: str,
    edges: List[Dict[str, Any]],
    *,
    max_mount_radius_m: float = 1.5,
    min_sensor_clearance_m: float = 0.015,
    quat_tol: float = 1e-3,
    so3_tol: float = 1e-3,
) -> ExtrinsicsAuditReport:
    if not edges:
        raise ValueError("Extrinsic TF graph defines 0 edges.")

    warnings: List[str] = []
    rejects: List[str] = []
    quat_failures = 0
    so3_failures = 0
    env_failures = 0
    topo_errors = 0

    frames: Set[str] = {root_frame}
    children_map: Dict[str, List[str]] = {}
    seen_child: Set[str] = set()
    sensor_positions: Dict[str, Tuple[str, Tuple[float, float, float]]] = {}

    for idx, edge in enumerate(edges):
        parent = str(edge.get("parent") or "").strip()
        child = str(edge.get("child") or "").strip()
        if not parent or not child:
            topo_errors += 1
            rejects.append(f"Edge[{idx}] missing non-empty parent or child frame.")
            continue
        frames.add(parent)
        frames.add(child)

        if parent == child:
            topo_errors += 1
            rejects.append(f"Self-loop TF edge '{parent} -> {child}'.")
        elif child == root_frame:
            topo_errors += 1
            rejects.append(f"Root frame '{root_frame}' cannot appear as child of '{parent}'.")
        elif child in seen_child:
            topo_errors += 1
            rejects.append(f"Frame '{child}' has multiple parent transforms (DAG tree violated).")
        else:
            seen_child.add(child)
            children_map.setdefault(parent, []).append(child)

        xyz = _parse_vec(edge.get("xyz", [0.0, 0.0, 0.0]), 3, f"{parent}->{child}.xyz")
        radius = math.sqrt(xyz[0] ** 2 + xyz[1] ** 2 + xyz[2] ** 2)
        if radius > max_mount_radius_m:
            env_failures += 1
            rejects.append(
                f"Transform '{parent} -> {child}' translation norm {radius:.3f} m exceeds mounting envelope {max_mount_radius_m:.2f} m."
            )
        if edge.get("is_sensor", False) or any(k in child.lower() for k in ("cam", "lidar", "imu", "radar", "realsense")):
            sensor_positions[child] = (parent, (xyz[0], xyz[1], xyz[2]))

        R_mat: Optional[List[List[float]]] = None
        if "quat" in edge and edge["quat"] is not None:
            q = _parse_vec(edge["quat"], 4, f"{parent}->{child}.quat")
            norm = math.sqrt(sum(v * v for v in q))
            if abs(norm - 1.0) > quat_tol:
                quat_failures += 1
                rejects.append(f"Transform '{parent} -> {child}' quaternion norm={norm:.6f} != 1.0 (tol={quat_tol}).")
            if norm > 0.0:
                R_mat = _quat_to_matrix(q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm)
        if "rotation_matrix" in edge and edge["rotation_matrix"] is not None:
            raw_m = edge["rotation_matrix"]
            if not (isinstance(raw_m, list) and len(raw_m) == 3):
                raise ValueError(f"{parent}->{child}.rotation_matrix must be 3x3 list.")
            R_mat = [_parse_vec(raw_m[r], 3, f"{parent}->{child}.rotation_matrix[{r}]") for r in range(3)]
        elif R_mat is None and "rpy" in edge and edge["rpy"] is not None:
            rpy = _parse_vec(edge["rpy"], 3, f"{parent}->{child}.rpy")
            R_mat = _rpy_to_matrix(rpy[0], rpy[1], rpy[2])

        if R_mat is not None:
            err = _check_so3(R_mat, so3_tol)
            if err:
                so3_failures += 1
                rejects.append(f"Transform '{parent} -> {child}' invalid SO(3): {err}.")

    # Check sensor-to-sensor physical mounting interference under same parent frame
    s_names = sorted(sensor_positions.keys())
    for i in range(len(s_names)):
        for j in range(i + 1, len(s_names)):
            s1, s2 = s_names[i], s_names[j]
            p1, pos1 = sensor_positions[s1]
            p2, pos2 = sensor_positions[s2]
            if p1 == p2:
                dist = math.dist(pos1, pos2)
                if dist < min_sensor_clearance_m:
                    env_failures += 1
                    rejects.append(
                        f"Sensors '{s1}' and '{s2}' under '{p1}' overlap (distance {dist*1000:.1f} mm < {min_sensor_clearance_m*1000:.1f} mm clearance)."
                    )

    # BFS reachability from root_frame
    visited: Set[str] = {root_frame}
    q_bfs: deque[str] = deque([root_frame])
    while q_bfs:
        cur = q_bfs.popleft()
        for nxt in children_map.get(cur, []):
            if nxt not in visited:
                visited.add(nxt)
                q_bfs.append(nxt)

    unreachable = sorted(frames - visited)
    if unreachable:
        topo_errors += 1
        rejects.append(f"Unreachable frame(s) from root '{root_frame}': {unreachable}.")

    if "imu" not in " ".join(frames).lower():
        warnings.append("No IMU frame detected in TF graph; VIO/LIO calibration usually expects an imu_link.")

    status = "REJECT" if rejects else ("WARN" if warnings else "PASS")
    return ExtrinsicsAuditReport(
        rig_name=rig_name,
        root_frame=root_frame,
        frame_count=len(frames),
        edge_count=len(edges),
        reachable_frames=len(visited),
        quaternion_failures=quat_failures,
        so3_failures=so3_failures,
        envelope_or_clearance_failures=env_failures,
        topology_errors=topo_errors,
        status=status,
        warnings=warnings,
        reject_reasons=rejects,
    )


def validate_extrinsics_dict(data: Dict[str, Any], **kwargs: Any) -> ExtrinsicsAuditReport:
    if not isinstance(data, dict):
        raise ValueError("Root JSON must be an object.")
    rig_name = str(data.get("rig_name") or "unitree_sensor_rig").strip()
    root_frame = str(data.get("root_frame") or "base_link").strip()
    raw_edges = data.get("transforms")
    if not isinstance(raw_edges, list):
        raise ValueError("Expected 'transforms' list in extrinsic JSON.")
    return _evaluate_edges(rig_name, root_frame, raw_edges, **kwargs)


def validate_extrinsics_json_text(text: str, **kwargs: Any) -> ExtrinsicsAuditReport:
    try:
        obj = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f"Malformed extrinsics JSON: {exc}") from exc
    return validate_extrinsics_dict(obj, **kwargs)


def validate_urdf_tf_text(xml_text: str, *, root_frame: str = "base_link", **kwargs: Any) -> ExtrinsicsAuditReport:
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise ValueError(f"Malformed URDF XML: {exc}") from exc
    if root.tag != "robot":
        raise ValueError(f"Expected <robot> root tag, got <{root.tag}>.")
    rig_name = root.attrib.get("name", "").strip() or "unitree_urdf_tf"
    edges: List[Dict[str, Any]] = []
    for j in root.findall("joint"):
        p_el = j.find("parent")
        c_el = j.find("child")
        o_el = j.find("origin")
        pname = p_el.attrib.get("link", "").strip() if p_el is not None else ""
        cname = c_el.attrib.get("link", "").strip() if c_el is not None else ""
        xyz = o_el.attrib.get("xyz", "0 0 0") if o_el is not None else "0 0 0"
        rpy = o_el.attrib.get("rpy", "0 0 0") if o_el is not None else "0 0 0"
        edges.append({"parent": pname, "child": cname, "xyz": xyz, "rpy": rpy})
    return _evaluate_edges(rig_name, root_frame, edges, **kwargs)


def validate_extrinsics_file(path: str | Path, **kwargs: Any) -> ExtrinsicsAuditReport:
    p = Path(path)
    text = p.read_text(encoding="utf-8")
    if p.suffix.lower() in {".urdf", ".xml"}:
        return validate_urdf_tf_text(text, **kwargs)
    return validate_extrinsics_json_text(text, **kwargs)


def build_demo_extrinsics_json() -> str:
    """Return a clean Unitree Go2 / B2 head sensor rig TF tree (LiDAR + IMU + Stereo Cam)."""
    demo = {
        "rig_name": "unitree_b2_mid360_realsense_imu_demo",
        "root_frame": "base_link",
        "transforms": [
            {
                "parent": "base_link",
                "child": "imu_link",
                "xyz": [0.02, 0.0, 0.04],
                "quat": [0.0, 0.0, 0.0, 1.0],
                "is_sensor": True,
            },
            {
                "parent": "base_link",
                "child": "lidar_head_link",
                "xyz": [0.31, 0.0, 0.19],
                "quat": [0.0, 0.130526, 0.0, 0.991445],
                "is_sensor": True,
            },
            {
                "parent": "lidar_head_link",
                "child": "cam_front_optical_link",
                "xyz": [0.065, 0.017, -0.055],
                "quat": [-0.5, 0.5, -0.5, 0.5],
                "is_sensor": True,
            },
        ],
    }
    return json.dumps(demo, indent=2) + "\n"
