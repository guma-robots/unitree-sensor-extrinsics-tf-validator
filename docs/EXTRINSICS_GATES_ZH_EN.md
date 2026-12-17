# Sensor Extrinsics & TF Gate Specification (ZH / EN)

Static verification rules enforced by `unitree-extrinsics-validate` (`v1.0.0`).

## 1. Quaternion Normalization & SO(3) Checks / 四元数与 SO(3) 正交校验

1. Quaternion `[qx, qy, qz, qw]` must satisfy `|norm(q) - 1.0| <= quat_tol` (`1e-3`).
2. `3x3` rotation matrices (or quaternion/RPY-derived matrices) must satisfy Frobenius orthogonality `||R^T R - I||_F <= 1e-3` and proper rotation determinant `|det(R) - 1.0| <= 1e-3`, rejecting left-handed reflections (`det = -1`).

## 2. Mounting Envelope & Sensor Clearance / 安装包络与干涉间隙

1. Each transform translation norm `||xyz||_2` must remain `<= max_mount_radius_m` (`1.5 m` default).
2. Any two sensor frames sharing the same parent link must maintain Euclidean spacing `>= min_sensor_clearance_m` (`0.015 m` default).

## 3. DAG Topology & Root Reachability / 无环拓扑与根可达性

1. Rejects empty transforms, empty frame names, self-loops (`parent == child`), root re-attachment (`child == root_frame`), multi-parent cycles, and frames unreachable via BFS from `root_frame` (`base_link`).
