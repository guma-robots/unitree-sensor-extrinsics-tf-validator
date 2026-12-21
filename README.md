# Unitree Sensor Extrinsics & TF Tree Validator (`unitree-sensor-extrinsics-tf-validator`)

<!-- JIFUBAO_TOP_DESK:START -->
> **Direct Hardware & Engineering Desk**: WhatsApp [**`+86 199 0379 9558`**](https://wa.me/8619903799558) | [**Direct Quote & Email Desk**](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator) | CN `400-160-6010` / Used `400-110-1606`
> **New Unitree Export & Event Rental (EXW-DDP, custom quote)**: [**goomrobot.com Wholesale Quote**](https://goomrobot.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator) | [**Event Rental**](https://goomrobot.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator) *(H1-2/H2/H2-X research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export**: [**JiFuBao (`robotandpet.com`) 48-Pt Video Inspection**](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator) | [**Unitree Stock Guide**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator)
> **Custom Dev & Shanghai Showroom**: [**LiDAR / Camera Extrinsics & Showroom Nav Dev**](https://www.lllrobots.com/studio.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator) | [**Book Shanghai Showroom Visit**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-sensor-extrinsics-tf-validator)

| Quick Spec | Verified Engineering Scope |
|---|---|
| **Target Hardware** | Unitree G1 / Go2 / B2 multi-sensor ROS 2 rigs *(B2/B2-W standard IP67 != B2-Ex)* |
| **Core Stack** | ROS 2 TF tree, quaternion norm & static extrinsics validator |
| **Local Verification** | `python3 -m unittest discover -s tests` |
<!-- JIFUBAO_TOP_DESK:END -->

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python 3.9+](https://img.shields.io/badge/Python-3.9%2B-blue.svg)](pyproject.toml)
[![Zero Dependencies](https://img.shields.io/badge/Dependencies-0_(stdlib_only)-teal.svg)](pyproject.toml)
[![Unit Tests](https://img.shields.io/badge/Unit_Tests-12%2F12_Passing-brightgreen.svg)](tests/test_extrinsics_validator.py)

**[中文文档](README_zh.md) · [Bilingual SO(3) & TF Gate Spec](docs/EXTRINSICS_GATES_ZH_EN.md) · [Interactive Project Page](https://guma-robots.github.io/unitree-sensor-extrinsics-tf-validator/)**

A pure-Python, zero-dependency static CLI built for Unitree `Go2 / B2 / G1 / R1` perception, LIO/VIO, and SLAM engineers. Validate camera-LiDAR-IMU extrinsic `JSON` or `URDF` TF graphs offline before running calibration pipelines or field deployments: verify quaternion normalization, `SO(3)` rotation matrix orthogonality and proper handedness (`det = +1`), sensor mounting envelope and clearance, and acyclic `base_link` reachability.


<!-- R49_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_studio_nav_mapping_loop.webp" alt="Unitree LiDAR and camera TF calibration 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://robotandpet.com/api/v1/assets/real-shots/go2-edu-bj-front.webp" alt="Unitree Go2 EDU sensor alignment check"><br><sub><strong>Export, Duty &amp; 48-Pt Used Guides</strong> · <a href="https://robotandpet.com/en/guides/eu-ce-vat-ddp-robot-import.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator">EU CE/DDP Guide</a> · <a href="https://robotandpet.com/guides/faq.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator">中文 FAQ</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/unitree-sensor-extrinsics-tf-validator.git &amp;&amp; cd unitree-sensor-extrinsics-tf-validator &amp;&amp; PYTHONPATH=src python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator"><strong>DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/guides/brand-unitree.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-sensor-extrinsics-tf-validator"><strong>JiFuBao Unitree 48-Pt Guide</strong></a></p>
</div>
<!-- R49_2026_VISUAL_HERO:END -->
## Extrinsic Verification Gates

| Check Dimension | Verification Rule | Failure Behavior |
|---|---|---|
| Quaternion Norm (`[qx, qy, qz, qw]`) | `\|\|q\|\| - 1.0 <= 1e-3` | `REJECT` (`exit 1`) |
| `SO(3)` Rotation Matrix (`3x3`) | `\|\|R^T R - I\|\|_F <= 1e-3` and `\|det(R) - 1.0\| <= 1e-3` | `REJECT` (`exit 1`) |
| Mounting Envelope & Sensor Clearance | Lever arm `<= 1.5 m`; co-parent sensor spacing `>= 15.0 mm` | `REJECT` (`exit 1`) |
| Acyclic DAG & Root Reachability | No self-loops, multi-parent forks, root cycles, or unreachable frames | `REJECT` (`exit 1`) |
| Fail-Closed Parsing & IMU Hint | Rejects `NaN`/`Inf`; emits `WARN` when no IMU frame is present | `ERROR` (`exit 2`) / `WARN` |

## Quick Start

Run directly with Python 3.9+ standard library only:

```bash
git clone https://github.com/guma-robots/unitree-sensor-extrinsics-tf-validator.git
cd unitree-sensor-extrinsics-tf-validator
PYTHONPATH=src python -m unitree_extrinsics_validator.cli demo
```

Validate the bundled passing head sensor suite vs. the failing reflection/disconnected sample:

```bash
PYTHONPATH=src python -m unitree_extrinsics_validator.cli validate --input examples/b2_lidar_cam_imu_valid.json
PYTHONPATH=src python -m unitree_extrinsics_validator.cli validate --input examples/broken_tf_reflection_reject.json --format json
```

Run the 12-case unit test suite (`unittest` or `pytest`):

```bash
PYTHONPATH=src python -B -m unittest discover -s tests -v
```

## GUMA Robots Engineering & Pre-Owned Hardware Portal

This repository contains 100% standalone open-source MIT calibration tooling. For offline fleet configuration previews, motion demos, DAQ inspection, or tested pre-owned Unitree units:

| Workbench / Resource | Purpose | Access |
|---|---|---|
| Robots Studio (No-Login Web Demo) | Offline Unitree rig & scene preview | [www.lllrobots.com/studio-demo/](https://www.lllrobots.com/studio-demo/) |
| Motion Studio (No-Login Web Demo) | Browser motion preview & choreography check | [www.lllrobots.com/motion-demo/](https://www.lllrobots.com/motion-demo/) |
| DAQ Center (No-Login Web Demo) | Multi-sensor telemetry & episode audit portal | [www.lllrobots.com/daq-demo/](https://www.lllrobots.com/daq-demo/) |
| GUMA Robots Global Site | Unitree Go2 / B2 / G1 / R1 / H2 integration & export | [goomrobot.com](https://goomrobot.com/) |
| JiFuBao (Guangzhou Xiawa Tech) | 48-point used robot inspection & 212-SKU live pricing index | [robsbao.com](https://robsbao.com/) |
| Sim2Real Preflight Dataset | Public Unitree deployment preflight benchmark on Hugging Face | [zbr/unitree-sim2real-preflight-bench](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) |

## Contact & Maintainers

Maintained by GUMA Robots Engineering (Shanghai GUMA Robots Co., Ltd. / Guangzhou Xiawa Technology Co., Ltd.):
1. Email (China / Global): `hi@lllrobots.com` · `hello@info.robotandpet.com`
2. Phone / WhatsApp: `400-160-6010` (GUMA Robots) · `400-110-1606` (JiFuBao) · `+86 199 0379 9558`
3. Security & edge-case reports: see [SECURITY.md](SECURITY.md)
