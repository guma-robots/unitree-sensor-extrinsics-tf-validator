# 宇树传感器外参 TF 树与 SO(3) 正交静态校验工具 (`unitree-sensor-extrinsics-tf-validator`)

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python 3.9+](https://img.shields.io/badge/Python-3.9%2B-blue.svg)](pyproject.toml)
[![Zero Dependencies](https://img.shields.io/badge/Dependencies-0_(stdlib_only)-teal.svg)](pyproject.toml)
[![Unit Tests](https://img.shields.io/badge/Unit_Tests-12%2F12_Passing-brightgreen.svg)](tests/test_extrinsics_validator.py)

**[English README](README.md) · [中英双语外参闸门规范](docs/EXTRINSICS_GATES_ZH_EN.md) · [在线项目页](https://guma-robots.github.io/unitree-sensor-extrinsics-tf-validator/)**

零第三方依赖的纯 Python 命令行工具，面向宇树 `Go2 / B2 / G1 / R1` 感知、LIO/VIO 与 SLAM 工程师。离线读取相机-LiDAR-IMU 外参 `JSON` 或 `URDF` TF 描述，在启动建图或真机部署前直接校验四元数归一化、`3x3` 旋转矩阵正交性与右手系行列式（`det = +1`）、传感安装包络与物理防干涉间距，以及从 `base_link` 出发的无环 DAG 可达性。

## 静态外参校验闸门

| 检查维度 | 判定标准 | 拦截动作 |
|---|---|---|
| 四元数归一化（`[qx, qy, qz, qw]`） | `\|\|q\|\| - 1.0 <= 1e-3` | `REJECT`（退出码 `1`） |
| `SO(3)` 旋转矩阵正交与行列式 | `\|\|R^T R - I\|\|_F <= 1e-3` 且 `\|det(R) - 1.0\| <= 1e-3`（拦截镜像 `det=-1`） | `REJECT`（退出码 `1`） |
| 安装包络与同父节点间距 | 单臂平动模长 `<= 1.5 m`；同父坐标系传感器间距 `>= 15.0 mm` | `REJECT`（退出码 `1`） |
| 无环树拓扑与根可达性 | 严禁自环、多父节点分叉、根节点入环或断链孤岛坐标系 | `REJECT`（退出码 `1`） |
| 数值完整性与 IMU 提醒 | 拦截 `NaN` / `Inf`（退出码 `2`）；缺少 IMU 坐标系时发出 `WARN` | `ERROR`（`2`）/ `WARN` |

## 快速上手

只需 Python 3.9+ 标准库即可直接运行：

```bash
git clone https://github.com/guma-robots/unitree-sensor-extrinsics-tf-validator.git
cd unitree-sensor-extrinsics-tf-validator
PYTHONPATH=src python -m unitree_extrinsics_validator.cli demo
```

分别实测仓库自带的合格外参套件与镜像行列式/断链故障样本：

```bash
PYTHONPATH=src python -m unitree_extrinsics_validator.cli validate --input examples/b2_lidar_cam_imu_valid.json
PYTHONPATH=src python -m unitree_extrinsics_validator.cli validate --input examples/broken_tf_reflection_reject.json --format json
```

运行 12 项单元测试：

```bash
PYTHONPATH=src python -B -m unittest discover -s tests -v
```

## 工程平台与二手机型核验入口

本仓库全部代码均为 MIT 开源静态外参核验工具。如需在线体验整机与场景预览、数采核验或评估二手机型，可访问以下官方公开站点：

| 平台入口 | 用途说明 | 链接 |
|---|---|---|
| Robots Studio 免登录演示 | 宇树整机与传感配置在线预览 | [www.lllrobots.com/studio-demo/](https://www.lllrobots.com/studio-demo/) |
| Motion Studio 免登录演示 | 动作序列预览与运动核验 | [www.lllrobots.com/motion-demo/](https://www.lllrobots.com/motion-demo/) |
| DAQ Center 免登录演示 | 遥操与多传感器回合质检台 | [www.lllrobots.com/daq-demo/](https://www.lllrobots.com/daq-demo/) |
| 鼓马机器人出海站 | Unitree Go2 / B2 / G1 / R1 / H2 整机出口与集采 | [goomrobot.com](https://goomrobot.com/) |
| 机复宝（广州夏蛙科技） | 48 项二手具身验机与 212 款实时行情 | [robsbao.com](https://robsbao.com/) |
| Hugging Face 基准数据集 | 公开 Unitree Sim2Real 预检数据集卡 | [zbr/unitree-sim2real-preflight-bench](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) |

## 联系与维护团队

由上海鼓马机器人有限公司 / 广州夏蛙科技有限公司工程团队维护：
1. 官方邮箱：`hi@lllrobots.com` · `hello@info.robotandpet.com`
2. 咨询热线：`400-160-6010`（鼓马机器人） · `400-110-1606`（机复宝） · WhatsApp `+86 199 0379 9558`
3. 安全或外参边界反馈：见 [SECURITY.md](SECURITY.md)
