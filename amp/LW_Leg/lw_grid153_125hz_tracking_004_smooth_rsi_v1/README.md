# LW 双足 CommandAMP 004 · 脚掌 2.0 参考状态初始化

本库采用 lw_rsi_v1 格式。请仅与同级的 [AMP 库](../lw_grid153_125hz_tracking_004_smooth/) 配对。两者有相同的 153 档指令、109,353 帧、相位和 MotionWeight。[manifest.json](manifest.json) 按文件记录哈希、指令、帧数及来源索引。

## 训练端使用

先按目标速度选择专家片段，再用清单里的 file 和 amp_file 配对。在同一片段中，RSI 的第 i 帧对应 AMP 的 Frames[i]。采样间隔为 0.02 s，运动采用 Clamp，静站采用 Wrap。零指令只导出末段 41 帧。运动的步态周期为 0.8 s，相位时钟使用原片段时间。

在本目录执行以下示例可读取一档并抽取一帧。示例不规定训练时的采样分布。

```python
import json
from pathlib import Path
import numpy as np

index = json.loads(Path("manifest.json").read_text())
item = next(row for row in index["trajectories"] if row["command"] == [0.5, 0, 0])
with np.load(item["file"], allow_pickle=False) as data:
    i = int(np.random.default_rng(42).integers(item["frames"]))
    fields = ("root_pos", "root_quat", "root_lin_vel", "root_ang_vel", "joint_pos", "joint_vel")
    state = {key: data[key][i].copy() for key in fields}
    print(item["amp_file"], i, data["JointNames"].tolist(), data["foot_contact"][i])
```

| 每帧数组 | 约定 |
|---|---|
| time、source_time、source_index | 片段时间、原始时间与原始零基行索引，时间单位 s |
| root_pos、root_quat | 世界系下 base_link 原点与姿态，Z 向上，四元数 wxyz，从连杆转到世界 |
| root_lin_vel、root_ang_vel | 世界系基座原点线速度与角速度，m/s 和 rad/s |
| joint_pos、joint_vel | 8 个关节绝对位置与速度，顺序见 JointNames，单位 rad、rad/s |
| foot_pos、foot_quat、foot_lin_vel、foot_ang_vel | 左、右 foot_link 的世界系状态 |
| foot_contact、foot_contact_force | 原始 OCS2 计划接触布尔值，以及同侧趾跟点合力，世界系，N |
| foot_clearance、ground_height | 脚掌碰撞网格最低点的有符号净空和地面高度，m |
| com_pos、com_vel | 机器人质心的世界系位置与速度 |
| joint_torque、inverse_dynamics_residual | 逆动力学估算关节力矩与六维浮基广义残差 |

载入关节时按名称映射。joint_pos 已含标称站姿。训练环境若包含轮关节，需单独初始化两轮。若进行航向随机化，世界系姿态、位置和速度应作一致变换。基座速度的参考点为 base_link 原点。若接口要求质心速度，需按对应刚体的质心偏置换算。

## 核验

从 437,753 行 200 Hz 求解记录中按照对应区间每 4 行取一帧，保留原始状态和计划接触。使用求解时的固定轮模型恢复全部 109,353 帧，重建 28 维 AMP 的最大绝对误差小于 2.67 × 10⁻¹⁵。另用锁轮的上游模型与 MuJoCo 正运动学抽检 3,594 帧。检查仅覆盖参考运动学、数据一致性和逆动力学估计，未执行动力学积分、PD 跟踪或策略训练。

[逐档统计](rsi_statistics.csv) · [完整核验](rsi_verification.json) · [支撑足几何复核](stance_review.md) · [最低点明细](stance_004_details.csv)

计划支撑足共有 135,762 个样本，足底碰撞网格最低点低于 −5 mm 的有 2,015 个，最深为 −6.535 mm。约 81.2% 集中在后退 0.6 至 0.8 m/s。MuJoCo 的 3,594 帧抽查中有 2 个计划支撑足样本未接触地面，448 个计划摆动足样本与地面接触，详见核验记录的 floor_diagnostics。两个几何统计的口径不同。

在本目录运行以下命令可复核校验清单和归档配对。第二步需要 Python、NumPy、SciPy 和 Pinocchio。

```bash
sha256sum --quiet -c SHA256SUMS
python3 -B tools/verify_amp_rsi.py --published-only --source ../lw_grid153_125hz_tracking_004_smooth --package .
```

归档保留原始生成结果中的全部 TXT 和 NPZ，逐文件字节一致。清单和工具绑定本次归档的文件范围。需要重新导出或重新核对原始求解状态时，可在 004 AMP 目录的副本中接入完整的 004 `rollouts/`，再按脚本帮助运行。生成端的求解记录和完整 MuJoCo 场景单独保存。
