# LW 双足 CommandAMP · 脚掌 2.0 参考状态初始化

本库采用 lw_rsi_v1 格式。请仅与同级的 [AMP 库](../lw_grid153_125hz_tracking_003_foot2_heading_velocity/) 配对。两者有相同的 153 档指令、109,353 帧、相位和 MotionWeight。[manifest.json](manifest.json) 按文件记录哈希、指令、帧数及来源索引。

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

从 437,753 行 200 Hz 求解数据中按步长 4 直接抽取已导出的时间点，未修改接触标签或抬高基座。全部 28 列的逐帧重建最大绝对误差为 2.665e-15。抽样采用种子 153125，覆盖 3,592 个不同帧。

[逐档统计](rsi_statistics.csv) · [完整核验](rsi_verification.json) · [模型、接触与穿地诊断](model_diff.md) · [髋俯仰力矩表](../lw_grid153_125hz_tracking_003_foot2_heading_velocity/hip_pitch_torque_by_command.csv)

计划支撑足中有 203 个样本的脚掌网格净空低于 −5 mm。接触标签与网格几何可能不同，具体分布及抽样复核范围见模型说明。

训练端进入本目录，可使用以下命令校验归档及配对。第二步需要 Python、NumPy、SciPy 和 Pinocchio。

```bash
sha256sum --quiet -c SHA256SUMS
python3 tools/verify_amp_rsi.py --published-only --source ../lw_grid153_125hz_tracking_003_foot2_heading_velocity --package .
```

生成端另保留 200 Hz 求解记录。完整复核还会读取原始状态、接触时序、力和逆动力学输出。导出工具与完整复核所需的原始目录和场景见脚本帮助。上述验证覆盖文件、状态、运动学与逆动力学估计，未进行 PD 跟踪。
