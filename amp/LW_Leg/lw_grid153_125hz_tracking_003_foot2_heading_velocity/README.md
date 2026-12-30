# LW 双足 AMP 专家库 · 脚掌 2.0

本版 153 档均以脚掌 2.0 的质量、惯量及关节限位重新生成 IK 目标并用 OCS2 求解。相对[上一版](../lw_grid153_125hz_tracking_002_heading_velocity/)，保留指令网格、每档时长、相位时刻和 MotionWeight。首轮后有 43 档重新调参。[配套 RSI](../lw_grid153_125hz_tracking_003_foot2_heading_velocity_rsi_v1/) 与本版逐帧对齐。

## 训练输入

仅从本目录的 [motion_amp_expert](motion_amp_expert/) 加载 153 份 JSON 格式的 TXT。每帧独占一行，共 109,353 帧，步长 0.02 s。vx 从 −0.8 到 +0.8 m/s，间隔 0.1 m/s，分别配对 0、±0.10、±0.15、±0.25、±0.35 rad/s 的 wz。vy 指令为 0。

152 条运动轨迹包含完整起步、巡航、制动及双支撑停稳，使用 Clamp。同侧足相邻落地间隔 0.8 s，步态周期频率 1.25 Hz，左右脚交替间隔 0.4 s。零指令为 41 帧的静站 Wrap 片段。文件头给出指令、权重、关节顺序和运动相位。起步至停稳的长度按档位保留。

| Frames 的零基切片 | 含义 | 坐标或单位 |
|---|---|---|
| [0:3] | 基座原点线速度 | 航向系，m/s |
| [3:6] | 基座角速度 | 航向系，rad/s |
| [6:14] | 8 个关节相对 NominalJointPositions 的位置偏移 | rad |
| [14:22] | 8 个关节速度 | rad/s |
| [22:28] | 左右 foot_link 原点在 base_link 下的三维位置 | m |

航向系只跟随 yaw，Z 轴与世界对齐。关节按 hip、thigh、shank、foot 排列，每组先右后左，具体名称见 JointNames。脚轮固定，训练端有独立轮关节时需单独设置。

## 逐档验收

[最终帧测速表](amp_tracking_by_command.csv) 对运动片段取半开区间 [CruiseStart, BrakeStart)，静站取全部帧。逐帧均值与指令之差取绝对值，每档分别要求 vx 和 wz 小于 0.01。vy 和十帧窗口统计用于诊断。

| 检查项 | 结果 |
|---|---|
| 最大纵向误差 | 0.00975487 m/s，指令 [0.4, 0.0, -0.25] |
| 最大偏航误差 | 0.00992592 rad/s，指令 [0.5, 0.0, -0.35] |
| 有符号两脚间距 | 平均 0.418842 m，最小 0.380444 m |
| 站立基座高度 | 0.694875 m，高速时目标最多降低 0.035 m |
| 巡航摆脚峰值 | 0.099678 至 0.099900 m |
| 起停摆脚最低峰值 | 0.056273 m |
| 各检查分段中最大的支撑点水平滑速 RMS | 0.02999174 m/s |
| 完整片段髋俯仰平均绝对估计力矩 | 左 11.879、右 11.836、合并 11.858 N·m |
| 巡航段髋俯仰平均绝对估计力矩 | 左 13.080、右 12.979、合并 13.029 N·m |

步宽使用趾跟中点连线沿机身航向横轴的投影。每步抬脚高度用趾跟两点中较低者的离地峰值，几何检查取 200 Hz。真实 STL 的离地高度和计划接触时刻可能存在偏差，详见配套 RSI 的诊断。髋俯仰对应 left_thigh_joint 与 right_thigh_joint，左右轴向相反。[力矩表](hip_pitch_torque_by_command.csv) 使用同接触模式内差分估计加速度，按 RNEA 扣除接触力贡献后，在 50 Hz 导出时刻等权统计。实机负载和动态跟踪表现需另行验证。

## 模型和复核

模型取自 LW_datasets 提交 68a24f2fa9654d20f0262e67543f08f69eb4c213。随库保存[上游 URDF 与脚掌网格](solver_provenance/foot2/)和[实际求解 URDF](solver_provenance/LW.urdf)。OCS2 固定两轮，保留趾跟点、项目网格路径与基座简化几何，总质量 27.130808086 kg。随库快照用于动力学、运动学与足底几何检查，整机渲染需要项目的其余网格。

- [验收摘要](release_verification.json) 和 [逐档原始指标](report.json) 记录实际 URDF、求解后端、任务配置、原始状态哈希和验收结果。
- [生成器测速记录](tracking_by_command.csv) 比较本轮初解与入选解的生成器巡航指标。[调参记录](frame_tracking_refinement.csv) 对应导出时刻的误差，附实际参数变化。[指令配置](amp_walk_125hz.json) 保留采样权重与档位。
- [高度复核](height_verification.json) 同时覆盖 200 Hz 原始姿态与 50 Hz 导出姿态插值。[运动学检查](kinematics_verification.json) 使用新模型的 MuJoCo 正运动学，未做 PD 跟踪或积分。
- 原始 200 Hz CSV、求解二进制和试算日志留在生成端。归档包括本次训练输入及下列可复核数据。

在本目录运行 `sha256sum -c SHA256SUMS` 验证文件。可在副本中运行 `python3 amp_tracking_by_command.py .` 从 TXT 重建测速表并更新验收摘要。
