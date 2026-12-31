# LW 双足 AMP 专家轨迹 004

[训练数据](motion_amp_expert/) · [配套 RSI](../lw_grid153_125hz_tracking_004_smooth_rsi_v1/) · [对照图](comparison.pdf) · [逐档对比](comparison.csv) · [验收摘要](release_verification.json)

004 覆盖 153 档指令，共 109,353 帧。相对 [003](../lw_grid153_125hz_tracking_003_foot2_heading_velocity/)，152 条运动轨迹已更新，其中 18 条采用先前优化的高速前进轨迹，134 条采用本轮新解。保留原静站、步态周期、接触时序、片段长度、指令和 MotionWeight。各轨迹的来源、任务与模型哈希见 [report.json](report.json)。

## 训练输入

仅从 `motion_amp_expert/` 读取 153 个 JSON 格式的 TXT。按同名文件与帧序号使用 004 的 RSI。纵向指令为 −0.8 至 +0.8 m/s，间隔 0.1 m/s，每档配对 0、±0.10、±0.15、±0.25、±0.35 rad/s。横向指令为 0。运动片段覆盖起步、巡航、制动与停稳，采用 Clamp。零指令采用末段 41 帧静站，使用 Wrap。同侧脚步态周期为 0.80 s。

每帧间隔 0.02 s。原始 200 Hz 状态在对应区间内每 4 行取一帧，未做后处理滤波。关节顺序和零位分别见 JointNames 和 NominalJointPositions。航向系跟随基座 yaw，Z 轴竖直向上。

| Frames 零基切片 | 物理量 | 单位 |
|---|---|---|
| [0:3] | 航向系基座原点线速度 | m/s |
| [3:6] | 航向系基座角速度 | rad/s |
| [6:14] | 八个关节相对零位的角度 | rad |
| [14:22] | 八个关节的速度 | rad/s |
| [22:28] | 左、右 foot_link 原点在基座系的位置 | m |

## 与 003 对照

各条运动轨迹取半开区间 `[CruiseStart, BrakeStart)`，在 50 Hz 下按帧合并。关节速度差是同一关节相邻两帧的速度差，包含进入巡航时的第一步。合成倾角 RMS 由原始姿态的俯仰角与滚转角平方和的均值开方得到。下表四项指标在 152 个运动指令中均逐档降低。

| 巡航指标 | 003 | 004 |
|---|---:|---:|
| 纵向速度 RMSE（m/s） | 0.1315 | 0.1066 |
| 转向速度 RMSE（rad/s） | 0.2855 | 0.1110 |
| 合成倾角 RMS（°） | 2.4183 | 1.5325 |
| 关节速度差 RMS（rad/s） | 1.0691 | 0.9073 |

[逐档测速](amp_tracking_by_command.csv) 覆盖静站全部帧和运动巡航帧。各档 50 Hz 纵向和转向平均误差绝对值最大分别为 0.008964 m/s 和 0.008189 rad/s。计入起停目标曲线后，全程转向误差峰值在 50 Hz 为 0.9790 rad/s，在 200 Hz 为 1.4981 rad/s。200 Hz 下有 39 档共 453 个点超过 1 rad/s，均不连续。详见 [双频统计](metrics.csv) 和 [汇总](summary.json)。

## 复核范围

[固定轮模型](solver_provenance/LW.urdf) 与[上游模型和脚掌网格](solver_provenance/foot2/) 沿用脚掌 2.0。最小步宽 0.380122 m，最大基座高度偏差 0.019876 m，最大分段足滑 RMS 0.029565 m/s。最大估计力矩 119.84 N·m。逆动力学仅在同一接触模式内差分。已做正运动学与回放插值检查，未做 PD 动力学跟踪、训练或实机验证。

004 中计划支撑足的碰撞网格低于地面 5 mm 以上的样本为 2,015 个，占 1.484%，003 中为 203 个。使用 RSI 初始化时请关注高速后退档位。详见[同帧几何复核](../lw_grid153_125hz_tracking_004_smooth_rsi_v1/stance_review.md)。

在本目录执行 `sha256sum -c --quiet SHA256SUMS` 复核归档。重新计算测速表时可在副本中执行 `python3 amp_tracking_by_command.py .`。原始 200 Hz CSV、回放文件、求解器与试算日志保留在生成端。[来源记录](solver_provenance/generation.json) 收录完整生成包的校验清单哈希。归档使用独立的文件清单和对应的 RSI 核验工具。
