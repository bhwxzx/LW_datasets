# LW CommandAMP 参考状态初始化补充包 v1

与 `lw_grid153_125hz_tracking_002_heading_velocity` 一一配对。原库保留判别器的 28 维观测，本包保存对应时刻的机器人状态。每个 `motion_amp_expert/motion_*.txt` 在 `motion_rsi/` 下对应一个同名 `.npz`。同一文件的同一帧号表示同一时刻，帧号从 0 开始。

- [索引与来源哈希](manifest.json)覆盖 17 × 9 个速度组合，共 152 条完整运动轨迹和 1 条静站轨迹，合计 109,353 帧。
- [验收报告](rsi_verification.json)记录全库误差、最差轨迹与帧号、接触诊断、抽样索引和模型版本。[逐档统计](rsi_statistics.csv)每条轨迹一行。
- [模型差异](model_diff.md)说明原求解模型和新版生成模型的用途。[导出脚本](tools/export_amp_rsi.py)和[独立验收脚本](tools/verify_amp_rsi.py)随包附上。
- 训练端读取 NPZ 只需要 NumPy。完整复算需要生成端保留的 `rollouts/`、`solver_provenance/` 与其他原始记录。公开给训练端的 AMP 文本本身不能还原这些原始状态。

## 读取一条轨迹并随机取一帧

在本补充包目录内运行。示例按给定的速度档选取文件，从完整时段均匀取一帧。训练端可独立决定速度匹配、相位和采样概率。

```python
from pathlib import Path
import json
import hashlib
import numpy as np

root = Path(".")
manifest = json.loads((root / "manifest.json").read_text())
clip = next(c for c in manifest["trajectories"] if c["command"] == [0.4, 0.0, 0.0])
path = root / clip["file"]
assert hashlib.sha256(path.read_bytes()).hexdigest() == clip["sha256"]
rng = np.random.default_rng(42)
with np.load(path, allow_pickle=False) as data:
    i = int(rng.integers(len(data["time"])))
    names = data["JointNames"].tolist()
    keys = ("root_pos", "root_quat", "root_lin_vel", "root_ang_vel", "joint_pos", "joint_vel")
    state = {k: data[k][i].copy() for k in keys}
    print(clip["amp_file"], i, data["time"][i], data["foot_contact"][i])
    print(names, state)
```

按 `JointNames` 匹配目标模型。关节角已经是绝对值。基座状态作用于 `base_link` 原点。若目标接口要求刚体质心速度，使用 `v_com = v_origin + ω × (R r_com)`，其中 `r_com` 来自目标模型的基座惯性原点。包内 `com_vel` 是整机质心速度。活动轮的位姿和速度没有原始记录。

## 数组和约定

`T` 为本轨迹帧数。连续量使用 float64，`source_index` 为 int64，`foot_contact` 为 bool。元数据为数值、布尔值或 Unicode 数组。世界系 Z 轴向上。基座和两足均保留世界位置及完整航向。四元数均按 wxyz 表示连杆系到世界系的旋转，单位化并沿时间保持相邻帧内积非负。

| 键 | 形状 | 含义 |
|---|---|---|
| `time` | [T] | 从当前片段首帧开始的时间，s |
| `source_time`、`source_index` | [T] | 原始时间，s，以及 200 Hz CSV 数据行号，不计表头 |
| `root_pos`、`root_quat` | [T,3]、[T,4] | 基座原点世界位置，m，及姿态 |
| `root_lin_vel`、`root_ang_vel` | [T,3] | 基座原点世界线速度，m/s，及世界物理角速度，rad/s |
| `joint_pos`、`joint_vel` | [T,8] | 绝对关节角，rad，及关节速度，rad/s |
| `foot_pos`、`foot_quat` | [T,2,3]、[T,2,4] | 足连杆原点世界位置，m，及姿态 |
| `foot_lin_vel`、`foot_ang_vel` | [T,2,3] | 足连杆原点世界线速度，m/s，及世界角速度，rad/s |
| `foot_contact` | [T,2] | OCS2 求解轨迹的计划支撑状态，来自 `modeSchedule_.modeAtTime(t + 1e-7)`，左脚掩码 2、右脚掩码 1 |
| `ground_height` | [T] | 求解器平地参考面世界高度 0 m |
| `foot_clearance` | [T,2] | 实际碰撞 STL 的世界最低点减参考面高度，m。负值表示穿透 |
| `foot_contact_force` | [T,2,3] | OCS2 世界系趾跟接触力向量之和，N，原始顺序为左趾、右趾、左跟、右跟 |
| `joint_torque` | [T,8] | 原模型逆动力学估计关节力矩，N·m |
| `inverse_dynamics_residual` | [T,6] | 浮动基座广义残差，前三项为平移广义力 N，后三项为 ZYX 欧拉角对应的广义力矩 N·m |
| `com_pos`、`com_vel` | [T,3] | 原模型整机质心的世界位置，m，及速度，m/s |

`JointNames` 依次为 right_hip_joint、left_hip_joint、right_thigh_joint、left_thigh_joint、right_shank_joint、left_shank_joint、right_foot_joint、left_foot_joint。`FootNames` 依次为 left_foot_link、right_foot_link。逐帧满足 `joint_pos - NominalJointPositions = Frames[6:14]`。没有附加时钟相位。

保留 `Command`、`FrameDuration`、`ClipType`、`LoopMode`、`MotionWeight`、`NominalJointPositions` 和循环偏移设置。`Command` 依次为 vx、vy（m/s）和 wz（rad/s）。运动轨迹含 `WalkStart`、`CruiseStart`、`BrakeStart`、`WalkStop`、`StridePeriod`，单位均为 s。起步、巡航、制动和停稳均保留。静站为 Wrap，省略五个运动阶段字段。其 41 帧对应原始 4.0 至 4.8 s，原始索引 800 至 960，片段时间 0 至 0.8 s。

`FormatVersion` 为 `lw_rsi_v1`。`WorldFrame`、`RootVelocityFrame`、`RootVelocityPoint`、`QuaternionOrder`、`RotationConvention` 说明当前状态约定。可通过 `SourceRelease`、`SourceAMPFile`、`SourceAMPSHA256`、`SourceURDF`、`SourceURDFSHA256`、`SourceDenseSHA256` 追溯原始文件。原 AMP 头部的 heading 速度定义仅用于重建 28 维观测。

## 数据来源与验收

原始 437,753 行求解状态来自 `dense.csv`。生成器按照原导出区间每四行取一行，保留两端，不插值。导出频率为 50 Hz，帧间隔 0.02 s。运动轨迹同脚步态周期 0.8 s，频率 1.25 Hz。

原始根关节采用平移和 SphericalZYX 组合。通过 Pinocchio 的 LOCAL_WORLD_ALIGNED 获得各连杆原点的物理速度。独立验证使用四元数 FreeFlyer，先把世界速度旋回局部坐标，再由正运动学恢复世界状态。航向基由机身前轴在水平面上的投影、水平左向和世界竖直轴组成。左右脚相对位置由机身完整旋转计算。

### 28 维逐帧重建

全部 153 条通过。每个分量均按绝对误差统计，阈值 1e-5。独立复核原始状态和正运动学的容差为 1e-10。原始 CSV 和 JSON 保留双精度有效数值，重建精度接近浮点舍入误差。

| 字段 | 最大绝对误差 | 平均绝对误差 | 最大误差所在 (vx, wz) | 帧号 |
|---|---:|---:|---|---:|
| 航向系线速度 m/s | 1.3323e-15 | 4.5120e-17 | (-0.8, 0.35) | 359 |
| 航向系角速度 rad/s | 2.6645e-15 | 4.6265e-17 | (0.8, 0.35) | 460 |
| 相对标称关节角 rad | 0 | 0 | 全部相同 | 全部 |
| 关节速度 rad/s | 0 | 0 | 全部相同 | 全部 |
| 基座系足端位置 m | 1.9706e-15 | 4.8091e-17 | (-0.8, -0.15) | 715 |

逐档速度统计采用运动轨迹 `[CruiseStart, BrakeStart)` 的逐帧算术平均，静站取全片段。vx 和 wz 最大绝对均值误差分别为 0.009745014 m/s、0.009381501 rad/s，均严格小于 0.01。vy 仅记录。左右脚趾跟中点的航向系横向距离最小 0.380064 m，最大 0.461510 m。各轨迹的支撑趾跟点水平滑速 RMS 最大 0.027524 m/s。角度和速度均在两版模型限位内。机身高度为 0.64456 至 0.70743 m。

### 支撑、几何与恢复边界

全库左单支撑 41,866 帧，右单支撑 41,078 帧，双支撑 26,409 帧。50 Hz 保留了 6,494 次接触模式变化，两足各落地 2,273 次。导出使用 STL 凸包顶点计算最低高度，验收直接遍历原始网格的全部去重顶点。最大高度差为 3.61e-16 m 以内。

| 诊断 | 结果 |
|---|---|
| 支撑足网格高度 | 共 135,762 个足帧，范围 -5.133 至 -0.943 mm，中位数 -2.134 mm。静站约 -1.000 mm |
| 支撑足穿透大于 5 mm | 共 12 个足帧，11 个来自 (-0.8, 0.35)，1 个来自 (-0.8, -0.35)。最深为前者第 309 帧的右脚 |
| 摆动足网格高度 | 左足峰值 97.209 mm，右足峰值 97.176 mm。82,944 个摆动足帧中有 4,851 个低于地面，分布于首帧 4,546 个、第二帧 152 个、落脚前一帧 153 个 |
| 新模型随机恢复 | 全速度网格按支撑及步态阶段分层抽取，种子 153125，去重后 3,592 帧，最大足部位置误差小于 1e-15 m |
| MuJoCo 单帧恢复 | 同一批 3,592 帧均执行 mj_forward，最大足部线速度分量误差 5.04e-15 m/s 以内。4,774 个计划支撑足帧全部接地，无其他部位触地 |
| MuJoCo 接触差异 | 2,410 个计划摆动足帧中有 558 个检测到足底接触，分布于首帧 450 个、第二帧 49 个和落脚前一帧 59 个。抽样刻意覆盖切换时刻，该比例不能代表均匀抽样 |

原始求解约束使用趾跟辅助点，实际碰撞网格与辅助点存在偏差。以上为几何与接触诊断。数据保留原始姿态、负间隙和求解模式，未做抬高、裁剪或接触重标注。使用时可同时查看 `foot_contact` 与 `foot_clearance`。MuJoCo 检查中额外的轮关节采用场景默认值，未写入 NPZ。

`inverse_dynamics.csv` 的力矩来自 200 Hz 同一接触模式内的速度差分、RNEA 和接触广义力扣除。以外力矩方式独立复算，估计力矩分量差小于 5.23e-13 N·m。基座平移广义残差分量峰值达 66.134 N，旋转广义残差分量峰值达 39.583 N·m。力矩仅供原模型分析，不能当作实测力矩或已验证的控制输入。验收没有不通过项，接触差异和逆动力学残差另行报告。本次无时间积分、PD 跟踪、Isaac Sim 验证或训练，未验证动态接管稳定性。

## 校验与复现

包内校验可在训练机直接运行，工作目录为本补充包根目录。

```bash
sha256sum --quiet -c SHA256SUMS
```

完整复算使用 Python 3.10、NumPy 1.21.5、SciPy 1.8.0、Pinocchio 3.8.0。以下命令面向生成端工作区。本机单帧交叉验证使用 MuJoCo 3.7.0，可通过 `MJ_SITE` 指向其 Python 安装位置。如果仅运行 Pinocchio，省略 `MJ_SITE`、相应的 PYTHONPATH 设置及 `--mujoco-scene` 参数。全库验收默认只读。

```bash
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
WS="$HOME/ocs2_ros2_ws"
PKG="$WS/src/ocs2_ros2/basic examples/ocs2_biped_robot"
SRC="$WS/amp_runs/lw_grid153_125hz_tracking_002_heading_velocity"
RSI="$SRC"_rsi_v1
MJ_SITE="$HOME/miniconda3/envs/drawfigure/lib/python3.10/site-packages"
SCENE="$HOME/rl_sar/src/rl_sar_zoo/LW_description/mjcf/scene.xml"
export PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages:$MJ_SITE"
/usr/bin/python3 -B "$RSI/tools/verify_amp_rsi.py" --source "$SRC" \
  --package "$RSI" --assets "$PKG/assets" --mujoco-scene "$SCENE"
```

在新的空位置复现。脚本优先核验原发布清单和冻结模型哈希。导出拒绝覆盖已有目录，验收拒绝覆盖已有报告。无需生成新轨迹。相同环境下二次导出的 153 个 NPZ 及 manifest.json 已逐字节复核。

```bash
CHECK_DIR="$(mktemp -d "$WS/amp_runs/rsi_reproduction.XXXXXX")"
OUT="$CHECK_DIR/$(basename "$RSI")"
/usr/bin/python3 -B "$RSI/tools/export_amp_rsi.py" --source "$SRC" \
  --output "$OUT" --assets "$PKG/assets"
/usr/bin/python3 -B "$RSI/tools/verify_amp_rsi.py" --source "$SRC" \
  --package "$OUT" --assets "$PKG/assets" --mujoco-scene "$SCENE" --write-reports
diff -qr "$RSI/motion_rsi" "$OUT/motion_rsi"
cmp "$RSI/manifest.json" "$OUT/manifest.json"
```

原始发布清单的 SHA256 为 `207112567fa5a31e862f3882205d6d45e4822570cfde09c81c12f16bf9d21f44`。原始生成端和发布端各 162 项在导出前后均通过校验。为避免读错版本，导出和完整验收仅适用于本文记录的版本与模型组合。
