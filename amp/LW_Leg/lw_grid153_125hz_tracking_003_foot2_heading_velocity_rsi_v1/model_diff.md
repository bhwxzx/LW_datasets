# 脚掌 2.0 模型与复核范围

本次 AMP 与 RSI 共用一份固定轮求解模型，且各档均重新执行 OCS2 求解。历史库仍使用各自归档的模型。上游文件取自 LW_datasets 的 68a24f2fa9654d20f0262e67543f08f69eb4c213。

| 用途 | 相对 AMP 目录的文件 | SHA-256 |
|---|---|---|
| OCS2 求解、逆动力学和全量状态恢复 | solver_provenance/LW.urdf | dad53bff79d60266bf64b5fee9982cd6cfa79010178838fc0b99ac6bfca69634 |
| 上游原模型 | solver_provenance/foot2/LW.urdf | b1b4b45a5825c2732410ced7e5a284075c97ef867fcd40f0edd41ff7b754d09c |
| 左脚碰撞网格 | solver_provenance/foot2/meshes/left_foot.stl | 2949d2849a1a7fa9c755dced9937b8cafcacc06f307fbe4245b5f142d837b122 |
| 右脚碰撞网格 | solver_provenance/foot2/meshes/right_foot.stl | 7f0cee22d9236cfdf02535665053204d5a3faf253e065351a00510ad3090cbba |

上游模型有两个连续轮关节。求解端固定双轮，保留轮的惯量、四个趾跟接触点、项目基座简化几何和资源路径。参考状态中包含 8 个腿部关节。上游模型复核时将两轮锁定在中性位置。模型质量为 27.130808086 kg。

Pinocchio 逐帧恢复时采用四元数自由基和局部基座速度，独立核对求解器的 ZYX 欧拉角表达、足端、质心、速度与接触。分层抽取 3,592 个不同帧，对经锁轮的上游模型再次检查，并用固定轮 MuJoCo 场景执行 mj_forward。未执行动力学积分、PD 跟踪或强化学习。

## 接触几何

OCS2 在每脚两个趾跟点施加接触约束。foot_contact 直接沿用求解器接触计划。foot_clearance 使用脚掌 2.0 碰撞 STL 的有符号最低点，负值表示低于零高度地面。二者分开记录。相位切换附近应结合原始法向力、离地高度和相位选帧，载入器可以独立设置初始姿态的几何筛选策略。

- 计划支撑足共有 135,762 个样本，最低净空为 -5.995 mm，低于 −5 mm 的样本有 203 个。最小值来自 motion_vx-0.8_wz0.35_episode.txt。
- 摆动足净空小于零的样本有 4,527 个。按起落时序的统计见 rsi_verification.json 的 diagnostics。
- 在 MuJoCo 抽样复核中，支撑足未接触地面 1 次，摆动足接触地面 435 次，其他部位接触地面 0 帧。统计只覆盖所抽帧和所用场景。
