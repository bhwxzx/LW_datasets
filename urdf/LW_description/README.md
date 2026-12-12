# LW 机器人 URDF · 2026-12-12

[LW.urdf](LW.urdf) 基于 [robot_lab 的原模型（0f172c9）](https://github.com/bhwxzx/robot_lab/blob/0f172c9b5d433cdfd0187b44f615b597068afd16/source/robot_lab/data/Robots/LW/LW_description/LW.urdf)，只更新了 `base_link` 的 `inertial`。10 个关节及其余连杆未改动。[meshes](meshes/) 下的 11 个 STL 与原模型逐字节一致，复制模型时请保留相对路径。

## 机身质量属性

电源套座在 SOLIDWORKS 中的指定质量为 **0.72565 kg**。表中质心坐标相对 `base_link` 原点，惯量取自机身质心，坐标轴与 `base_link` 平行，`rpy="0 0 0"`。

| 参数 | 原模型 | 本版 |
| --- | ---: | ---: |
| 机身质量 (kg) | 10.80229497 | 11.18048198 |
| 质心 x (m) | 0.08622748 | 0.08814653 |
| 质心 y (m) | -0.00009382 | 0.00000832 |
| 质心 z (m) | -0.03217461 | -0.03217074 |
| ixx (kg·m²) | 0.11709101 | 0.11990801 |
| ixy (kg·m²) | -0.00048950 | -0.00044241 |
| ixz (kg·m²) | -0.00942922 | -0.00922882 |
| iyy (kg·m²) | 0.12021585 | 0.12368026 |
| iyz (kg·m²) | 0.00018346 | 0.00011000 |
| izz (kg·m²) | 0.11536991 | 0.11909712 |
| 整机质量 (kg) | 26.73119854 | 27.10938555 |

## 取值与复核

1. 在 SOLIDWORKS 2024 SP5.0 中完整加载双足形态总装。[SW2URDF 1.6.1](https://github.com/ros/solidworks_urdf_exporter/tree/1.6.1) 读取的 `base_link` 配置包含 124 个组件，和机身装配体的启用组件一致。坐标轴与总装平行，原点在总装坐标系中为 `(-0.043, 0, 0.0157)` m。
2. 插件按实体计算得到套座 0.71182305 kg、机身 7.07308315 kg，未完整反映套座、电源和电机等零件的质量覆盖。本版用 [IMassProperty2](https://help.solidworks.com/2024/English/api/sldworksapi/SolidWorks.Interop.sldworks~SolidWorks.Interop.sldworks.IMassProperty2_members.html) 在 `base_link` 系下对上述组件做高精度计算。将本次 API 输出的三个惯性积取反后，惯量矩阵的特征值与 SOLIDWORKS 主惯量一致。
3. 对其余 123 个组件和套座分别计算质量属性，用平行轴定理合成，结果与完整机身一致。总装质量为 27.109385537 kg，与表中按 8 位小数写入后各连杆的质量之和相差约 1.3 × 10⁻⁸ kg。

## 加载提示

- `yourdfpy` 已直接加载并验证 11 个连杆、10 个关节及全部视觉和碰撞网格。
- 原始 `base_link.stl` 有 627,740 个三角面，超过本次测试的 MuJoCo 4.1.0 STL 读取器的 200,000 面上限。测试时将同一网格的顶点和三角面直接传给 `MjSpec`，以浮动基座运行了 20 步。仓库保留原始网格。
- [robot_lab 的 LW 配置](https://github.com/bhwxzx/robot_lab/blob/0f172c9b5d433cdfd0187b44f615b597068afd16/source/robot_lab/robot_lab/assets/LW.py) 加载的是 `LW.usd`。要在该配置中使用新惯量，需从本版 URDF 重新生成 USD 并更新所加载的资产。
