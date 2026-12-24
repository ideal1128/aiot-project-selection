# RoboCup 2026 先进视觉 · 工业测量模块

比赛任务：从检测框内的深度点云解出螺栓/垫片的 A、B 两个尺寸，再用标定参数换算成目标位姿 C、D，交给下游跟踪与收口。

本目录只包含我负责的测量层源码；队内公共接口（检测结果、标定参数、点云池）与流水线框架不在其中，因此**不能脱离原仓库独立编译**。

## 接口

```cpp
bool init(const AppConfig&, const CalibParams&, std::string* err);
bool measure(const CloudPool& pool, const CalibParams& calib, DetectObjList& objs);
```

输入检测框与点云，输出回填 `obj.meas`，状态置 `Measured` 或 `Failed`；C/D 统一走标定的 `toGoalCD`，不另立坐标系。

## 实现

- **螺栓 A**：A5g 端估计——face 侧取帽簇中位数，tip 侧用成分 gate 在中位数与 d 加权之间切换。真机点云常是稀疏弧或实心条，纯圆柱拟合会收敛到半径一半。
- **垫片 C/D**：C1-1a 用双高斯 EM 分离上表面与侧壁，E3 从径向 CDF 分位反演内外径，绕开直方图双峰在单峰/缺角场景的硬失败。
- **兜底**：拟合失败依次退到 `fallbackBoltGeometry`、`boltTableFootprintFallback`，note 写明来源并置 `isFallback`，保证每个目标都有下游可消费的保守结果。
- **回归**：`measure_test.cpp` 合成点云 + 胶水层 120 checks / 0 failed，用于防漂移，不承担精度验收。

## 结果（受控工位）

| 指标 | 数值 |
|---|---|
| 标准件平均绝对误差 | 0.14 / 0.21 / 0.12 / 0.16 mm |
| 重复性标准差 | ≤ 0.08 mm |
| 工况成功率 | 92%–100% |
| 板端测量耗时 | 约 10 ms（整条流水线 0.64 Hz，瓶颈在检测与取云） |

## 文件

```
measure_core.h     零依赖几何核心：向量、平面、圆、分位统计
measure_fit.h      螺栓/垫片拟合与兜底
Measurer.cpp       接口胶水：软初值、逐目标裁决、C/D 换算
measure_test.cpp   合成点云与胶水回归
```

## 未包含

个人/团队报告、队友代码、内部设计文档、比赛数据与队伍信息均未入库。
