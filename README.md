# 分层 MPC 四轮独立驱动/转向车辆轨迹跟踪：论文精读与 CarSim 复现

这是一个面向学习和复现实践的完整项目，围绕肖跃、贺宜、张鸣发表于《机械工程学报》的论文《基于分层式 MPC 的分布式四轮驱动车辆轨迹跟踪控制方法》展开。

仓库不是只给出最终曲线，而是回答三个问题：

1. 论文为什么要这样设计，公式是怎样一步步得到的？
2. 如何在 CarSim 2023.2 与 MATLAB/Simulink R2025b 中把方法真正跑起来？
3. 复现结果与论文有什么差异，差异来自模型、参数还是实现简化？

## 推荐学习路线

| 顺序 | 内容 | 适合解决的问题 |
|---|---|---|
| 1 | [论文原理与公式推导](docs/03_论文原理解读/paper.md) | 理解二自由度模型、MPC、相平面约束、侧偏预测、Ackermann 和转矩分配 |
| 2 | [完整复现过程](docs/01_复现过程/README.md) | 从 PDF 参数提取到 CPAR、Simulink、联合仿真和批量产图 |
| 3 | [结果与论文对比](docs/02_结果与分析/README.md) | 阅读结果、量化差异、判断复现是否可信 |
| 4 | [核心创新、难点与易错点](docs/04_核心总结/README.md) | 快速建立方法边界和工程直觉 |

## 复现结果概览

低附着系数 `μ=0.35`、规划速度 `20 m/s` 条件下：

| 工况 | 最大横向误差/m | RMS 横向误差/m | 最大侧偏角/deg | 最大横摆角速度/(deg/s) |
|---|---:|---:|---:|---:|
| 策略 A：无约束 | 3.394 | 1.969 | 80.060 | 61.834 |
| 策略 B：转向约束 | 2.431 | 0.848 | 6.140 | 19.442 |
| 策略 C：复合控制 | 2.151 | 0.968 | 8.971 | 28.998 |
| 超车：复合控制 | 0.336 | 0.132 | 0.533 | 10.758 |

与策略 A 相比，策略 C 的最大横向误差下降约 `36.6%`，RMS 横向误差下降约 `50.8%`；论文报告值分别为 `29.8%` 和 `46.2%`，改善方向与量级一致。

![三策略横向误差](05_仿真图/PNG/图18_三种策略横向跟踪误差.png)

![超车轨迹跟踪](05_仿真图/PNG/图25_超车轨迹跟踪.png)

## 快速复现

### 软件

- CarSim 2023.2
- MATLAB/Simulink R2025b
- Optimization Toolbox（有 `quadprog` 时启用；没有时使用有界投影后备实现）
- Windows PowerShell

### 1. 安装 CarSim 自定义数据集

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\02_CarSim_CPAR\install_to_carsim.ps1
```

也可以在 CarSim 中导入：

`02_CarSim_CPAR/Paper_4WID4WIS_Hierarchical_MPC.cpar`

### 2. 生成 Simulink 模型

```matlab
cd('03_Simulink');
build_models
```

### 3. 首次建立 expanded parse

在 CarSim 中分别打开四个 `PaperRepro` 运行记录并执行一次 `Run Now`。CarSim 会在 `Results/Run_<UUID>/Run_all.par` 中生成 expanded parse。详细原因见[复现过程中的问题 2](docs/01_复现过程/README.md#问题-2wrapper-提示找不到-expanded-parse-file)。

### 4. 批量联仿与产图

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\02_CarSim_CPAR\run_all.ps1
```

```matlab
cd('03_Simulink');
postprocess_results
```

结果写入：

- `04_联仿数据/MAT`：四组原始联仿数据；
- `04_联仿数据/CSV`：CarSim、控制器与指标表；
- `05_仿真图/PNG`、`05_仿真图/PDF`：论文图 4、5、6、9–32。

## 仓库结构

```text
.
├─ 01_文献解析/                 # 参数与假设
├─ 02_CarSim_CPAR/              # CPAR 源、安装/运行脚本
├─ 03_Simulink/                 # 控制器、建模与产图程序
├─ 04_联仿数据/                 # MAT、CSV、指标
├─ 05_仿真图/                   # PNG 与矢量 PDF
├─ 06_复现报告/                 # 项目验收报告
├─ docs/
│  ├─ 01_复现过程/
│  ├─ 02_结果与分析/
│  ├─ 03_论文原理解读/
│  └─ 04_核心总结/
└─ tools/                       # 原文教学插图提取工具
```

## 原文与版权说明

论文信息：肖跃，贺宜，张鸣．基于分层式 MPC 的分布式四轮驱动车辆轨迹跟踪控制方法[J]．机械工程学报，2026，62(8)：475-488．DOI：`10.3901/JME.260142`。

发布者已确认具备公开分发授权，因此仓库包含[论文原文 PDF](基于分层式MPC的分布式四轮驱动车辆轨迹跟踪控制方法_肖跃.pdf)。论文版权仍归原作者和出版方所有，文件用于教学、复现与学术讨论。仓库不提交 CarSim 官方标准数据库。

## 复现边界

论文未公开 MPC 权重、完整 CarSim K&C/轮胎数据和全部执行器延迟，因此本项目属于“结构、工况与结果量级复现”，不是原作者私有参数集的逐采样点复制。所有假设均记录在[参数与假设](01_文献解析/参数与假设.md)和[结果差异分析](docs/02_结果与分析/README.md)中。
