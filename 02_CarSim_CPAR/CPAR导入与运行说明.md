# CPAR 导入与运行说明

## 推荐方式：直接打开独立数据库

`PaperDB` 已由 CarSim 2023.2 官方数据库构建工具生成，包含标准依赖项和本项目的 `PaperRepro` 数据集。可在 CarSim 的“Open Existing Database”中选择该目录。

四个运行数据集为：

- `Paper DLC A Unconstrained`
- `Paper DLC B Constrained`
- `Paper DLC C Composite`
- `Paper Overtake C Composite`

## 导入 CPAR

文件 `Paper_4WID4WIS_Hierarchical_MPC.cpar` 包含自定义车辆、悬架运动学、路面、工况、I/O 通道、Simulink 模型及四个运行记录。可通过 CarSim 的 Import Consolidated Parsfile/CPAR 功能导入。

如果需要将源数据直接安装到默认数据库，可执行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\install_to_carsim.ps1
```

## 命令行批量联仿

项目已保留四个带 expanded parse 的轻量运行数据库：

- `PaperRunDB`：策略 A；
- `PaperRunDB_B`：策略 B；
- `PaperRunDB_C`：策略 C；
- `PaperRunDB_OVT`：超车策略 C。

在项目根目录执行 `run_all.ps1` 即可依次启动 CarSim–Simulink 联仿，输出到 `04_联仿数据/MAT`，日志输出到 `04_联仿数据/运行日志`。

运行 UUID：

- A：`9a6f0021-c111-4c11-8c11-c11111111111`
- B：`9a6f0022-c222-4c22-8c22-c22222222222`
- C：`9a6f0023-c333-4c33-8c33-c33333333333`
- 超车：`9a6f0024-c444-4c44-8c44-c44444444444`
