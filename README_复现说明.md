# 基于分层式 MPC 的 4WID-4WIS 轨迹跟踪复现

目录结构：

- `01_文献解析`：论文参数、缺失参数假设与图表清单。
- `02_CarSim_CPAR`：可导入 CarSim 2023.2 的 CPAR、数据库源文件和安装脚本。
- `03_Simulink`：分层 MPC + PI、转角与扭矩分配控制器及联仿模型。
- `04_联仿数据`：CarSim/Simulink 原始 MAT、整理后的 CSV 与运行日志。
- `05_仿真图`：论文对应图的 PNG 与 PDF。
- `06_复现报告`：复现方法、指标对比、偏差与参数假设说明。
- `tmp`：论文页面渲染等中间文件。

运行顺序：

1. 在 MATLAB 中运行 `03_Simulink/build_models.m`。
2. 运行 `02_CarSim_CPAR/install_to_carsim.ps1` 将自定义数据集安装到当前 CarSim 数据库；也可直接打开已经构建好的 `PaperDB`。
3. 使用 CarSim 运行四个 `PaperRepro` 类别数据集，或用 PowerShell 执行 `02_CarSim_CPAR/run_all.ps1`。脚本默认使用四个已生成 expanded parse 的轻量运行数据库。
4. 在 MATLAB 中运行 `03_Simulink/postprocess_results.m` 生成 CSV、全部复现图和指标摘要。

所有论文未给参数都集中记录在 `01_文献解析/参数与假设.md`。
