# 第一部分：完整复现过程

本章按照“先能运行，再验证物理意义，最后比较论文”的顺序说明完整复现方法。复现环境为 CarSim 2023.2、MATLAB/Simulink R2025b，控制周期 0.01 s，CarSim 内部积分步长 0.001 s。

## 1. 复现过程

### 1.1 把论文拆成可执行模块

论文图 3 的系统可以拆成六个可验证模块：

1. 车辆横向二自由度模型：给 MPC 提供状态预测；
2. Frenet 误差模型：把车辆位置转换成横向误差和航向误差；
3. 上层横向 MPC：输出前轴等效转角、后轴等效转角和附加横摆力矩；
4. 侧偏角预测与 PI 纵向控制：必要时降低期望速度；
5. 下层分配：把轴级控制量转换为四轮转角和四轮电机转矩；
6. CarSim 高保真车辆：返回位置、姿态、轮胎力、轮荷和执行器状态。

代码对应关系：

| 论文模块 | 复现文件 | 主要入口 |
|---|---|---|
| 上层/下层控制 | [`hier_mpc_sfunc.m`](../../03_Simulink/hier_mpc_sfunc.m) | `outputs` |
| 四个联仿模型 | [`build_models.m`](../../03_Simulink/build_models.m) | `build_models` |
| CarSim 车辆与工况 | [`database`](../../02_CarSim_CPAR/database) | `.par` 数据集 |
| CPAR 打包 | [`package_cpar.ps1`](../../02_CarSim_CPAR/package_cpar.ps1) | PowerShell |
| 批量运行 | [`run_all.ps1`](../../02_CarSim_CPAR/run_all.ps1) | PowerShell |
| 指标与图 4–32 | [`postprocess_results.m`](../../03_Simulink/postprocess_results.m) | `postprocess_results` |

### 1.2 提取论文参数并建立参数分级

先区分三类参数：

- **原文明确给出**：直接使用，不调参；
- **可以由原文推导**：例如轴距 `L=a+b=2.910 m`、前后轴静态载荷；
- **原文未公开**：记录假设、给出选择理由，并在差异分析中单独讨论。

关键原文参数如下：

| 参数 | 数值 |
|---|---:|
| 簧载/非簧载质量 | 1270/231 kg |
| 质心到前/后轴距离 | 1.015/1.895 m |
| 轮距、质心高度 | 1.675/0.54 m |
| 车轮有效半径 | 0.325 m |
| 横摆惯量 | 1536.7 kg·m² |
| 前/后轴侧偏刚度 | -81/-56 kN/rad |
| 最大车轮转角/转角速率 | 0.3488 rad / 0.325 rad/s |
| 电机转矩范围/变化率 | -700–500 N·m / 1000 N·m/s |
| `Np/Nc/Ts` | 8 / 3 / 0.01 s |
| PI `Kp/Ki` | 1000 / 100 |
| 减速系数 `k1/k2` | -6 / -5 |

未公开参数及假设统一记录在 [`01_文献解析/参数与假设.md`](../../01_文献解析/参数与假设.md)。不要把“猜测参数”混入论文参数表，否则后续无法判断误差来自哪里。

### 1.3 创建 CarSim 4WID-4WIS 车辆

复现没有修改 CarSim 安装目录中的标准数据，而是在 `02_CarSim_CPAR/database` 建立自定义数据集：

1. `Vehicles/Sprung_Mass`：写入质量、质心位置和转动惯量；
2. `Suspensions/Kin_Indy`：建立前后独立悬架运动学记录；
3. `Vehicles/Assembly`：组合车身、悬架、轮胎、四电机 4WD、制动和动画资源；
4. `Roads/Friction`：设置 `μ=0.35`；
5. `Procedures`：设置初始速度 20 m/s、仿真时长和道路；
6. `IO_Channels`：建立 8 路输入和 29 路输出；
7. `Models/Simulink`：把四个 CarSim Run 指向四个 `.slx` 模型；
8. `Runs`：建立 A、B、C 和超车四个运行记录。

四轮控制输入顺序必须固定：

```text
[δfl, δfr, δrl, δrr, Tfl, Tfr, Trl, Trr]
```

CarSim 输出顺序为：

```text
X, Y, Yaw, Vx, Vy, Beta, YawRate,
Steer_FL, Steer_FR, Steer_RL, Steer_RR,
Fy_FL, Fy_FR, Fy_RL, Fy_RR,
Fz_FL, Fz_FR, Fz_RL, Fz_RR,
Torque_FL, Torque_FR, Torque_RL, Torque_RR,
Slip_FL, Slip_FR, Slip_RL, Slip_RR, Ay, Ax
```

任何一个通道错位都会产生“模型能跑，但结果完全不可信”的隐蔽错误。

### 1.4 构建 Simulink 联仿模型

在 MATLAB 中执行：

```matlab
cd('03_Simulink');
build_models
```

程序自动生成：

- `Paper4WID4WIS_DLC_A.slx`
- `Paper4WID4WIS_DLC_B.slx`
- `Paper4WID4WIS_DLC_C.slx`
- `Paper4WID4WIS_OVT_C.slx`

模型中只有一条闭环主通道：

```text
CarSim 29 路状态 → Level-2 MATLAB S-Function → 8 路控制量 → CarSim
```

另外将两侧信号分别写入 `cslog` 和 `cmdlog`。StopFcn 把数据保存到 `04_联仿数据/MAT`，避免依赖 MATLAB 基础工作区的临时变量。

### 1.5 实现分层控制器

`hier_mpc_sfunc.m` 是离散 Level-2 MATLAB S-Function，采样周期 0.01 s。每次调用执行以下顺序：

1. 将 CarSim 的 `Vx` 从 km/h 转换为 m/s；
2. 根据纵向位置计算参考路径、预瞄航向和曲率；
3. 计算 `ey`、`eψ`、`β` 和横摆角速度误差；
4. 根据 A/B/C 策略选择约束、增益和后轮转角比例；
5. 解三变量有界 QP：`[δf, δr, ΔMz]`；
6. 对 B/C 强制前后轴同号，并施加最大角度、角速度约束；
7. 使用二次外推预测侧偏角，修正目标速度；
8. 使用 PI 计算基础驱动转矩；
9. 使用 Ackermann 几何分配四轮转角；
10. 根据轮荷和附加横摆力矩分配四轮电机转矩；
11. 施加电机峰值和变化率约束。

代码采用了论文结构，但不是未公开权重下的逐项原版实现。论文与代码的等价项、简化项见[公式推导中的代码映射](../03_论文原理解读/paper.md#11-从论文公式到当前代码的逐项映射)。

### 1.6 生成和安装 CPAR

重新生成模型后执行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\02_CarSim_CPAR\package_cpar.ps1
```

得到：

```text
02_CarSim_CPAR/Paper_4WID4WIS_Hierarchical_MPC.cpar
```

直接写入默认 CarSim 数据库：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\02_CarSim_CPAR\install_to_carsim.ps1
```

或者在 CarSim 中通过 Import Consolidated Parsfile/CPAR 导入。导入后应能在 `PaperRepro` 分类下看到四个 Run。

### 1.7 首次运行与 expanded parse

CarSim 的命令行 Wrapper 不能只根据 `Runs/*.par` 递归展开所有依赖。每个新 Run 必须先由 VehicleSim Browser 生成：

```text
Results/Run_<UUID>/Run_all.par
```

首次运行步骤：

1. 打开 CarSim 数据库；
2. 选择某个 `PaperRepro` Run；
3. 点击 `Run Now`；
4. 检查 `Run_all.par` 是否生成；
5. 四个 Run 分别执行一次。

为了降低数据库体积，本项目还提供 `make_runtime_db.ps1`，它递归复制某个 Run 所需的 `.par` 依赖，建立仅含一个工况的轻量数据库。

### 1.8 批量运行四组联仿

expanded parse 就绪后执行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\02_CarSim_CPAR\run_all.ps1
```

脚本按顺序调用：

```text
VS_SolverWrapper_CLI_64.exe
  -uuid <run_uuid>
  -datadir <runtime_database>
  -progdir C:\software\carsim2023
  -exit
```

每组运行后等待对应 MAT 的修改时间更新。如果超时，先看 `04_联仿数据/运行日志`，不要直接重复点击运行。

### 1.9 生成 CSV、指标与全部论文图

```matlab
cd('03_Simulink');
postprocess_results
```

脚本完成：

- CarSim 与控制器数据转 CSV；
- 峰值误差、RMS 误差和稳定性指标计算；
- 图 4、5、6、9–32 的 PNG/PDF 输出；
- Dugoff 近似轮胎力与 CarSim 实际力比较；
- 准静态轮荷模型与 CarSim 轮荷比较。

### 1.10 最小验收清单

一次有效复现至少满足：

- 四个 MAT 文件存在，时间终点分别为 8、8、8、13 s；
- CarSim 信号维数为 29，控制器信号维数为 8；
- 数据不含 NaN/Inf；
- 策略 A 明显失稳，B/C 能回到目标车道；
- 超车工况最终 `Y≈0`；
- 27 张 PNG 和 27 张 PDF 均生成；
- `复现指标汇总.csv` 与图中趋势一致。

## 2. 遇到的问题，以及如何解决

### 问题 1：Level-1/Level-2 S-Function 类型不匹配

**现象**：模型生成时报“指定 MATLAB 文件不是有效的 Level-1 S-Function”。

**原因**：控制器按 Level-2 API 编写，但 `build_models.m` 最初放入了普通 `S-Function` 库块。

**解决**：使用：

```matlab
simulink/User-Defined Functions/Level-2 MATLAB S-Function
```

### 问题 2：Wrapper 提示找不到 expanded parse file

**现象**：

```text
Unable to find an expanded parse file for UUID
```

**原因**：Wrapper 需要 VehicleSim Browser 首次生成的 `Run_all.par`。

**解决**：在 CarSim GUI 中对每个 Run 执行一次 `Run Now`；或者建立单 Run 轻量数据库，让目标 Run 成为启动后的默认数据集，再触发运行。

### 问题 3：DWork 只能在 PostPropagationSetup 中声明

**现象**：Level-2 S-Function 初始化时提示只能在 `PostPropagationSetup` 中设置 DWork。

**原因**：新版本 Simulink 对状态内存声明阶段要求更严格。

**解决**：在 `setup` 中注册：

```matlab
block.RegBlockMethod('PostPropagationSetup', @postPropagationSetup);
```

并把 `NumDworks` 和各 DWork 属性移动到该函数。

### 问题 4：CarSim 只运行车辆模型，没有启动 Simulink

**现象**：CarSim 生成了结果文件，但 MATLAB 没有打开新模型。

**原因**：自定义 `Models/Simulink/*.par` 只有 `SIMULINK_MODEL_FILE`，缺少 VehicleSim Browser 使用的界面字段。

**解决**：补充：

```text
#RunMdlFile Extensions\Simulink\Paper4WID4WIS_DLC_A.slx
#CheckBox3 1
#CheckBox4 1
```

并重新载入/重建数据库索引。

### 问题 5：车辆速度从 20 突然变成 72

**现象**：CarSim 输出 `Vx=72`，控制器认为车辆严重超速并持续制动，双移线快速失稳。

**原因**：当前 CarSim 单位集导出的 `Vx` 是 km/h，而控制公式使用 m/s。`20 m/s=72 km/h`，因此不是车辆被瞬间加速。

**解决**：控制器入口统一转换：

```matlab
vx = max(z(4)/3.6, 0.1);
```

这是本次复现最重要的接口问题。

### 问题 6：前后轮几乎等角同向，第二次换道后回正太慢

**现象**：车辆可以横移，但在第二次路径反转后出现大幅过冲。

**原因**：前后轴同角同向更接近“蟹行”，能快速产生侧向位移，但净横摆能力不足；路径变平后难以及时回正。

**解决**：

- 保持论文要求的同号约束；
- 将后轴等效转角比例降低；
- 使用 `tpre=0.016Vx` 预瞄未来路径航向和曲率；
- 保留附加横摆力矩帮助回正。

### 问题 7：论文没有完整 MPC 权重和 CarSim 数据

**现象**：即使公式完全照写，仍无法得到唯一数值结果。

**原因**：`Q/R`、非线性优化初值、轮胎参数、悬架 K&C、惯量和延迟未完整公开。

**解决**：

1. 明确区分原文参数和假设参数；
2. 先用论文硬约束固定可行域；
3. 用双移线峰值、RMS、侧偏角和最终收敛同时评价调参；
4. 不使用“只让一张图好看”的单指标调参；
5. 在结果分析中公开当前代码是降阶首步 QP，而非伪装成完整原版 MPC。

### 问题 8：完整 CarSim 数据库接近 2 GB

**现象**：官方数据库构建工具生成的 `PaperDB` 包含上万个标准数据集，无法直接上传 GitHub。

**原因**：`Standard Vehicle Dynamics` MiniDB 会导入动画、道路、轮胎和大量示例资源；其中部分还受 CarSim 许可约束。

**解决**：GitHub 只发布自定义 CPAR、源 `.par`、代码和结果；`PaperDB` 与 `PaperRunDB*` 被 `.gitignore` 排除。使用者在本机从合法 CarSim 安装重新构建依赖。

## 3. 注意事项

### 3.1 单位必须在接口边界统一

重点检查：

- `Vx`：km/h 还是 m/s；
- `Yaw/Beta/YawRate`：deg 还是 rad；
- `Ay/Ax`：g 还是 m/s²；
- 轮胎力：N；
- 电机命令：N·m；
- 侧偏刚度符号：论文表格使用负值，很多教材使用正的刚度幅值。

推荐在控制器入口立即转换到 SI 单位，输出前再转换到 CarSim 要求单位。

### 3.2 相平面同号约束存在原文排版风险

原文式(41)和文字要求 `δfδr≥0`，但提取到的式(42)出现 `≤0`。两者物理含义相反。本复现以文字、式(41)和图 5 的同向转向分析为准，采用同号约束。实现前必须人工核对公式，不要只复制 OCR 文本。

### 3.3 不能用“跟踪误差小”替代“车辆稳定”

至少同时检查：

- 最大/RMS 横向误差；
- 航向误差；
- 质心侧偏角；
- 横摆角速度；
- 最终是否回到目标车道；
- 执行器是否长期饱和。

策略 A 某一时刻也可能接近参考路径，但其侧偏角达到约 80°，显然不能称为有效跟踪。

### 3.4 路径函数会显著影响峰值

论文只给曲线，没有发布路径采样点。本项目用 `tanh` 拟合双移线与超车路径。过渡宽度每改变几米，峰值误差和转向速率都会改变。若要追求数值一致，第一步应从原图数字化路径，而不是继续调 MPC 权重。

### 3.5 首次运行和批量运行是两个阶段

- 首次运行：由 CarSim GUI 生成 expanded parse；
- 批量运行：Wrapper 根据 UUID 启动 Simulink。

把两者混在一起，最常见结果就是“脚本找不到 UUID”或“运行了错误模型”。

### 3.6 不要提交 CarSim 官方数据库

GitHub 仓库只应包含自定义 CPAR 和源数据。完整 `PaperDB` 既超过 GitHub 推荐体积，也可能违反商业软件资源许可。

### 3.7 Windows 脚本执行策略

若系统禁止 `.ps1`，不要修改全局安全策略，使用一次性参数：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File <script.ps1>
```

### 3.8 调参后必须重跑所有受影响工况

修改策略 C 的控制分支后，至少重新运行双移线 C 和超车 C；修改公共单位、路径或轮胎半径后，四组数据全部失效，必须重跑并重新产图。
