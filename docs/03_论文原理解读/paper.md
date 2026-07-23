# 第三部分：论文原理解读、完整建模与公式推导

## 元数据

- 题目：基于分层式 MPC 的分布式四轮驱动车辆轨迹跟踪控制方法
- 作者：肖跃、贺宜、张鸣
- 期刊：《机械工程学报》，2026，62(8)：475-488
- DOI：`10.3901/JME.260142`
- 类型：车辆动力学、轨迹跟踪、控制分配方法论文
- 本文档定位：带页码锚点的教学型原文伴读，不替代合法获取的论文全文

## 阅读索引

1. [必须掌握的前置知识](#1-必须掌握的前置知识)
2. [论文背景：现有方法缺什么](#2-论文背景现有方法缺什么)
3. [为什么能想到分层式方案](#3-为什么能想到这种分层式方案)
4. [车辆动力学模型](#4-从受力平衡推导车辆动力学模型)
5. [Frenet 轨迹误差模型](#5-frenet-轨迹跟踪模型)
6. [轮胎与垂向载荷](#6-修正-dugoff-轮胎模型与垂向载荷)
7. [MPC 完整推导](#7-从连续模型到增量-mpc-二次规划)
8. [稳定性约束与预测减速](#8-相平面转角约束与侧偏角预测减速)
9. [四轮转角与转矩分配](#9-下层控制量分配)
10. [实验和结果](#10-论文实验设计与结果分析)
11. [论文公式与复现代码映射](#11-从论文公式到当前代码的逐项映射)

## 1. 必须掌握的前置知识

### 1.1 车辆动力学

至少需要理解：

- 车辆坐标系、地面坐标系、Frenet 坐标系；
- 纵向速度 `vx`、横向速度 `vy`、横摆角 `φ`、横摆角速度 `r=φ̇`；
- 质心侧偏角 `β≈vy/vx`；
- 轮胎侧偏角、侧偏刚度和摩擦圆/摩擦椭圆；
- 单轨二自由度模型与四轮模型的区别；
- 前后轴同向转向与反向转向的物理效果。

### 1.2 线性系统与离散化

需要会：

- 状态空间 `ẋ=Ax+Bu`；
- Tustin/双线性变换；
- 增量控制模型；
- 预测矩阵 `Φ/Θ` 的构造；
- 可控性、稳定点与相平面。

### 1.3 最优化与 MPC

需要知道：

- 二次规划 `min 1/2 zᵀHz+fᵀz`；
- 控制量、控制增量和状态约束；
- 预测时域 `Np`、控制时域 `Nc`；
- 滚动优化：只执行最优序列第一步；
- 软约束、热启动和实时性。

### 1.4 分层控制与控制分配

上层回答“车辆需要多少轴转角、纵向力和横摆力矩”，下层回答“把这些需求分给哪一个轮”。理解这个区别，是理解整篇论文的关键。

### 1.5 CarSim–Simulink 联仿

需要理解：

- CarSim 负责高保真车辆和轮胎；
- Simulink 负责控制算法；
- 输入输出单位、采样周期和零阶保持；
- CarSim Run、Simulink Model Dataset、expanded parse 的关系。

<a id="S001"></a>
**Source:** p.1 S001

**Original:** “如何在该场景下兼顾路径跟踪精度与行驶稳定性，是当前需要突破的关键方向。”

**中文:** 教学上应把问题理解成一个冲突：更激进的转向能快速减小位置误差，却会更快耗尽低附着轮胎的稳定裕度。

## 2. 论文背景：现有方法缺什么

### 2.1 只优化路径误差，极限工况会失稳

普通路径跟踪 MPC 往往把横向误差、航向误差和转角变化作为主要代价。当 `μ` 较低、速度较高、路径曲率较大时，优化器可能为了快速消除误差给出过大转角。线性预测模型仍认为“多打方向就能多产生侧向力”，但真实轮胎已经饱和，于是车辆出现大侧偏和横摆失稳。

### 2.2 只限制侧偏角/横摆角速度，又会转向不足

如果直接把 `β` 和 `r` 限制得很小，车辆可能稳定却跟不上路径。极限避障中，过于保守同样不安全，因为车辆会撞上障碍物。

### 2.3 4WID-4WIS 的自由度既是优势也是负担

4WIS 提供前、后轴转角，4WID 提供四轮独立纵向力。控制器自由度增加，但组合不协调会产生：

- 前后轴转角互相抵消；
- 转向与附加横摆力矩对抗；
- 某个电机或轮胎先饱和；
- 总纵向力满足，但横摆力矩误差很大；
- 上层可行、下层不可执行。

### 2.4 传统相平面稳定域可能过于主观

稳定区域随速度、附着、前后转角变化。只画一个固定 `β-r` 或 `β-β̇` 边界，无法覆盖所有工况；把边界设得太紧又会牺牲机动性。

<a id="S002"></a>
**Source:** p.2–3 S002

**Original:** “不同的路况、车速、转向等因素都会造成相平面稳定区域的变化。”

**中文:** 稳定域不是车辆的固定属性，而是工作点相关的集合；约束必须随 `v`、`μ` 和转向组合变化。

## 3. 为什么能想到这种分层式方案

论文思路可以沿着三个问题自然推出。

### 3.1 哪些量直接决定车辆宏观运动？

单轨模型中最直接的是：

$$
u=[\delta_f,\delta_r,\Delta M_z]^T.
$$

它们分别控制前轴侧向力、后轴侧向力和额外横摆响应。上层不必一开始就面对四轮八个执行器量，因此维数较低。

### 3.2 如何避免“稳定约束与跟踪目标硬碰硬”？

当横向控制余量不足时，不一定继续限制转角；也可以降低速度。轮胎需要的侧向加速度近似为：

$$
a_y\approx v_x^2\kappa.
$$

同一曲率下，速度降低 10%，侧向加速度需求约降低 19%。因此通过侧偏预测提前降速，是把横向冲突转移到纵向通道处理。

### 3.3 如何保证上层命令真的可执行？

下层使用 Ackermann 几何分配转角，并用轮胎利用率最小化分配纵向力。这样上层关注轨迹和稳定，下层关注几何、轮胎和电机约束。

<a id="F001"></a>
### 原文图 3：控制系统架构

**Placed near:** p.5–6 S003
**Source:** p.6 Fig.3

![原文图3](assets/fig03_control_architecture.png)

**Original caption:** 图 3 控制系统架构。

**中文图注:** 参考轨迹、轮胎/轮荷估计和侧偏预测进入上层 MPC/PI；轴级命令再由下层分配到四轮。

**Reading note:** 图中上层写 `fmincon`、下层写 `quadprog`，说明原文上层含非线性约束，下层是二次规划。

## 4. 从受力平衡推导车辆动力学模型

### 4.1 坐标和符号

定义：

- `x` 轴向前，`y` 轴向左，`z` 轴向上；
- `a/b` 为质心到前/后轴距离；
- `δf/δr` 为前/后轴等效转角；
- `Fyf/Fyr` 为前/后轴侧向力；
- `ΔMz` 为四轮纵向力差形成的附加横摆力矩；
- `r=φ̇`。

为避免论文表 2 的负侧偏刚度符号引起混乱，下面用正的刚度幅值 `Kf=-Cf>0`、`Kr=-Cr>0` 推导。

### 4.2 横向受力与横摆力矩

忽略侧倾/俯仰对平面运动的直接影响，前后轴小转角时：

$$
m(\dot v_y+v_xr)=F_{yf}+F_{yr},
$$

$$
I_z\dot r=aF_{yf}-bF_{yr}+\Delta M_z.
$$

原文式(1)保留了 `cosδ` 和纵向力的 `sinδ` 项；小角度下 `cosδ≈1`、`sinδ≈δ`，建立预测模型时通常忽略高阶耦合。

### 4.3 侧偏角

前后轴轮心横向速度分别为 `vy+ar` 和 `vy-br`，因此：

$$
\alpha_f\approx\frac{v_y+ar}{v_x}-\delta_f,
$$

$$
\alpha_r\approx\frac{v_y-br}{v_x}-\delta_r.
$$

线性区采用：

$$
F_{yf}=-K_f\alpha_f,
\qquad
F_{yr}=-K_r\alpha_r.
$$

代入得：

$$
\dot v_y=
-\frac{K_f+K_r}{mv_x}v_y
+\left(\frac{bK_r-aK_f}{mv_x}-v_x\right)r
+\frac{K_f}{m}\delta_f
+\frac{K_r}{m}\delta_r,
$$

$$
\dot r=
\frac{bK_r-aK_f}{I_zv_x}v_y
-\frac{a^2K_f+b^2K_r}{I_zv_x}r
+\frac{aK_f}{I_z}\delta_f
-\frac{bK_r}{I_z}\delta_r
+\frac{1}{I_z}\Delta M_z.
$$

这里能看到三个控制量的角色：`δf` 与 `δr` 都影响横向加速度，但对横摆的力臂符号相反；`ΔMz` 不直接改变横向合力，却能快速改变 `r`。

<a id="S003"></a>
**Source:** p.3 S003, Eq.(1)–(6)

**Original:** “综合考虑前轴等效转角、后轴等效转角和附加横摆力矩控制量。”

**中文:** 相比只控制前轮，三个广义控制量把“横向平移”和“车身转向”部分解耦，是论文机动性提升的来源。

## 5. Frenet 轨迹跟踪模型

### 5.1 误差定义

`ed` 是车辆质心到参考路径的横向误差，`eψ=φ-φr` 是车辆航向与路径切线的差。

精确几何关系可写为：

$$
\dot e_d=v_x\sin e_\psi+v_y\cos e_\psi.
$$

小角度 `sin eψ≈eψ`、`cos eψ≈1`：

$$
\dot e_d\approx v_y+v_xe_\psi.
$$

参考航向变化率：

$$
\dot\phi_r=v_x\kappa,
$$

所以：

$$
\dot e_\psi=r-v_x\kappa.
$$

### 5.2 把 `vy/r` 消去

由上式：

$$
v_y=\dot e_d-v_xe_\psi,
\qquad
r=\dot e_\psi+v_x\kappa.
$$

选状态：

$$
x=[e_d,\dot e_d,e_\psi,\dot e_\psi]^T.
$$

假设单个采样周期内 `vx` 和 `κ` 近似不变，将车辆动力学代入 `ëd` 和 `ëψ`：

$$
\dot x=Ax+Bu+D\kappa.
$$

令：

$$
a_{11}=-\frac{K_f+K_r}{mv_x},\quad
a_{12}=\frac{bK_r-aK_f}{mv_x}-v_x,
$$

$$
a_{21}=\frac{bK_r-aK_f}{I_zv_x},\quad
a_{22}=-\frac{a^2K_f+b^2K_r}{I_zv_x}.
$$

则：

$$
A=
\begin{bmatrix}
0&1&0&0\\
0&a_{11}&-a_{11}v_x&a_{12}+v_x\\
0&0&0&1\\
0&a_{21}&-a_{21}v_x&a_{22}
\end{bmatrix},
$$

$$
B=
\begin{bmatrix}
0&0&0\\
K_f/m&K_r/m&0\\
0&0&0\\
aK_f/I_z&-bK_r/I_z&1/I_z
\end{bmatrix},
$$

$$
D=
\begin{bmatrix}
0\\
(bK_r-aK_f)/m-v_x^2\\
0\\
-(a^2K_f+b^2K_r)/I_z
\end{bmatrix}.
$$

论文式(10)–(12)使用带符号的 `Cf/Cr`，所以矩阵表面符号不同；只要轮胎力定义、侧偏角定义和刚度符号整体一致，物理结果相同。

<a id="S004"></a>
**Source:** p.3–4 S004, Eq.(7)–(12)

**Original:** “假设单个控制周期内车辆纵向速度恒定，可得到基于横向误差动力学的连续状态空间方程。”

**中文:** 这是一个线性参数时变模型：每个周期固定 `vx` 重算一次 `A/B/D`，而不是全程使用同一个矩阵。

## 6. 修正 Dugoff 轮胎模型与垂向载荷

### 6.1 为什么线性轮胎模型不够

MPC 使用线性模型便于实时优化，但下层分配必须知道轮胎是否接近摩擦极限。轮胎纵横向力共享同一个摩擦能力，不能分别无限增加。

### 6.2 Dugoff 组合滑移

定义纵向滑移率 `s`、侧偏角 `α`、纵向/侧向刚度 `Cs/Cα`：

$$
f_x=\frac{C_ss}{1+s}f(\lambda)G_s,
$$

$$
f_y=\frac{C_\alpha\tan\alpha}{1+s}f(\lambda)G_\alpha,
$$

$$
\lambda=\frac{\mu F_z(1+s)}
{2\sqrt{(C_ss)^2+(C_\alpha\tan\alpha)^2}},
$$

$$
f(\lambda)=
\begin{cases}
1,&\lambda\ge1,\\
(2-\lambda)\lambda,&\lambda<1.
\end{cases}
$$

`λ≥1` 表示仍在线性/未饱和区域；`λ<1` 时总力被压缩。论文再引入：

$$
G_s=(1.15-0.75\mu)s^2-(1.15-0.75\mu)s+1.15,
$$

$$
G_\alpha=(\mu+0.5)\tan\alpha+1.6,
$$

用于修正大滑移、大侧偏和低附着下的峰值特征。

消去公共的 `f(λ)/(1+s)` 后：

$$
F_{yi}=k_iF_{xi},
$$

$$
k_i=\frac{C_\alpha G_\alpha\tan\alpha_i}
{C_sG_ss_i}.
$$

这个关系使下层可用纵向力 `Fxi` 表示轮胎总利用率，避免把不可直接控制的 `Fyi` 作为决策变量。

### 6.3 垂向载荷

忽略侧倾/俯仰角时，静态单轮载荷：

$$
F_{zf0}=\frac{mgb}{2L},
\qquad
F_{zr0}=\frac{mga}{2L}.
$$

纵向加速度导致每个前/后轮的载荷变化：

$$
\Delta F_{zx}=\frac{ma_xh_g}{2L}.
$$

将质量按静态轴荷比例分到前后轴，横向载荷转移近似为：

$$
\Delta F_{zy,f}=\frac{(mb/L)a_yh_g}{2B},
$$

$$
\Delta F_{zy,r}=\frac{(ma/L)a_yh_g}{2B}.
$$

于是：

$$
F_{zfl}=F_{zf0}-\Delta F_{zx}-\Delta F_{zy,f},
$$

$$
F_{zfr}=F_{zf0}-\Delta F_{zx}+\Delta F_{zy,f},
$$

$$
F_{zrl}=F_{zr0}+\Delta F_{zx}-\Delta F_{zy,r},
$$

$$
F_{zrr}=F_{zr0}+\Delta F_{zx}+\Delta F_{zy,r}.
$$

论文式(21)–(24)进一步加入簧上/非簧载质量、道路坡度、侧倾中心、侧倾角和前后轴侧倾刚度，因此比上述复现产图模型更完整。

<a id="S005"></a>
**Source:** p.4–5 S005, Eq.(13)–(24)

**Original:** “在极限驾驶工况条件下，这些因素可能会显著影响轮胎的垂直载荷分布。”

**中文:** 轮荷不是只用于画图；它同时决定 `μFz`、轮胎利用率和转矩应优先分给哪个车轮。

## 7. 从连续模型到增量 MPC 二次规划

### 7.1 Tustin 离散化

对 `ẋ=Ax+Bu+Dκ`，Tustin 离散化：

$$
A_d=\left(I-\frac{T}{2}A\right)^{-1}
\left(I+\frac{T}{2}A\right),
$$

$$
B_d=\left(I-\frac{T}{2}A\right)^{-1}BT,
$$

$$
D_d=\left(I-\frac{T}{2}A\right)^{-1}DT.
$$

Tustin 比简单前向 Euler 在高动态系统中有更好的数值稳定性。

### 7.2 为什么用控制增量

定义：

$$
\Delta u_k=u_k-u_{k-1}.
$$

原系统：

$$
x_{k+1}=A_dx_k+B_du_{k-1}+B_d\Delta u_k+D_d\kappa_k.
$$

构造增广状态：

$$
\xi_k=
\begin{bmatrix}x_k\\u_{k-1}\end{bmatrix}.
$$

得到：

$$
\xi_{k+1}=\tilde A\xi_k+\tilde B\Delta u_k+\tilde D\kappa_k,
$$

$$
\tilde A=
\begin{bmatrix}A_d&B_d\\0&I\end{bmatrix},\quad
\tilde B=
\begin{bmatrix}B_d\\I\end{bmatrix},\quad
\tilde D=
\begin{bmatrix}D_d\\0\end{bmatrix}.
$$

输出：

$$
y_k=\tilde C\xi_k.
$$

增量形式有两个好处：直接限制转角/力矩变化率，并通过 `u_{k-1}` 保持控制连续。

### 7.3 预测矩阵

预测时域 `Np`、控制时域 `Nc`，且 `Np>Nc`。堆叠：

$$
Y_k=[y_{k+1}^T,\ldots,y_{k+N_p}^T]^T,
$$

$$
\Delta U_k=[\Delta u_k^T,\ldots,
\Delta u_{k+N_c-1}^T]^T.
$$

递推得到：

$$
Y_k=\Phi\xi_k+\Theta\Delta U_k+\Gamma K_k,
$$

其中：

$$
\Phi=
\begin{bmatrix}
\tilde C\tilde A\\
\tilde C\tilde A^2\\
\vdots\\
\tilde C\tilde A^{N_p}
\end{bmatrix},
$$

$$
\Theta=
\begin{bmatrix}
\tilde C\tilde B&0&\cdots&0\\
\tilde C\tilde A\tilde B&\tilde C\tilde B&\cdots&0\\
\vdots&\vdots&\ddots&\vdots\\
\tilde C\tilde A^{N_p-1}\tilde B&
\tilde C\tilde A^{N_p-2}\tilde B&\cdots&
\tilde C\tilde A^{N_p-N_c}\tilde B
\end{bmatrix}.
$$

`ΓKk` 是未来曲率序列的已知扰动项。论文式(32)主要写出 `Φξ+ΘΔU`，实现时不能忘记曲率前馈。

### 7.4 代价函数展开

$$
J=\|Y_k-Y_{ref}\|_{\bar Q}^2+
\|\Delta U_k\|_{\bar R}^2,
$$

$$
\bar Q=I_{N_p}\otimes Q,
\qquad
\bar R=I_{N_c}\otimes R.
$$

定义：

$$
e_0=\Phi\xi_k+\Gamma K_k-Y_{ref}.
$$

则：

$$
J=(e_0+\Theta\Delta U)^T\bar Q
(e_0+\Theta\Delta U)+
\Delta U^T\bar R\Delta U.
$$

展开并去掉与决策变量无关的常数：

$$
J=\frac12\Delta U^TH\Delta U+f^T\Delta U,
$$

$$
H=2(\Theta^T\bar Q\Theta+\bar R),
$$

$$
f=2\Theta^T\bar Qe_0.
$$

约束包括：

$$
\Delta u_{min}\le\Delta U\le\Delta u_{max},
$$

$$
u_{min}\le u_{k-1}+S\Delta U\le u_{max},
$$

以及相平面相关的非线性约束。求解后只执行 `ΔU*` 的第一组三个量，再滚动到下一个时刻。

<a id="S006"></a>
**Source:** p.5 S006, Eq.(25)–(39)

**Original:** “每一时刻只取 ΔUk 的第一项作为实际控制增量，从而实现滚动优化。”

**中文:** MPC 的关键不是一次规划完整轨迹，而是每个 0.01 s 用新状态重新规划并只相信最近的一步。

## 8. 相平面转角约束与侧偏角预测减速

### 8.1 前后轴为什么要同号

论文相平面分析得到：高速时前后轴同向且角度差不能过大，才容易保留稳定点。约束写为：

$$
\delta_f\delta_r\ge0,
$$

$$
-\rho(v_x,\mu)\le\delta_f-\delta_r
\le\rho(v_x,\mu).
$$

`ρ` 由表 1 数据三次插值得到。车速越高、附着越低，允许的前后轴转角差越小。

<a id="T001"></a>
### 原文表 1：前后轴最大转角差

**Placed near:** p.6 S007
**Source:** p.6 Table 1

![原文表1](assets/table01_steer_difference.png)

**Reading note:** 例如 `μ=0.35,v=20 m/s` 时最大差约 3°，不是固定常数。

> 易错点：原文式(41)和文字要求乘积 `≥0`，OCR 提取的式(42)出现 `≤0`。本复现以式(41)、图 5 和文字物理含义为准采用同号约束。

### 8.2 三点二次预测

令相对当前时刻步长为 `s`：

$$
\beta(s)=c_1s^2+c_2s+c_3.
$$

用 `s=-2h,-h,0` 三点：

$$
\begin{bmatrix}
\beta_{-2}\\\beta_{-1}\\\beta_0
\end{bmatrix}
=
\begin{bmatrix}
4h^2&-2h&1\\
h^2&-h&1\\
0&0&1
\end{bmatrix}
\begin{bmatrix}c_1\\c_2\\c_3\end{bmatrix}.
$$

不必每次求逆，直接消元：

$$
c_3=\beta_0,
$$

$$
c_1=\frac{\beta_{-2}-2\beta_{-1}+\beta_0}{2h^2},
$$

$$
c_2=\frac{\beta_{-2}-4\beta_{-1}+3\beta_0}{2h}.
$$

论文预测步数：

$$
s_n=\left\lceil\frac{0.016v_x}{T}\right\rceil,
$$

再计算：

$$
\beta_n=c_1(s_nh)^2+c_2(s_nh)+c_3.
$$

### 8.3 期望速度

$$
v_d=v_p+k_1|\beta|+k_2|\beta_n|,
$$

论文取 `k1=-6,k2=-5`：

$$
v_d=v_p-6|\beta|-5|\beta_n|.
$$

这不是“侧偏越大越加速”，所以实现时必须保留负号。

纵向 PI：

$$
e_v=v_d-v_x,
$$

$$
\sum F_x=K_pe_v+K_i\int e_vdt.
$$

<a id="F002"></a>
### 原文图 7：纵向双环控制

**Placed near:** p.7 S008
**Source:** p.7 Fig.7

![原文图7](assets/fig07_longitudinal_control.png)

**Reading note:** 外环根据侧偏角修正规划速度，内环 PI 跟踪修正速度。

## 9. 下层控制量分配

### 9.1 Ackermann 四轮转角

设轴距 `L`、轮距 `B`，前后轴等效转角 `δf/δr`。定义：

$$
q=\tan\delta_f-\tan\delta_r.
$$

由四轮绕同一瞬时转向中心的几何关系：

$$
\tan\delta_{fl}=
\frac{\tan\delta_f}{1-\frac{B}{2L}q},
$$

$$
\tan\delta_{fr}=
\frac{\tan\delta_f}{1+\frac{B}{2L}q},
$$

$$
\tan\delta_{rl}=
\frac{\tan\delta_r}{1-\frac{B}{2L}q},
$$

$$
\tan\delta_{rr}=
\frac{\tan\delta_r}{1+\frac{B}{2L}q}.
$$

当 `δr=0` 时退化为普通前轮 Ackermann；当 `δf`、`δr` 同号且接近时，`q` 变小，车辆更接近蟹行。

<a id="F003"></a>
### 原文图 8：Ackermann 转向几何

**Placed near:** p.7 S009
**Source:** p.7 Fig.8

![原文图8](assets/fig08_ackermann_geometry.png)

### 9.2 纵向力如何产生横摆力矩

决策变量：

$$
\xi=[F_{xfl},F_{xfr},F_{xrl},F_{xrr}]^T.
$$

总纵向力：

$$
F\xi=\sum F_x,
$$

$$
F=[\cos\delta_{fl},\cos\delta_{fr},
\cos\delta_{rl},\cos\delta_{rr}].
$$

各轮位置 `(x_i,y_i)` 与轮力方向给出：

$$
M_{z,i}=x_iF_{xi}\sin\delta_i-y_iF_{xi}\cos\delta_i.
$$

因此：

$$
E=
\begin{bmatrix}
a\sin\delta_{fl}-\frac B2\cos\delta_{fl},&
a\sin\delta_{fr}+\frac B2\cos\delta_{fr},&
-b\sin\delta_{rl}-\frac B2\cos\delta_{rl},&
-b\sin\delta_{rr}+\frac B2\cos\delta_{rr}
\end{bmatrix},
$$

$$
E\xi=\Delta M_z.
$$

### 9.3 三个优化目标

横摆力矩跟踪：

$$
J_1=w_1\left(\frac{E\xi-\Delta M_z}{\Delta M_z}\right)^2.
$$

纵向力跟踪：

$$
J_2=w_2\left(\frac{F\xi-\sum F_x}{\sum F_x}\right)^2.
$$

轮胎利用率：

$$
J_3=w_3\sum_i\frac{F_{xi}^2+F_{yi}^2}
{\mu^2F_{zi}^2}.
$$

用 `Fyi=kiFxi`：

$$
J_3=w_3\sum_i
\frac{(1+k_i^2)F_{xi}^2}{\mu^2F_{zi}^2}
=w_3\xi^TG^TG\xi.
$$

组合并去常数项：

$$
\min_\xi\frac12\xi^TH'\xi+f'^T\xi,
$$

$$
H'=\frac{2w_1E^TE}{(\Delta M_z)^2}
+\frac{2w_2F^TF}{(\sum F_x)^2}
+2w_3G^TG,
$$

$$
f'=-\frac{2w_1E^T}{\Delta M_z}
-\frac{2w_2F^T}{\sum F_x}.
$$

### 9.4 电机约束

轮力与电机转矩：

$$
F_{xi}=\frac{T_i}{r_w}.
$$

峰值与变化率共同给出：

$$
\max\left(\frac{T_{min}}{r_w},
\frac{T_{i,k-1}-\dot T_{max}T_s}{r_w}\right)
\le F_{xi},
$$

$$
F_{xi}\le
\min\left(\frac{T_{max}}{r_w},
\frac{T_{i,k-1}+\dot T_{max}T_s}{r_w}\right).
$$

<a id="S007"></a>
**Source:** p.8–9 S010, Eq.(48)–(67)

**Original:** “第三部分旨在最小化轮胎利用率，从而提高车辆的稳定裕度和操作性。”

**中文:** 下层不是简单平均分配，而是在满足总需求的同时让最危险车轮少承担一些力。

## 10. 论文实验设计与结果分析

### 10.1 参数

<a id="T002"></a>
### 原文表 2：车辆参数

**Source:** p.9 Table 2

![原文表2](assets/table02_vehicle_parameters.png)

<a id="T003"></a>
### 原文表 3：控制器参数

**Source:** p.9 Table 3

![原文表3](assets/table03_controller_parameters.png)

### 10.2 双移线

条件：`μ=0.35`、目标速度 `20 m/s`。先验证修正 Dugoff 轮胎力和垂向载荷，再比较：

- A：无转角约束、无减速；
- B：只限制转角；
- C：转角约束 + 侧偏预测减速。

论文报告 C 的最大横向误差为 2.76 m，相对 A 降低 29.8%，平均误差降低 46.2%；同时转角更平滑、振荡更少、附加横摆力矩利用更充分。

<a id="S008"></a>
**Source:** p.10–11 S011

**Original:** “该方法的最大横向误差仅为 2.76 m，与 A 方案相比，降低了 29.8%。”

**中文:** 作者把最大误差改善作为主要性能证据，但没有公开平均误差的具体定义，也没有给出权重矩阵。

### 10.3 高速超车

两段五次多项式完成左变道和右变道，速度 20 m/s、`μ=0.35`。论文报告：

- 横向误差小于 0.18 m；
- 航向角误差低于 8°；
- 质心侧偏角低于 5°；
- 速度跟踪良好；
- 转矩满足执行器约束；
- 横摆力矩分配误差主要出现在快速过渡时段。

<a id="S009"></a>
**Source:** p.11–12 S012

**Original:** “系统跟踪误差的累计效应会显著增加执行器饱和风险。”

**中文:** 这是论文很重要的自我限制：上层需求作为软目标而非硬等式时，下层可能为了轮胎利用率牺牲瞬时力矩跟踪。

### 10.4 应怎样阅读这些结果

不能只看路径曲线“差不多重合”。至少需要同时检查：

1. 误差峰值和 RMS；
2. 侧偏角和横摆角速度；
3. 最终是否回到目标车道；
4. 转角、转矩是否饱和；
5. 请求和执行横摆力矩是否一致；
6. 轮胎估计模型在饱和区是否仍可信。

## 11. 从论文公式到当前代码的逐项映射

| 论文内容 | 当前代码 | 类型 | 说明 |
|---|---|---|---|
| Frenet 路径误差 | `referencePath`、`ey/epsi` | 等价结构 | 路径用 `tanh` 拟合，原始采样未公开 |
| `tpre=0.016Vx` | `xPreview=x+vx*(0.016*vx)` | 等价物理量 | 用未来距离预瞄航向和曲率 |
| 上层 `[δf,δr,ΔMz]` | `uMpc` | 等价控制自由度 | 保留三变量 |
| `Np=8,Nc=3` 完整 MPC | `solveSmallQP` | 简化 | 当前为首步有界 QP，未显式构造 `Φ/Θ` |
| 相平面 `δfδr≥0` | 异号时修改后轴符号 | 等价约束结果 | 未使用原文 `fmincon` 非线性约束 |
| `|δf-δr|≤ρ(v,μ)` | `phaseIndex` 缩放 + 后轮比例 | 近似 | 未按表 1 插值 `ρ` |
| 三点二次侧偏预测 | `3βk-3βk-1+βk-2` | 简化 | 是等间隔下一步二次外推，不是完整 `sn` 步预测 |
| `vd=vp-6|β|-5|βn|` | `vDes` | 等价 |
| PI 纵向力 | `speedInt/tBase` | 标定实现 | 额外乘经验尺度映射到车轮转矩 |
| Ackermann 式(48)–(51) | `ackermann` | 等价 |
| 下层 `J1+J2+J3` QP | 轮荷加权 + 差动转矩 | 简化 | 保留轮荷优先级和横摆力矩，但没有三目标 QP |
| 电机峰值/变化率 | `min/max` 和每步 ±10 N·m | 等价约束 |
| 修正 Dugoff | `postprocess_results` 线性+饱和 | 简化验证 | 控制器实际轮胎由 CarSim 计算 |
| 垂向载荷式(21)–(24) | `estimateLoads` | 简化验证 | 采用准静态载荷转移 |

这种映射必须公开。否则读者可能误以为代码已经逐项实现了论文全部优化问题。

## 12. 原文结论与批判性阅读

<a id="S010"></a>
**Source:** p.12 S013

**Original:** “该方法有效兼顾了跟踪精度和稳定性需求。”

**中文:** 仿真支持该结论，但证据仍限于 CarSim、低附着双移线和超车；论文也明确把实车试验留作后续工作。

阅读时应保留三点判断：

1. 方法创新主要在“协调”，不是发明新的车辆模型；
2. 结果依赖未公开权重和模型参数，可重复性有限；
3. 相平面约束、预测减速和轮胎利用率分配的组合具有工程价值，但完整实时计算量需要进一步报告。

## 术语表

| 术语 | 含义 |
|---|---|
| 4WID | Four-Wheel Independent Drive，四轮独立驱动 |
| 4WIS | Four-Wheel Independent Steering，四轮独立转向 |
| Frenet | 以参考路径切向/法向建立的局部坐标系 |
| `β` | 质心侧偏角，速度方向与车身纵轴的夹角 |
| `r` | 横摆角速度 |
| `ΔMz` | 通过左右纵向力差产生的附加横摆力矩 |
| 轮胎利用率 | 轮胎实际合力与 `μFz` 能力的比值 |
| expanded parse | CarSim 将 Run 及全部引用展开后的 `Run_all.par` |

## 来源说明

本文档的原文锚点和摘录来自仓库中的[论文 PDF](../../基于分层式MPC的分布式四轮驱动车辆轨迹跟踪控制方法_肖跃.pdf)。完整块映射见 [`source_map.json`](source_map.json)，公式/提取不确定项见 [`translation_notes.md`](translation_notes.md)。
