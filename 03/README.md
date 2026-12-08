# 轮胎与轮土力学

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [02](../02/README.md)

> **本地导航**：[证据与冻结总账](../10/terrain-evidence.md) · [下一章：04 二维轮地能力估计与 TinyMLP](../04/README.md) · [05 最优工作滑移率与驱动防滑](../05/README.md) · [变量参数公式素材](../10/README.md) · [代码入口出处](../11/README.md) · [机器溯源清单](../10/terrain-references.json)

---

## 1. 学习目标

学完本章后，应能以硕士车辆动力学与控制视角清晰回答以下五个问题：

1. **为什么不能把车轮驱动力矩除以半径直接当成“净牵引力 $F_x$”？** 能从单轮旋转动力学出发，准确区分净接地纵向力 $F_x$、滚动阻力矩等效反力 $R=-M_{yRR}/r_w$、以及扭矩等效地面反力 $Q=F_x+R=(T_m-J_w\dot\omega)/r_w$。
2. **软土接触（Bekker–Wong / Janosi–Hanamoto / TMRW）与刚性铺装充气胎（联合滑移表胎）在力-滑移曲线、滚阻量级与联合滑移耦合上存在哪些本质物理差异？**
3. **无轮端六维力传感器时，仅凭电机力矩、轮速与 IMU 为什么无法把 $F_x$ 与 $M_{yRR}$ 在线唯一分离？** 理解轮端单方程不可观性与整车平面三自由度平衡中的一维零空间结构。
4. **现行冻结代码如何将实测信号转化为因果可观的 $\widehat Q$、驱动滑移率 $s$ 与侧偏角 $\alpha$？** 区分“通用轮土理论”与“冻结实现中的实际离散方程”。
5. **外部公开单轮土槽数据（Pavlov–Johnson, 2024）与本课题仿真数据（CarSim 2024.0 TMRW / Touring 表胎）的真实证据边界在哪里？** 避免将缩尺制动/滑溜数据或同源仿真误作实车正驱动物理验证。

---

## 2. 物理直觉

### 2.1 铺装轮胎与越野软土：两种截然不同的“推地”机理

在刚性铺装路面（如沥青或混凝土）上，轮胎胎面像一层高刚度弹性刷毛，在接地区内先发生弹性剪切变形，超过库仑附着极限后转入局部滑移。因此，铺装轮胎的纵向力 $F_x(s)$ 往往在较低滑移率（例如 $\alpha=0$ 时约 $s\approx 0.15\text{–}0.22$）达到明显峰值，随后进入负斜率下降段；同时其滚动阻力相对法向载荷很小（约 $0.4\%\text{–}1.5\%\,W$）。

在可变形软土（松砂、泥壤、农田软土）上，车轮不仅要剪切土壤，还会把土壤向下压实形成车辙沉陷 $z$。这带来三个深刻后果：

- **巨大的压实滚动阻力 $R$**：车轮前进时不断“爬出”自己压出的前端土壤坡面，形成阻碍滚动的弯矩 $M_{yRR}<0$。在冻结标定软土 `S` 上，单轮静态等效滚阻可达约 $127\text{–}216\text{ N}$（占轮载约 $4.8\%\text{–}5.6\%$），而硬土 `H` 仅约 $5\text{–}9\text{ N}$（不到 $0.3\%\,W$）。
- **“没有尖锐峰值”的缓升反力曲线**：随着滑移率 $s$ 增大，土壤剪切位移 $j$ 沿接地区累积，剪应力按指数规律 $1-\exp(-j/K_s)$ 渐近饱和，但沉陷引起的接触弧与阻尼也在演变，结果软土的 $F_x(s)$ 与 $Q(s)$ 在很宽的滑移区间（直至 $s=0.50$）都可能缓慢上升或平台化，而不是像铺装胎那样快速掉头下降。
- **纵横向强耦合的非椭圆畸变**：由于同一块正在发生塑性流动与沉陷的土体同时承担推力与侧向支撑，当纵向滑移率增大时，不仅纵力变化，侧向力 $F_y(s,\alpha)$ 会沿滑移轨迹发生显著衰减或非线性重分布；用零滑移锚定的静态摩擦椭圆去切分纵横向能力，在低滑移区可能过度保守（假不可行），在高滑移区则可能系统性高估侧向余量（假可行）。

### 2.2 电机看见的是 $Q$，车身看见的是 $F_x$

把车轮当成一个隔离体来看：
- 电机输出的实际电磁/驱动力矩 $T_m$（以及被动制动/轴承阻力矩 $T_b$）要同时克服三件事：**推动车身的净接地力力矩 $r_w F_x$**、**压实土壤造成的滚动阻力矩 $-M_{yRR}$**、以及**改变车轮自身旋转动能的惯性力矩 $J_w\dot\omega$**。
- 因此，驱动电机端通过力矩平衡唯一“感知”到的地面总反力是 $Q = F_x + R$（扭矩等效地面反力），而不是净推力 $F_x$。
- **切忌重复扣除滚阻**：在 CarSim TMRW 与冻结控制器口径中，$F_x$ 已经是轮坐标下的**净接地纵向力**（推车身的有效力），$Q = F_x + R$ 是**毛/扭矩等效反力**。绝对不能把 $F_x$ 再减一次 $R$，也不能把 $Q$ 当成推进车身的净力。

---

## 3. 变量、单位与核心假设

### 3.1 核心变量表（严格 SI 单位，车轮顺序 FL, FR, RL, RR）

| 符号 | 物理含义 | 单位 | 符号约定与实现说明 |
|---|---|---|---|
| $F_{x,i}$ | 第 $i$ 轮轮坐标系净纵向接地力 | $\text{N}$ | 前进为正；**已扣除压实阻力效应**，不可再次减 $R$ |
| $F_{y,i}$ | 第 $i$ 轮轮坐标系侧向接地力 | $\text{N}$ | 按左向为正（ISO 车体系 $x$ 前、$y$ 左、$z$ 上） |
| $W_i$（或 $F_{z,i}$） | 第 $i$ 轮法向载荷 | $\text{N}$ | 向上为正；控制器静态名义值前轮 $3843.226\text{ N}$、后轮 $2648.286\text{ N}$，名义均值 $W_0=3245.756\text{ N}$ |
| $M_{yRR,i}$ | 原生仿真输出的带符号滚动阻力矩 | $\text{N}\cdot\text{m}$ | 阻碍前进滚动时 $M_{yRR,i}\le 0$ |
| $R_i$ | 滚动阻力矩等效纵向反力 | $\text{N}$ | $R_i = -M_{yRR,i}/r_w \ge 0$（软土）；铺装按加载半径 $r_{\mathrm{load}}$ 与参考臂 $r_e$ 换算 |
| $Q_i$ | 扭矩等效地面反力（毛反力） | $\text{N}$ | $Q_i = F_{x,i} + R_i = (T_{m,i} + T_{b,i} - J_w\dot\omega_i)/r_w$（被动制动显式计入时） |
| $\widehat Q_i$ | 在线因果滤波重构的扭矩等效反力 | $\text{N}$ | 代码字段名历史沿用 `obs.Fx_f`，物理意义为滤波后的 $\widehat Q_i$ |
| $\widehat R_i$（或 $r_{c,i}$） | 控制器命令换算用的模型滚阻先验 | $\text{N}$ | 净力命令 $f_i$ 转力矩命令 $T_{c,i}=r_w(f_i+\widehat R_i)$；仅扣除一次 |
| $T_{m,i}, T_{c,i}, T_{b,i}$ | 实际驱动力矩、指令力矩、制动/轴承矩 | $\text{N}\cdot\text{m}$ | 零制动压力下原生存在 $T_{b,i}=-0.5\text{ N}\cdot\text{m}$ 被动阻力矩 |
| $r_w, r_e$ | 软土刚性轮半径 / 铺装有效滚动半径 | $\text{m}$ | 软土 $r_w = 0.292\text{ m}$；铺装计分参考臂 $r_e = 0.353\text{ m}$ |
| $J_w$ | 控制器采用的有效车轮转动惯量 | $\text{kg}\cdot\text{m}^2$ | $J_w = 0.89\text{ kg}\cdot\text{m}^2$（非简单替换原生轮胎 $0.8$ + 转子 $0.0226$） |
| $\omega_i, \dot\omega_i$ | 车轮角速度、角加速度 | $\text{rad/s},\ \text{rad/s}^2$ | 前滚为正；原生导出 `AVy` 单位 rpm 需乘 $2\pi/60$ |
| $v_{w,i}$ | 轮坐标系下轮心纵向速度 | $\text{m/s}$ | $v_{w,i}=u_{x,i}\cos\delta_i+u_{y,i}\sin\delta_i$ |
| $\kappa_{e,i}, s_i$ | 编码器滑移率、正向驱动滑移率 | 无量纲 | $\kappa_e=(r_w\omega-v_w)/\max(|v_w|,1)$；$s=\kappa_e/[1+\max(\kappa_e,0)]$ |
| $\alpha_i, \delta_i$ | 轮胎侧偏角、车轮前束/转角 | $\text{rad}$（查表用 $\text{deg}$） | 前轮 $\delta=k_\delta \delta_{sw}$，$k_\delta=0.00105850987\text{ rad/deg}$；后轮规划转角 $0$ |
| $\sigma, \tau_s, z, j$ | 土壤法向应力、剪应力、沉陷、剪切位移 | $\text{Pa},\ \text{Pa},\ \text{m},\ \text{m}$ | Bekker 压力-沉陷与 Janosi–Hanamoto 剪切模型变量 |
| $k_c, k_\phi, n, c_s, \phi, K_s$ | Bekker–Wong 土壤力学参数 | 见第 3.2 节 | CarSim TMRW 标定参数（硬土 `H` vs 软土 `S`） |
| $P_u, P_s, P_R, P_J$ | 有效推进、滑转剪切、滚阻、旋转惯性功率 | $\text{W}$ | $T_m\omega = P_u + P_s + P_R + P_J$ |

### 3.2 标定土壤参数与关键模型假设

冻结稿补充材料表 S3（`SC2D_TYC_source/supplement/full_parameters.tex:24-31`，来源 PR #71 `67ea7bc22a5810970c6afb166565faa7cd5b4a3c`）记录了两套核心标定土壤参数（刚性凸齿轮半径 $r_w=0.292\text{ m}$、轮宽 $b_w=0.175\text{ m}$、凸齿高 $h_g=0.010\text{ m}$）：

| 土壤参数 | 硬土 `H`（Firm） | 软土 `S`（Soft） | 单位（仿真器 kN 口径） |
|---|---|---|---|
| 沉陷指数 $n$ | $0.5$ | $0.8$ | 无量纲 |
| 黏聚模量 $k_c$ | $1000$ | $16.5$ | $\text{kN/m}^{n+1}$ |
| 摩擦模量 $k_\phi$ | $500000$ | $911$ | $\text{kN/m}^{n+2}$ |
| 内摩擦角 $\phi$ | $40.3645$ | $25.6$ | $\text{deg}$ |
| 黏聚力 $c_s$ | $3.71$ | $3.71$ | $\text{kPa}$ |
| 剪切变形模量 $K_s$ | $2.1$ | $2.1$ | $\text{cm}$ |
| 土壤重度 $\gamma_s$ | $15.7$ | $15.7$ | $\text{kN/m}^3$ |

**关键假设与边界（通用机理 vs 现行实现）**：
1. **单轮稳态扫描 vs 整车动态接触**：离线响应库 `S-LIB` 在定速 $5\text{ m/s}$、零外倾 $\gamma=0^\circ$、首遍压实条件下扫掠；而整车 CarSim TMRW 闭环包含动态车速（约 $3.6\text{–}13.3\text{ m/s}$）、动态外倾（如 U1 中 $-2.79^\circ$ 至 $-2.04^\circ$）、动态载荷转移以及后轮压过前轮车辙的多遍效应（multipass）。
2. **铺装与软土并非同一物理轮胎**：铺装 3 场使用的是 CarSim 2024.0 内置 `Touring 225/60 R18` 联合滑移表胎（有效滚动半径 $r_e=0.353\text{ m}$，摩擦缩放倍率 $0.5/1.0$ 属于轮胎表相似缩放因子，而非真实测量的路面附着系数），软土 8 场使用的是 23 英寸刚性凸齿轮 TMRW（$r_w=0.292\text{ m}$）。**当前尚无已核证的“同一物理轮胎在刚性铺装与可变形软土之间连续切换”的后端模型**（对应 `SOT_CURRENT.md` §3.5 与 X5 阻断）。
3. **固定分轮土壤配置**：CarSim 2024.0 内置 TMRW 土壤卡片按车轮绑定且全道路恒定，不能在单次运行中按接触点空间坐标动态更换土壤且保留变形历史（因此空间突变工况 X1–X4 保持 `HOLD`）。

---

## 4. 逐步公式推导（标明“通用机理”与“现行实现”对应关系）

### 4.1 车轮旋转动力学与扭矩等效地面反力 $Q$

**[通用机理]** 对单个刚性驱动轮列绕轮轴的角动量定理：
$$
J_w \dot\omega_i = T_{m,i} + T_{b,i} + M_{yRR,i} - r_w F_{x,i}
$$
其中 $M_{yRR,i}\le 0$ 为滚动阻力矩，$T_{b,i}\le 0$ 为制动及轴承阻力矩。定义等效滚动阻力 $R_i \triangleq -M_{yRR,i}/r_w \ge 0$，整理得：
$$
Q_i \triangleq F_{x,i} + R_i = F_{x,i} - \frac{M_{yRR,i}}{r_w} = \frac{T_{m,i} + T_{b,i} - J_w \dot\omega_i}{r_w}
$$

**[现行实现对应]**
- 在控制器在线观测函数 `alignment_observe.m`（PR #71 `67ea7bc22a5810970c6afb166565faa7cd5b4a3c`：`tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_observe.m:8-15`）中，**仅使用电机驱动力矩 $T_{m,i}$ 与轮速 $\omega_i$，未在观测方程里显式扣除 $-0.5\text{ N}\cdot\text{m}$ 被动制动矩**（该被动制动矩在 TinyMLP 的门控有效位 `nn_state.m:9` 中用作“无主动制动”判据 `abs(brake+0.5)<=1e-9`）。
- 为了消除对轮速直接微分带来的相位错位与高频放大，代码对轮速 $\omega$ 和电机力矩 $T_m$ 施加**完全相同时间常数 $\tau_\omega=0.02\text{ s}$ 的一阶低通滤波**，再以匹配差分算得角加速度与瞬时反力，最后用 $\tau_Q=0.03\text{ s}$ 二次低通平滑：
$$
\begin{aligned}
a_\omega &= \frac{\tau_\omega}{\tau_\omega + \Delta t},\qquad
\omega_{f,k} = a_\omega \omega_{f,k-1} + (1-a_\omega)\omega_k,\qquad
T_{f,k} = a_\omega T_{f,k-1} + (1-a_\omega)T_{m,k},\\
\dot\omega_{f,k} &= \frac{\omega_{f,k} - \omega_{f,k-1}}{\Delta t},\qquad
Q_k^{\mathrm{raw}} = \frac{T_{f,k} - J_w \dot\omega_{f,k}}{r_w},\\
b_Q &= \frac{\tau_Q}{\tau_Q + \Delta t},\qquad
\widehat Q_k = b_Q \widehat Q_{k-1} + (1-b_Q) Q_k^{\mathrm{raw}}.
\end{aligned}
$$
- **离线铺装受力换算差异（审慎区分）**：在铺装表胎离线标定与回放中（PR #72 `2d13334e...`：`paper/SROC_Manuscript/research/20261208/workpoint_replay/REPORT.md:34` 与 `estimator_replay/REPORT.md:13`），考虑充气胎垂直压缩后的真实加载半径 $r_{\mathrm{load}}=0.364 - \mathrm{CmpT}/1000$（稳态表近似 $0.364 - F_z/278000\text{ m}$）与参考滚动半径 $r_e=0.353\text{ m}$，扭矩等效反力定义为：
$$
Q_{\mathrm{paved}} = \frac{r_{\mathrm{load}} F_x - M_{yRR}}{r_e}, \qquad R_{\mathrm{paved}} = Q_{\mathrm{paved}} - F_x.
$$

### 4.2 Bekker–Wong / Janosi–Hanamoto 软土本构关系

**[通用机理]** 在经典地面力学（Wong, 2022；CarSim TMRW 内核）中，接触弧上任意角度 $\theta$ 处的法向压力 $\sigma(\theta)$ 与切向剪应力 $\tau_s(\theta)$ 满足：
$$
\sigma(z) = \left(\frac{k_c}{b_w} + k_\phi\right) z^n, \qquad
\tau_s(j) = (c_s + \sigma \tan\phi)\left[1 - \exp\!\left(-\frac{j}{K_s}\right)\right]
$$
其中沉陷 $z(\theta)$ 由入土角 $\theta_1$、离土角 $\theta_2$ 和最大沉陷 $z_0$ 决定；沿接触弧积分剪切速率即可得到滑移引起的累积剪切位移 $j(\theta)$。对整个接触面积分法向与切向应力在轮坐标系三个方向上的投影，即得稳态 $(F_x, F_y, W, M_{yRR})$。

**[现行实现对应]**
- **控制器内不实时求解 Bekker–Wong 接触积分**！上述本构关系仅在 **CarSim 2024.0 TMRW 物理被控对象（Plant）** 以及**离线单轮稳态扫掠建库**阶段运行。
- 在线控制器仅通过以下两类降维/查表结构间接使用其物理结果：
  1. 两族归一化反力形状 $g_H(s), g_S(s)$ 与线性滚阻先验 $R_H(W)=[0.00376709W-3.98010]_+\text{ N}$、$R_S(W)=[0.124505W-154.398]_+\text{ N}$；
  2. 离散单轮响应库 `dev_bank` / `S-LIB` / `P-LIB` 的分段 PCHIP 或三线性插值查询（详见 [第 04 章](../04/README.md)）。

### 4.3 驱动功率四分拆与滑转损耗定义

**[通用机理]** 将旋转平衡方程 $T_m = r_w F_x + (-M_{yRR}) + J_w\dot\omega$ 两端同乘车轮角速度 $\omega$（略去 $T_b$），把驱动电机瞬时输出功率精确分解为四项（冻结稿 Eq. (3)，`02_physics_capability.tex:20-23`）：
$$
T_m \omega = \underbrace{F_x v_w}_{P_u\text{：有效推进功率}}
+ \underbrace{F_x (r_w \omega - v_w)}_{P_s\text{：纵向滑转剪切功率}}
+ \underbrace{(-M_{yRR})\omega}_{P_R\text{：滚动阻力功率}}
+ \underbrace{J_w \omega \dot\omega}_{P_J\text{：车轮旋转动能变化率}}.
$$
验证恒等式：$P_u + P_s = F_x v_w + F_x r_w\omega - F_x v_w = r_w F_x \omega$，与旋转平衡完全闭合。

**[现行实现对应]**
- 论文闭环评分指标“纵向滑转损耗 $E_{\mathrm{slip}}$”由独立离线评分器 `rebuild_target_matrix.py:202` 与 `audit.py:189` 在 $[1,9)\text{ s}$（16,000 样本）上按原生输出通道事后积分（只累计正功率）：
$$
E_{\mathrm{slip}} = \sum_{k=2000}^{17999}\sum_{i=1}^{4} \bigl[F_{x,i,k}(r_{\mathrm{eff},i,k}\omega_{i,k} - v_{w,i,k})\bigr]_+ \Delta t
$$
其中软土用固定 $r_w=0.292\text{ m}$，铺装用原生有效滚动半径通道。
- **注意与 QP 内部功率项的区别**：PR #72 `interface/LOSSQP_ADDENDUM.md:107` 明确指出，QP 内部 `lossqp_terms` 展开的是基于在线代理力的局部功率 $P_{\mathrm{proxy}} = (\widehat Q - R_{\mathrm{roll}})(r_w\omega - v_w)$，而不是真值 $E_{\mathrm{slip}}$。

### 4.4 轮心运动学、滑移率转换与整车平面力/力矩平衡

**[现行实现：轮系速度与滑移定义]** 在 `alignment_slip.m:4-10`（PR #71 `67ea7bc2...`）与 `sroc_budget.m:15` 中，由车身速度 $(v_x, \hat v_y)$、滤波横摆率 $r_f$、前轮转角 $\delta = k_\delta \delta_{sw}$ 与轮心相对质心坐标 $(x_{w,i}, y_{w,i})$ 计算轮心速度：
$$
\begin{aligned}
u_{x,i} &= v_x - r_f y_{w,i}, \qquad u_{y,i} = \hat v_y + r_f x_{w,i},\\
v_{w,i} &= u_{x,i}\cos\delta_i + u_{y,i}\sin\delta_i,\qquad
v_{\mathrm{lat},i} = -u_{x,i}\sin\delta_i + u_{y,i}\cos\delta_i,\\
\kappa_{e,i} &= \frac{r_w \omega_i - v_{w,i}}{\max(|v_{w,i}|, 1)},\qquad
\alpha_i = \operatorname{atan2}\bigl(v_{\mathrm{lat},i},\ \max(v_{w,i}, 1)\bigr).
\end{aligned}
$$
再将编码器滑移率 $\kappa_{e,i}$（分母为轮心速度 $v_w$）转换为**驱动滑移率 $s_i$**（正驱动时分母为轮缘线速度 $r_w\omega$，保证 $s\in[0,1)$）：
$$
s_i = \frac{\kappa_{e,i}}{\max\bigl(1 + \max(\kappa_{e,i},0),\ 0.05\bigr)}.
$$
在无保护截断的正向前进驱动工况（$v_w \ge 1,\ r_w\omega \ge v_w > 0$）下，代入 $\kappa_e = (r_w\omega - v_w)/v_w$ 可得恒等式：
$$
s = \frac{(r_w\omega - v_w)/v_w}{1 + (r_w\omega - v_w)/v_w} = \frac{r_w\omega - v_w}{r_w\omega} = 1 - \frac{v_w}{r_w\omega}.
$$
反之，在铺装表胎查询 `nn_query.m:7-10` 中，需要将驱动滑移 $s\in(0,1)$ 反算回表胎坐标 $\kappa = s/(1-s)$。

**[通用机理与不可观性定理]** 四轮接触力合成为车身纵向推进力 $F_B$ 与绕质心横摆力矩 $M_z$（冻结稿 Eq. (4)，`02_physics_capability.tex:27-33`）：
$$
F_B = \sum_{i=1}^4 (F_{x,i}\cos\delta_i - F_{y,i}\sin\delta_i), \qquad
M_z = \sum_{i=1}^4 \bigl[x_i(F_{x,i}\sin\delta_i + F_{y,i}\cos\delta_i) - y_i(F_{x,i}\cos\delta_i - F_{y,i}\sin\delta_i)\bigr].
$$
结合车身侧向力平衡 $F_{Y,\mathrm{body}} = \sum_i(F_{x,i}\sin\delta_i + F_{y,i}\cos\delta_i)$，四个未知纵向力 $F_x\in\mathbb{R}^4$ 仅受**三条**平面静/动力学线性方程约束，记其系数矩阵为 $H\in\mathbb{R}^{3\times 4}$。因为 $\dim(\ker H) \ge 4 - 3 = 1$，任取非零向量 $h\in\ker H$，同时做如下扰动（冻结稿 Note S1，`notes_sc2d.tex:22`）：
$$
F_x \mapsto F_x + h, \qquad M_{yRR} \mapsto M_{yRR} + r_w h
$$
将**同时保持四个车轮旋转平衡（$Q$ 不变）以及整车纵、侧、横摆三个平面平衡方程完全不变**！这从数学上严格证明了：在缺少轮端测力计或滚动阻力本构先验时，仅靠电机力矩、轮速与平面 IMU 无法唯一辨识单轮净力 $F_{x,i}$ 与滚阻 $R_i$——这就是 `alignment_observe.m:20` 显式写入 `obs.net_force_observable = false` 的理论根源，也是第 04 章必须引入“联合响应库 $F_x, F_y, R$ 同步查询”的出发点。

---

## 5. 真实代码入口与调用/I/O

以下全部入口均核自 `yinghanyang44-yyh/offroad-2d-capability-lab` 冻结提交 `67ea7bc22a5810970c6afb166565faa7cd5b4a3c`（PR #71，2026-12-04），详见 [11_CODE_ENTRYPOINTS_MATERIAL.md](../11/README.md)。

| 模块角色 | 仓库内路径与行号 | 核心输入（SI 单位） | 核心输出 |
|---|---|---|---|
| Simulink S-function 入口 | `tests/SC2D-TINYMLP-FROZEN-20261204/sources/.../controller/m2_closed_sfun.m:1-39` | 16 路原生端口：`Vx` (km/h)、`Ay` (g)、`AVz` (deg/s)、4 轮 `AVy` (rpm)、4 轮 `My_Dr` (N·m)、4 轮 `My_Bk` (N·m)、`Ax` (g，略过) | 5 路输出：上一拍 `Dwork` 四轮力矩命令 (N·m) + 方向盘转角 (deg)；**本拍 `u_cmd[k]` 对应下一拍端口 `k+1`** |
| 轮端反应力观测器 | `tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_observe.m:1-21` | `s.om` (rad/s)、`s.T` (N·m)、`prm.dt=0.0005`、`prm.J=0.89`、`prm.r=0.292`、`tau_om=0.02`、`tau_F=0.03` | `obs.Fx_f`（实为滤波 $\widehat Q$，N）、`obs.om`、`obs.alph`、`obs.Fz`（静态轮载）、`obs.net_force_observable=false` |
| 轮系滑移与侧偏解算 | `tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_slip.m:1-11` | `omega` (4×1)、`vx`、`vy`、`r`、`steer_sw_deg`、`prm` | `kap`（编码器滑移 $\kappa_e$）、`alp`（侧偏角 $\alpha$，rad）、`vlong`（轮心纵速 $v_w$，m/s） |
| 软土标定双族查表 | `tests/OFFROAD2D-CARSIM-INTEGRATED-OPTIMIZATION-001/contact_v4.m:1-12` | `material` (`'H'`/`'S'`)、`W` (N)、`s`、`a` (deg) | 归一化线性插值力 `P = [Fx, Fy]`（N）与 `valid` 标志 |
| 铺装表胎坐标转换查询 | `tests/SC2D-TINYMLP-FROZEN-20261204/sources/.../nn_query.m:1-38` | `B`（`layer_1` 字典）、`W`、`s`、`alpha` (rad)、`v` (m/s)、`layer=1` | 2×3 矩阵 `[Fx, Fy, R]`：先转 `query=s/(1-s)`，再按 `sgn=sign(alpha)` 恢复 $F_y$ 符号，并对 $R$ 施加车速修正 $+0.00003\times 3.6 W (v - 4\cos\alpha)$ |

---

## 6. 在线传感与接触观测信号流

```mermaid
flowchart LR
    S["CarSim 16 路原生信号<br/>Vx, Ay, AVz, AVy(1:4), My_Dr(1:4), My_Bk(1:4)"]
    --> U["m2_closed_sfun.m<br/>单位转换至 SI (t >= 1 s 启用)"]
    U --> O["alignment_observe.m<br/>同常数 20 ms 滤波 T, omega<br/>Q = (Tf - J*od)/r -> 30 ms 滤波 Q_hat"]
    U --> K["tb_s2_sroc_step.m + alignment_slip.m<br/>估算 r_f, vy_hat -> 轮心速度 v_w<br/>解算 kappa_e, alpha"]
    K --> C["sroc_budget.m<br/>s_raw = kappa_e / max(1+max(kappa_e,0), 0.05)"]
    O --> C
    C --> N["送入第 04 章能力估计器<br/>SROC 区间 / dev_sustain / TinyMLP"]
```

**关键时序与时钟边界**（PR #72 `interface/REPORT.md:26-45`）：
- 采样周期 $\Delta t = 0.0005\text{ s}$（2 kHz），总仿真 $0\text{–}9\text{ s}$ 共 18,001 拍。
- $t < 1\text{ s}$（下标 $k=0\dots 2000$，含 $t=1.0\text{ s}$ 端口输出）为静置沉降段，输出零转矩；驱动评分窗为 $[1,9)\text{ s}$（下标 $2000\dots 17999$，16,000 样本），末速取 $t=9\text{ s}$。
- 实际交付力矩遵循 50 ms 一阶电机动态的二步 Adams–Bashforth（AB-2）离散规律，且存在精确 1 拍（$0.5\text{ ms}$）端口延迟。

---

## 7. 代表实验及证据边界

### 7.1 轮端平衡与功率闭合精度（同源仿真检验）

- **原生轮端平衡与功率闭合**（PR #71 冻结稿 Note S5，`notes_sc2d.tex:85`）：在 CarSim TMRW 原生闭环验证中，旋转力矩平衡残差的中位载荷归一化 RMS 为 $0.00154$（约 $0.154\%\,W$），归一化有符号平均功率闭合残差为 $0.00486$。
- **动态 $Q$ 观测误差诊断**（`origin/main` `75127298...` `docs/SOT_CURRENT.md` §13–§15，PR #63/#64）：在 S2 低滑移原生动态采集 CAP01（`S-LO`）与 CAP02（`S-BASE`）上，计入 $-0.5\text{ N}\cdot\text{m}$ 被动制动矩后，20 ms 非重叠因果窗口的 $|\widehat Q - Q_{\mathrm{native}}|$ 绝对偏差为：
  - CAP01（1,596 窗）：中位 $1.76\text{ N}$，P95 $3.01\text{ N}$，最大 $6.53\text{ N}$；
  - CAP02（1,600 窗）：中位 $2.04\text{ N}$，P95 $3.06\text{ N}$，最大 $7.28\text{ N}$。
  - **关键边界**：PR #63 的同刻负滑移对诊断还发现，即使 $|\Delta Q|$ 的 P95 仅 $4.82\text{ N}$，对应 $|\Delta F_x|$ 和 $|\Delta R|$ 的 P95 却分别达到 $45.04\text{ N}$ 与 $46.58\text{ N}$——再次以实证方式印证了“$Q$ 接近不等于 $F_x$ 与 $R$ 分别接近”。

### 7.2 外部公开物理台架数据的严格边界（Pavlov–Johnson, 2024）

依据 PR #72 `2d13334ef2571fd5d8a9643199af91c8ffeaa3ea` 的专项审计 `paper/SROC_Manuscript/research/20261208/physics/PHYSICS_EXTERNAL_DATA_AUDIT.md`（上游固定提交 `robomechanics/3d-terramechanics@55a6e92b35cb7a94530e47311fd7c4767fafb835`，MIT 许可）：

1. **冻结论文图 2 所选子集仅为制动/滑溜侧（$s\le 0$）**：上游传感器到轮系映射为 $F_{x,\mathrm{wheel}}=-F_{y,\mathrm{sensor}}$，冻结下游脚本按 `slip <= 0` 筛选，全部为制动拖拽与近零滑移工况；**绝不可对负滑移取绝对值冒充正驱动软土验证**（冻结稿 Note S5 第 89 行已作勘误限定）。
2. **未选用的正滑移子集（$s_P>0$）仅能作缩尺方向性辅助**：载荷仅 $13\text{–}30\text{ N}$（比整车 $2000\text{–}4250\text{ N}$ 小 100–200 倍）、车速仅约 $0.01\text{ m/s}$、$0<s_P<0.17$ 区间完全无采样，且导出的 `.mat`/`.csv` 缺失全部力矩通道，`.bag` 亦无电机力矩 $T_m$、$\dot\omega$ 或 $Q/R$ 分离通道。在该 44 点正滑移内部检验中，零滑移锚定椭圆在侧向力上系统性**高估** $+0.1604\,W$（光面轮）/ $+0.1302\,W$（有齿轮），在 $0.50\mu_{y,0}$ 侧向需求下呈现 14/44（光面）和 8/44（有齿）的假可行误判（PR #72 README 提醒：以全部 44 点作分母，条件假可行补遗待收）。
3. **当前公开物理数据缺口**：在检索全部主流开放平台后，**目前尚无任何公开物理单轮台架数据集**同时满足“正驱动滑移 + 非零侧偏角联合滑移 + 实测 $F_x,F_y,F_z$ + 独立 $T_m/\dot\omega/Q$ 通道 + 车辆尺度 + 清晰开放许可”。另外，`qishuny/3D-RFT-wheel@cdd8f8ff...` 因根目录无明确开源许可文件，本项目仅列为早期历史候选项，未并入任何冻结控制器。

---

## 8. 手算小例子与自测题

### 例题 3.1：单轮旋转平衡、反力重构与功率四分拆

**题目**：某软土工况下，右后轮（$r_w=0.292\text{ m},\ J_w=0.89\text{ kg}\cdot\text{m}^2$）瞬时处于正驱动加速状态：实测电机驱动力矩 $T_m = 180.0\text{ N}\cdot\text{m}$，被动制动矩忽略（$T_b=0$），轮速 $\omega = 30.0\text{ rad/s}$，轮角加速度 $\dot\omega = 15.0\text{ rad/s}^2$，轮心纵向速度 $v_w = 7.446\text{ m/s}$。若此时原生软土滚阻矩 $M_{yRR} = -43.8\text{ N}\cdot\text{m}$，求：
1. 驱动滑移率 $s$ 与编码器滑移率 $\kappa_e$；
2. 扭矩等效反力 $Q$、等效滚阻 $R$ 与净纵向接地力 $F_x$；
3. 电机总功率 $T_m\omega$ 及四项分拆功率 $P_u, P_s, P_R, P_J$，并校核闭合。

**分步手算**：
1. 轮缘线速度 $r_w\omega = 0.292 \times 30.0 = 8.760\text{ m/s}$。
   - 驱动滑移率：$s = 1 - \dfrac{v_w}{r_w\omega} = 1 - \dfrac{7.446}{8.760} = 1 - 0.850 = 0.150$（15%）。
   - 编码器滑移率：$\kappa_e = \dfrac{8.760 - 7.446}{7.446} = \dfrac{1.314}{7.446} \approx 0.17647$。校核 $\dfrac{\kappa_e}{1+\kappa_e} = \dfrac{0.17647}{1.17647} = 0.150 = s$。
2. 力学分解：
   - 扭矩等效地面反力：$Q = \dfrac{T_m - J_w\dot\omega}{r_w} = \dfrac{180.0 - 0.89 \times 15.0}{0.292} = \dfrac{180.0 - 13.35}{0.292} = \dfrac{166.65}{0.292} \approx 570.72\text{ N}$。
   - 滚动阻力等效反力：$R = -\dfrac{M_{yRR}}{r_w} = \dfrac{43.8}{0.292} = 150.00\text{ N}$。
   - 净纵向接地力：$F_x = Q - R = 570.72 - 150.00 = 420.72\text{ N}$。
3. 功率四分拆：
   - 电机输入总功率：$P_m = T_m \omega = 180.0 \times 30.0 = 5400.0\text{ W}$。
   - 有效推进功率：$P_u = F_x v_w = 420.72 \times 7.446 \approx 3132.7\text{ W}$（占比 $58.0\%$）。
   - 滑转剪切功率：$P_s = F_x(r_w\omega - v_w) = 420.72 \times 1.314 \approx 552.8\text{ W}$（占比 $10.2\%$）。
   - 滚动阻力功率：$P_R = (-M_{yRR})\omega = 43.8 \times 30.0 = 1314.0\text{ W}$（占比 $24.3\%$）。
   - 旋转动能变化率：$P_J = J_w\omega\dot\omega = 0.89 \times 30.0 \times 15.0 = 400.5\text{ W}$（占比 $7.4\%$）。
   - 闭合检验：$3132.7 + 552.8 + 1314.0 + 400.5 = 5400.0\text{ W} = P_m$。可见在软土上仅 $R$ 一项就消耗了近四分之一电机功率，若把 $Q=570.72\text{ N}$ 误当净牵引力，将高估有效推力 35.7%！

### 自测题 3.2：零空间不可观性与铺装滑移换算

1. **概念判断**：若四轮直行（$\delta_i=0$），前轮距 $t_f=1.480\text{ m}$、后轮距 $t_r=1.485\text{ m}$，试构造一个非零扰动向量 $h=[h_1, h_2, h_3, h_4]^T \in \mathbb{R}^4$，使得 $F_x \mapsto F_x + h$、$M_{yRR} \mapsto M_{yRR} + r_w h$ 不改变任何一轮的 $Q_i$、也不改变车身总纵力 $F_B$ 与总横摆力矩 $M_z$。
   - *参考提示*：直行时 $F_B$ 要求 $h_1+h_2+h_3+h_4=0$，$M_z$ 要求 $-\frac{t_f}{2}h_1+\frac{t_f}{2}h_2-\frac{t_r}{2}h_3+\frac{t_r}{2}h_4=0$（侧向方程恒满足 $0=0$），因此零空间甚至高达 2 维！例如取前后轴反对称的 $h=[+10, +10, -10, -10]^T\text{ N}$（前后轴力重分配）或交叉对角 $h=[+t_r, -t_r, -t_f, +t_f]^T$，均满足条件。
2. **数值自检**：在铺装道路上，若当前正向驱动滑移率 $s=0.130435$，查 `P-LIB` 表胎时 `nn_query.m` 输入的滑移坐标 `query` 应是多少？若车速从 $4\text{ m/s}$ 升至 $14\text{ m/s}$（$\alpha=0^\circ, W=3200\text{ N}$），`nn_query.m` L29 对滚阻 $R$ 施加的速度修正增量是多少？
   - *参考答案*：`query = s/(1-s) = 0.130435 / 0.869565 = 0.1500`；速度修正增量 $\Delta R = 0.00003 \times 3.6 \times 3200 \times (14 - 4) = 3.456\text{ N}$。
