# 最优工作滑移率与驱动防滑

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [03](../03/README.md)、[04](../04/README.md)

> **本地导航**：[上一章：04 二维轮地能力估计与 TinyMLP](../04/README.md) · [证据与冻结总账](../10/terrain-evidence.md) · [代表实验小表素材](../09/README.md) · [变量参数公式素材](../10/README.md) · [代码入口出处](../11/README.md) · [机器溯源清单](../10/terrain-references.json)

---

## 1. 学习目标

学完本章后，应能结合真实执行代码准确回答以下五个核心工程与理论问题：

1. **在没有明显峰值的软土曲线上，如何从能量与功率效率定义“最优工作滑移率边界 $s_{\mathrm{wz}}$”？** 掌握边际推进效率 $\eta_m(s)\ge 0.5$ 的推导及其如何导出硬土 $0.23$、软土 $0.12$ 的统一边界。
2. **为什么驱动防滑必须区分为“软能力上限（可买松弛）”与“硬工作区/R3 滑移恢复（不可买松弛）”两道防线？** 理解 R3 条件积分抗饱和机制、为什么退矩期间绝不施加反向制动转矩，以及 Routh 判据如何约束 $k_{\mathrm{contract}}$ 与 $k_p$。
3. **能力估计层如何具体喂入二次规划（QP）转矩分配器 `sroc_allocate.m`？** 讲清速率可达盒、95% 横摆中性推进地板、横摆走廊与两阶段决策窗（`traction_first` vs `r2`）的精确数学结构。
4. **现行冻结论文公式与实际跑出 11 场 33 组成绩的 MATLAB 源码之间存在哪些已核证差异？** 避免照搬论文简化表述而误解实跑优化目标。
5. **从 PR #69 与 PR #72 的消融与归因证据看，SC2D-TYC 的优势与物理瓶颈分别落在哪里？** 理解 H2 牵引差距、M3/U2 右后轮平台、U3 A0 去窗的牵引-横摆权衡，以及“最低可用滑移”尚未获证的边界。

---

## 2. 物理直觉

### 2.1 为什么软土不能用“最大牵引力点”当最优滑移率？

在铺装路面上，传统驱动防滑（ASR/TCS）常试图把车轮滑移率稳定在纵向力峰值处（$\partial F_x/\partial s = 0$，约 $s\approx 0.12\text{–}0.20$）。但在可变形软土上，由于剪切应力渐近增长且车辙沉陷演进，力-滑移曲线可能在 $s=0.12$ 之后依然缓慢上升到 $s=0.40\text{–}0.50$。如果控制器为了多抠出最后 3% 的牵引力而放任滑移率涨到 $0.45$，结果是：
- 轮缘线速度 $r_w\omega = v_w/(1-s)$ 暴涨至车速的近 2 倍，输入电机功率大部分变成搅碎土壤的**滑转剪切损耗 $P_s$** 与更深的沉陷；
- 同时轮胎侧向抓地力 $F_y(s,\alpha)$ 随滑移率升高而衰减，车辆在转向或异质路面上失去横向支撑与横摆可控性。

因此，真正合理的工程问题不是“$F_x(s)$ 什么时候不再增加”，而是**“多投入 1 W 电机功率去提高滑移率，能否换回至少 0.5 W 的车身有效推进功率？”**——这就是边际推进效率判据 $\eta_m(s) = \dfrac{dP_u/ds}{dP_m/ds} \ge 0.5$ 的物理直觉。

### 2.2 为什么防滑恢复（R3）不能只靠 QP 里的软惩罚？

如果只在 QP 目标函数里对超出软上限的力施加二次惩罚 $p_\sigma\|\sigma/F_0\|^2$，那么当整车纵向需求 $F_d=2600\text{ N}$ 很大或横摆误差很急时，QP 可以宁愿“掏钱买松弛 $\sigma_i>0$”来强行驱动一个已经严重打滑的车轮，导致空转飞车。同时，如果把防滑退矩直接写进能力估计积分器 $c$，又会污染“地面承载能力”的客观估计。

SC2D-TYC 的架构解耦非常清晰：
- **软授权 $h^s$**（含 TinyMLP 经 `nn_soft_gate` 替换后的软上限）：进入 QP 的可松弛约束 $f_i - \sigma_i \le h_i^s - \widehat R_i$，负责日常工况下的纵横向柔和协调与力矩分配；
- **硬授权 $\min(h^w, B_{\mathrm{auth}})$**：在构成 QP 盒约束**之前**就收紧轮端净力上界 `cap`，**不能被松弛买回**，并在有轮受限时将 95% 推进地板退为“左右对称的横摆中性可用力”，防止非打滑侧盲目补力把车甩偏。

---

## 3. 变量、单位与核心假设

| 符号 / 代码字段 | 物理含义 | 单位 | 冻结定值（PR #71 `67ea7bc2` & PR #67 `SC2D_PARAMETERS_CORE.json`） |
|---|---|---|---|
| $\eta_m(s),\ \eta_{\min}$ | 边际推进效率与下限阈值 | 无量纲 | $\eta_{\min} = 0.5$（全部工况统一） |
| $s_{\mathrm{wz},H},\ s_{\mathrm{wz},S}$ | 纯硬族 / 纯软族工作滑移边界 | 无量纲 | $0.23$（硬族 `H`）/ $0.12$（软族 `S`） |
| $s_{\mathrm{lat},i},\ s_{\mathrm{hi},i}$ | 侧向兼容滑移上限、综合工作点 | 无量纲 | $s_{\mathrm{hi},i}=\min(s_{\mathrm{wz},i}, s_{\mathrm{lat},i})$ |
| $s_{\mathrm{trig},i}$ | R3 滑移恢复触发门限 | 无量纲 | $s_{\mathrm{wz},i} + 0.03$（`nm_margin=0.03`） |
| $s_{\mathrm{band}},\ t_{\mathrm{dwell}}$ | R3 滑移死区、重授权前低滑移滞留时间 | 无量纲 / $\text{s}$ | $0.01$ / $0.1\text{ s}$ |
| $k_{\mathrm{contract}},\ k_{\mathrm{authorize}},\ k_p$ | 退矩积分增益、重授权积分增益、单边阻尼增益 | $\text{s}^{-1},\ \text{s}^{-1},\ 1$ | $10\text{ s}^{-1}$ / $2\text{ s}^{-1}$ / $1$ |
| $f_{\mathrm{ff}}$ | 反力坐标车轮加速惯性前馈 | $\text{N}$ | $J_w \widehat a_w / [r_w^2(1-s_0)]$ |
| $T_p,\ \tau_m,\ \dot T_{\max}$ | 电机峰值转矩、一阶滞后、指令变速率限 | $\text{N}\cdot\text{m},\ \text{s},\ \text{N}\cdot\text{m/s}$ | $297.76\text{ N}\cdot\text{m}$ / $0.050\text{ s}$ / $5955.2\text{ N}\cdot\text{m/s}$（$2.9776\text{ N}\cdot\text{m/拍}$） |
| $H_m,\ \tau_r,\ \epsilon_r$ | 电机预测时域、横摆反馈时间常数、横摆率容差 | $\text{s},\ \text{s},\ \text{rad/s}$ | $0.10\text{ s}$ / $0.30\text{ s}$ / $0.035\text{ rad/s}$ |
| $F_0,\ a_0,\ \rho_T,\ p_\sigma$ | QP 力尺度、角加速度尺度、转矩正则、松弛价格 | $\text{N},\ \text{rad/s}^2,\ 1,\ 1$ | $1000\text{ N}$ / $0.25\text{ rad/s}^2$ / $0.02$ / $4$ |
| `power_scale_W`, `yaw_weight` | LossQP 功率归一化尺度、横摆代价基础权重 | $\text{W}$, 无量纲 | $10000\text{ W}$ / $0.75$（来源 PR #72 `LOSSQP_ADDENDUM.md`） |
| 推进地板比例 | 保护的可用推进净力下限比例 | 无量纲 | $0.95$（`traction_allowance = 0.05`） |

---

## 4. 逐步公式推导（标明“通用机理”与“现行实现”对应关系）

### 4.1 边际推进效率 $\eta_m(s)$ 与工作滑移边界 $s_{\mathrm{wz}}$

**[通用机理]** 固定轮心纵速 $v_w > 0$、载荷与地面族，略去瞬态旋转动能变化 $P_J$，利用正驱动运动学 $r_w\omega = v_w/(1-s)$ 与 $F_x(s)=Q(s)-R(s)$，得准稳态有效推进功率 $P_u(s)$ 与电机输入功率 $P_m(s)$（冻结稿 Eq. (6)–(8)，`03_control.tex:6-17`）：
$$
P_u(s) = v_w \bigl[Q(s) - R(s)\bigr], \qquad
P_m(s) = r_w Q(s)\omega = \frac{v_w Q(s)}{1-s}.
$$
对滑移率 $s$ 求导：
$$
\frac{dP_u}{ds} = v_w \bigl[Q'(s) - R'(s)\bigr], \qquad
\frac{dP_m}{ds} = v_w \frac{Q'(s)(1-s) + Q(s)}{(1-s)^2}.
$$
两者相除消去 $v_w$，得到**边际推进效率**：
$$
\eta_m(s) = \frac{dP_u / ds}{dP_m / ds}
= \frac{\bigl[Q'(s) - R'(s)\bigr](1-s)^2}{Q'(s)(1-s) + Q(s)}.
$$
在滚动阻力随滑移缓变（$R'(s)\approx 0$）的上升支上，代入 $Q(s)=a\,g_\lambda(s)$ 后，未知的地面幅值 $a$ 在分子分母中完全消去：
$$
\eta_m(s) = \frac{g'_\lambda(s)(1-s)^2}{g'_\lambda(s)(1-s) + g_\lambda(s)}.
$$
这揭示了一个极强的结构性质：**工作滑移上界只取决于无量纲响应曲线形状 $g_\lambda(s)$，不依赖幅值缩放 $a$**；当曲线变平（$g'_\lambda \to 0$）或滑移率增大使 $(1-s)^2$ 骤降时，$\eta_m(s)$ 单调下滑。

**[现行实现对应：`capability_2d.m:100-106`（PR #41 `9ac59516`）]**
代码在冻结网格 $s_g = 0, 0.01, \dots, 0.60$ 上用 `gradient(g, sg)` 算数值导数 $g'$，从 $s_0=0.12$ 严格向右扫描：遇到第一个超出有效域 $s_{\mathrm{valid}}$、或 $g'\le 0$、或 $\eta_m(s) < 0.5$ 的网格点时停止，取**前一个网格点**作为 $s_{\mathrm{wz}}$（因此若 $s=0.13$ 即不满足，则保留 $s_0=0.12$）。对区间 $[\lambda^-, \lambda^+]$ 取 $\{\lambda^-, \bar\lambda, \lambda^+\}$ 三处的最小值，使家族越不确定、滑移许可越保守：
- 纯硬族 $\lambda=0$：$s_{\mathrm{wz},H} = 0.23$；
- 纯软族 $\lambda=1$：$s_{\mathrm{wz},S} = 0.12$。

### 4.2 侧向兼容滑移 $s_{\mathrm{lat}}$ 与软/硬预算合成

**[现行实现：`capability_2d.m:64-82` & `sroc_budget.m:70-122`]**
1. 给定侧向需求 $|F_{y,\mathrm{req}}|$ 与侧向能力包络 $L_i(s)$（见第 04 章），在 $s\le s_{\mathrm{wz},i}$ 上找满足侧向需求的最高滑移率：
$$
s_{\mathrm{lat},i} = \max\Bigl(\{s_j \le s_{\mathrm{wz},i} : L_i(s_j) \ge |F_{y,\mathrm{req},i}|\} \cup \{0\}\Bigr), \qquad
s_{\mathrm{hi},i} = \min(s_{\mathrm{wz},i},\ s_{\mathrm{lat},i}).
$$
2. 定义带单边滑移阻尼与加速惯性前馈的毛反力授权算子：
$$
C(q, s^\star) = \Bigl[q - k_p W [s_1 - s^\star]_+ + f_{\mathrm{ff}}\Bigr]_+, \qquad
f_{\mathrm{ff}} = \frac{J_w \widehat a_w}{r_w^2 (1 - s_0)}.
$$
3. **软预算 $h^s$ 与工作区硬预算 $h^w$**（冻结稿 Eq. (9)，`03_control.tex:27-33`）：
$$
h^s = \min\!\Bigl\{q_{\mathrm{geo}},\ (1-\beta_\lambda) q_H^s + \beta_\lambda C(F_{\mathrm{bank}} + r_c,\ s_{\mathrm{bank}})\Bigr\}, \qquad
h^w = C\bigl(\widetilde Q(s_{\mathrm{wz}}),\ s_{\mathrm{wz}}\bigr).
$$
当 TinyMLP 在 `nn_sustain.m`（软土）或 `nn_paved_workpoint.m`（铺装）上搜得可行净力工作点 $(F_{\mathrm{nn}}, s_{\mathrm{nn}})$ 且通过 `nn_soft_gate.m` 的精确标量等价检定时，用 $F_{\mathrm{nn}}$ 替换上述软预算分支进入 QP 软约束；**硬预算 $h^w$ 与 R3 恢复链路不被 TinyMLP 改写**。

### 4.3 滑移率微分动力学与 R3 驱动防滑恢复（含 Routh 稳定证明）

**[通用机理]** 对驱动滑移率 $s = 1 - \dfrac{v_w}{r_w\omega}$ 直接对时间求导，并代入车轮旋转方程 $J_w\dot\omega = T_m + T_b - r_w Q$（冻结稿 Note S1，`notes_sc2d.tex:27-30`；PR #72 `workpoint_replay/REPORT.md:52`）：
$$
\dot s = -\frac{\dot v_w}{r_w \omega} + \frac{v_w \dot\omega}{r_w \omega^2}
= \frac{r_w (1-s)^2}{J_w v_w}\!\left(T_m + T_b - r_w Q - \frac{J_w \dot v_w}{r_w(1-s)}\right).
$$
令 $\dot s = 0$，即得保持恒定滑移率 $s$ 所需的维持力矩：
$$
T_{\mathrm{hold}} = r_w Q(s) - T_b + \frac{J_w \dot v_w}{r_w(1-s)}
$$
可见在车辆加速（$\dot v_w > 0$）时，即使维持滑移不变，也必须由 $f_{\mathrm{ff}}$ 补偿车轮旋转加速所需的额外转矩；反之若无 $f_{\mathrm{ff}}$，急加速时会误以为车轮滑移不足或超限。

**[现行实现：R3 滑移恢复状态机 `sroc_recovery.m:35-62`（PR #41 `9ac59516`）]**
令每轮滑移误差 $\Delta s_i = s_{1,i} - s_{\mathrm{wz},i}$（$s_1$ 为 20 ms 滤波驱动滑移）：
1. **触发（Engage）**：当 $v_x > 2\text{ m/s}$ 且 $s_{1,i} \ge s_{\mathrm{wz},i} + 0.03$ 时置 `engaged = true`，积分状态初始化为 $B_i \leftarrow [\min(Q_{\mathrm{tgt},i},\ F_{q,k-1,i})]_+$（立刻止涨，不出现阶跃断崖）。
2. **条件退矩（Withdraw + Anti-windup）**：当 $\Delta s_i > 0.01$ **且**上一拍毛命令已触达上一拍恢复授权（$F_{q,k-1,i} \le h^{\mathrm{rec}}_{k-1,i} + 5\text{ N}$）时，按 $k_{\mathrm{contract}}=10\text{ s}^{-1}$ 退矩积分：
   $$B_i \leftarrow B_i - k_{\mathrm{contract}} W_i \Delta s_i \Delta t$$
   同时将低滑移计时器 `dwell` 清零。
3. **滞留重授权（Dwell + Re-authorize）**：当 $\Delta s_i < -0.01$ 持续满 $t_{\mathrm{dwell}}=0.1\text{ s}$ 后，按 5 倍更慢速率 $k_{\mathrm{authorize}}=2\text{ s}^{-1}$ 缓慢恢复授权：$B_i \leftarrow B_i + k_{\mathrm{authorize}} W_i |\Delta s_i| \Delta t$。
4. **退出（Release）**：重授权至 $B_i \ge Q_{\mathrm{tgt},i}$，或在 `release_unbound=true` 模式下持续 $0.1\text{ s}$ 处于低滑移且 QP 命令严格低于恢复授权超过 $5\text{ N}$ 时，释放恢复（输出 $+\infty$）。
5. **硬授权输出与非负转矩保护**：始终投影 $B_i \in [0, Q_{\mathrm{tgt},i}]$，输出
   $$B_{\mathrm{auth},i} = \min\Bigl(\bigl[B_i - k_p W_i [\Delta s_i]_+ + f_{\mathrm{ff},i}\bigr]_+,\ h_i^w,\ C_{\mathrm{ceiling}}\Bigr)$$
   并在 `sroc_allocate.m:66` 将所有受硬上限约束轮（`held`）的净力下界抬至 `lo(held) = -rc(held)`（即毛转矩下界严格为 $0\text{ N}\cdot\text{m}$）——**只撤销正驱动，绝不施加反向制动转矩**。

**[局部闭环稳定性：三阶 Routh 判据（`sroc_capability.m:14-18` & Note S2 `notes_sc2d.tex:46-52`）]**
在固定车速 $v_*>0$、$a_w=0$、零死区理想线性化下，联立滑移扰动 $\delta\dot s = \beta(\delta T_m - r_w Q'\delta s)$（$\beta = (1-s_*)^2 r_w / (J_w v_*)$）、积分退矩 $\delta\dot c = -k W \delta s$、阻尼控制 $\delta T_c = r_w\delta c - r_w K_p\delta s$ 与电机滞后 $\tau_m\delta\dot T_m = \delta T_c - \delta T_m$，得三阶特征多项式：
$$
p(z) = z^3 + \left(\beta r_w Q' + \frac{1}{\tau_m}\right)z^2 + \frac{\beta r_w (Q' + K_p)}{\tau_m} z + \frac{\beta k W r_w}{\tau_m}.
$$
由 Routh–Hurwitz 判据，当 $Q'\ge 0$ 时严格稳定条件为 $Q'+K_p>0$ 且：
$$
k W < \left(\beta r_w Q' + \frac{1}{\tau_m}\right)(Q' + K_p).
$$
取 $K_p = k_p W$，即便在最恶劣的平坦曲线 $Q'=0$ 处，只要满足
$$
k < \frac{k_p}{\tau_m} = \frac{1}{0.05\text{ s}} = 20\text{ s}^{-1}
$$
即可保证局部阻尼稳定！这直接解释了为何冻结参数选取 $k_{\mathrm{contract}}=10 < 20\text{ s}^{-1}$ 且必须保留单边比例阻尼 $k_p=1$（若无 $k_p$，在低斜率硬土 H2 上 $Q'\approx 0.26W$ 会违反 Routh 界并引发极限环振荡）。

### 4.4 能力-QP 分配器接口与“论文公式 vs 实跑代码”对照

**[现行实现：`sroc_allocate.m:43-277`（PR #71 `67ea7bc2`）与 PR #72 `interface/REPORT.md` & `LOSSQP_ADDENDUM.md`]**

1. **电机外特性与速率可达盒（L43–L86）**：
   - 依据前瞻轮速 $|\omega_i| + \Delta t_{\mathrm{guard}} T_p / J_w$ 线性插值 11 点电机外特性曲线得 $T_{\lim,i}$；
   - 将上一拍指令 $T_{k-1}$ 夹紧到 $[-T_{\lim}, T_{\lim}]$ 得锚点 `anchor`，施加单拍步长 $\Delta T_{\mathrm{step}} = 5955.2 \times 0.0005 = 2.9776\text{ N}\cdot\text{m}$ 得速率盒 $[r_l, r_u]$，再与能力盒 $[t_l, t_u]$ 求交；若能力突缩使两盒不相交，取最近的速率端点（保证 QP 盒永不为空，超额记为 `reach_err`），换算回净力坐标得执行硬盒 $[q_l, q_u]$。
2. **95% 横摆中性推进地板（L87–L95）**：
   - 计算 $\mathrm{safe}_i = \min(\mathrm{base\_cap}_i, \max(b_i^s, l_i))$；
   - **关键设计**：只要四轮中任意一轮处于硬保持（`any(held)`），立即把前轴两轮都换成 $\min(\mathrm{safe}_1, \mathrm{safe}_2)$、后轴两轮都换成 $\min(\mathrm{safe}_3, \mathrm{safe}_4)$（开发中未做此对称化曾导致 M2 横摆 RMS 暴涨 $+351\%$）；
   - 名义推进地板 $F_{\mathrm{nom}} = \max(\sum l_i,\ 0.95\min([F_d]_+, \sum \mathrm{safe}_i))$，再截断至速率可达总力区间得 $F_{\mathrm{floor}}$。
3. **增量横摆行、走廊与两阶段路由（L96–L165）**：
   - 横摆有效性行由 `yaw_effectiveness.m`（对滤波前后轴力矩差在线岭回归，未满足持续激励 PE 门限时保持先验）输出 $G\in\mathbb{R}^4$，换算至力坐标得 $u = (1 - e^{-H_m/\tau_m}) r_w G$，单位 $(\text{rad/s}^2)/\text{N}$。
   - 走廊半宽由左右滑移差对比度 $\chi=\min(|\bar s_L^+ - \bar s_R^+|/0.15, 1)$ 与容差 $e_b = \epsilon_r/\tau_r \approx 0.117\text{ rad/s}^2$ 共同构建，在 `r2_on` 下按横摆误差线性混合系数 $\mathrm{mix} = \operatorname{clip}((|e_r|-0.0175)/0.0175, 0, 1)$ 进一步放宽 $(1-\mathrm{mix}) e_b$。
   - **决策变量缩放与松弛消元**：决策向量 $z = [f/1000;\ \sigma_J/1000]$（单位 kN），仅对满足间隙 $g_i = q_{u,i} - b_i^s \ge \delta = 1\text{ N}$ 的轮集合 $J$ 引入松弛变量 $\sigma_i \in [0, g_i]$，消除原内点法在退化区间 $[0, 10^{-6}]\text{ kN}$ 上的求解失败。
   - **两阶段决策窗（`tb_s2_sroc_step.m:24-26` & `sroc_allocate.m:155-164`）**：
     - **窗外（`traction_first`，$t\in[1,5.5)\cup[7.5,9]\text{ s}$）**：先调用纯几何算子 `traction_target` 将 $F_d$ 投影到同时满足硬盒、推进地板和横摆走廊的最大/最小总力区间，得到认证总力 $F_{\mathrm{target}}$ 与可行见证 `seed`，再作为**硬等式约束** $\mathbf{1}^T f = F_{\mathrm{target}}$ 送入 QP。
     - **窗内（`r2`，$t\in[5.5,7.5)\text{ s}$，对应 4,000 个 2 kHz tick）**：取消总和等式约束，求解带线性牵引奖励项的凸 QP。

> **⚠️ 审慎核对：冻结论文 Eq. (10) 与实跑源码 `sroc_allocate.m` 的三处真实差异**（来源 PR #72 `interface/REPORT.md` §4 & `LOSSQP_ADDENDUM.md` §3）：
> 1. **实跑额外装入了 LossQP 功率项与 R2 线性牵引项**：论文 Eq. (10) 仅写出纵向需求、横摆目标、转矩正则与软松弛四项平方；而 11 场实跑全程 `loss_on=true`、`r2_on=true`，在 `sroc_allocate.m:145-158` 实际向 $H, f$ 叠加了局部滑转代理功率展开项（归一化尺度 `power_scale_W = 10000 W`），并在 R2 窗内叠加了线性车体推进增益项 $-w\,(G_X\cdot f)/1000$。
> 2. **实跑横摆代价权重并非恒等于 1**：论文补充材料 Note S3 第 33 行写“The yaw-objective weight remains one”，但实跑代码 `sroc_allocate.m:132-134` 实际按 $y_w^2 = 0.75\,\mathrm{mix}^2$ 加权（J 场 16,001 拍最大值为 $0.75$，其中 3,289 拍因 $|e_r|\le 0.0175\text{ rad/s}$ 精确为 $0$）。
> 3. **实跑关闭了 12%–30% 滑移零空间偏置**：论文 §3.3 仍描述 $T_{\mathrm{pref}} = T_{c,k-1} - N(T_{\lim}\odot e_s)$，但 `sroc_allocate.m:126` 在 `loss_on=true` 时显式执行 `preferred = st.T`（注释写明去掉 12% preference、仅留转矩连续性）。

---

## 5. 真实代码入口与调用/I/O

| 文件路径与行号 | 固定 SHA（40 位） | 输入 / 输出与职责 |
|---|---|---|
| `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/capability_2d.m:100-106` | `9ac5951636a252ec3aaa4e103742117aa565aa9c` | `workzone(sg, g, eta_min, s_ref, s_valid)`：基于 $\eta_m\ge 0.5$ 输出纯硬/纯软/混合族工作滑移边界 $s_{\mathrm{wz}}$ |
| `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_recovery.m:1-64` | `9ac5951636a252ec3aaa4e103742117aa565aa9c` | R3 驱动防滑状态机；输入 `s1, c, hold, W, vx, ff, Fq_prev, p, ref`，输出硬恢复授权 `out.auth` 与 `engaged/binding/events` |
| `.../neural_weight_closedloop/controller/sroc_budget.m:1-225` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | 汇总 `sroc_capability`、`capability_2d`、`dev_sustain`、`nn_sustain` 与 `sroc_recovery`，输出 `soft_q`、`hard_q`、`engaged` 与 `d.nn.proposed` |
| `.../neural_weight_closedloop/controller/tb_s2_sroc_control.m:272-295` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | 唯一控制编排入口：`yaw_effectiveness -> sroc_budget -> nn_soft_gate -> sroc_allocate -> Traw=(Fxc+rc)*r` |
| `.../neural_weight_closedloop/controller/sroc_allocate.m:1-277` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | 速率盒 + 95% 横摆中性地板 + 横摆走廊 + 两阶段路由（`traction_first` 等式 vs `r2` 无等式）+ 缩维 `quadprog` 与回退链 |
| `tests/OFFROAD2D-CARSIM-FINAL-YAW-CLOSURE-001/yaw_effectiveness.m:1-28` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | 滤波对齐的实测力矩差-横摆角加速度在线回归，输出 `model.row`、`desired`、`T_baseline` |
| *未入 `67ea7bc2` 树的 7 个外部函数* | 哈希登记于 `INPUT_LOCK.json:238-242`，间接核验于 PR #72 `2d13334e` | `lossqp_terms.m`, `lossqp_r2_objective.m`, `lossqp_r2_budget.m`, `lossqp_response.m`, `lossqp_setup.m`, `builtin_workpoint.m`, `builtin_setup.m`（**仅哈希与公式复算在卷，源码字节不在冻结提交树内**） |

---

## 6. 控制与防滑求解全流程

```mermaid
flowchart TD
    A["能力与防滑预算层 sroc_budget.m<br/>输出 soft_q, hard_q=min(h^w, B_auth), engaged"] --> B["nn_soft_gate.m<br/>精确标量可用量等价检定 -> soft_selected"]
    B --> C["sroc_allocate.m<br/>1. 电机曲线 + 上拍夹紧锚 + ±2.9776 Nm 速率盒 -> [ql, qu]<br/>2. 若 any(held): 同轴取 min 形成 95% 横摆中性地板 F_floor<br/>3. 由 yaw_effectiveness 构造横摆走廊 [l, u_y]"]
    C --> D{"仿真时刻 t 处于<br/>[5.5, 7.5) s ?"}
    D -- "否: traction_first" --> E["traction_target 计算认证总力 F_target 与 witness<br/>加等式约束 1'f = F_target"]
    D -- "是: r2 决策窗" --> F["无总和等式<br/>目标叠加线性车体推进项 -w*(G·f)/1000"]
    E --> G["缩维 QP 求解（仅 gap>=1 N 轮保留松弛 sigma）<br/>interior-point -> 失败则 active-set"]
    F --> G
    G -- "成功" --> H["裁剪至 [ql, qu]，换算指令转矩 Tc = (Fx + rc)*r"]
    G -- "仍失败" --> I["窗外: traction-witness（保硬约束）<br/>窗内: anchor-fallback（退回速率锚）"]
    I --> H
```

---

## 7. 代表实验及证据边界

完整数值表见 [09_EXPERIMENT_TABLE_MATERIAL.md](../09/README.md)，以下提炼本章最关键的闭环与消融结论：

### 7.1 冻结 11 场 33 组原生闭环矩阵（PR #71 `67ea7bc2`，2026-12-04）

- **总体胜率（对比外部基线 TRC 与 Zhu-4W）**：11 场中 **横摆 RMSE 双胜 10/11**（唯一未双胜为 U3，SC2D-TYC `43.531` 略高于 Zhu-4W `42.970 mrad/s`，仍低于 TRC `46.099`），**净接地牵引冲量双胜 4/11**（S2, M2, U1, U3），**技术合格双胜 3 场**（`S2` 均质软土、`M2` 软左分离、`U1` 留出软左分离）。
- **技术例外声明（J 场 4×强转向）**：J 场直接原生评分保留（横摆 `90.819 mrad/s` 双胜，冲量 `8424.35 N·s` 居中），但 `technical_pass = false`——原因不是 QP 失败（16,001 拍全部 `interior-point` 通过），而是前左轮在 `3.1960–3.2055 s` 有 7 个不连续拍的 AB-2 电机交付模型残差超出 $10^{-8}\text{ N}\cdot\text{m}$ 容差（峰值 $4.163\times 10^{-4}\text{ N}\cdot\text{m}$，延迟 1 仍严格最小）。铺装 3 场计分脚本未调用 AB-2 检验。

### 7.2 关键物理瓶颈与消融归因（PR #69 & PR #72）

1. **滑移策略与主动横摆消融（PR #69 `91e0f278`，item18 强转弯分窗验证，2026-11-28）**：
   - 关闭主动横摆协调（`no_yaw`）后，全窗 $[1,9)\text{ s}$ 牵引冲量虽从 `11455.7` 增至 `12428.7 N·s`，但横摆 RMSE 从 `54.474` 恶化至 `72.090 mrad/s`（$+32.3\%$），证明主动横摆分配是稳定性的核心来源；
   - 将侧向查询滑移固定为 `0.35`（`fixed`）后，横摆 RMSE 虽降至 `46.228 mrad/s`，但全窗净牵引冲量暴跌 `-16.30%`（至 `9588.2 N·s`），揭示了“固定保守滑移率”对推进能力的严重牺牲。
2. **H2 与 M3/U2 的精确瓶颈归因（PR #72 `2d13334e`，`budget_replay/REPORT.md`）**：
   - **H2（均质硬土）**：相对 TRC 冲量低 `3196.25 N·s`、同时纵向滑转损耗大降 `70%`（`9.227` vs `30.319 kJ`）。同状态精确回放（192,012 条轮决策逐值一致）证实：$[1.75, 9)\text{ s}$ 全部 **58,000 个轮拍均由 2D 工作区硬授权 $h^w$（$s_{\mathrm{wz}}=0.22\text{–}0.23$）卡住**，R3 触发线 $0.25$ 从未触发，恢复授权全窗为 $+\infty$。
   - **M3 / U2（硬左软右）**：后段 $[7.5, 9)\text{ s}$ 相对 Zhu-4W 的推进差距集中在软侧后轮 RR（约 `110.55 N` 平台），回放证实**并非 R3 或纵向风险降权所致**（`gx = 1`），而是来自上游 `fallback_axis` 纵向预算中横向预留占比 $F_{y,\mathrm{res}}/\mathrm{cap}_y$ 触及 `0.98` 截顶。
3. **U3 A0 去窗单次原生闭环试跑（PR #72 `2d13334e`，2026-12-08，非新冻结算法）**：
   - 取消 $[5.5, 7.5)\text{ s}$ 固定 R2 窗、全程执行 `traction_first` 等式路由后：单次原生运行技术通过（16,001 拍 QP 零失败），相对冻结 TinyMLP 净接地牵引冲量增加 `+113.126 N·s`（`12965.95` vs `12852.82 N·s`，达牵引门），但横摆 RMSE 增加 `+2.6855 mrad/s`（`46.216` vs `43.531 mrad/s`，同时劣于 TRC `46.099` 和 Zhu-4W `42.970`），滑转损耗增加 `+53.85 J`。**本轮未选出新最终算法，冻结基线仍维持 PR #71**。
4. **“最低可用滑移”离线证伪边界（PR #72 `workpoint_replay/REPORT.md`）**：
   - 12 个预选动态轮窗中满足同材料/载荷/侧偏/速度/外倾/历程的同态工作点对照为 **0 条**，最低可用滑移指标留空；
   - 在铺装 `Touring` 同态稳态切片（4 m/s、3200 N、$\alpha=+2^\circ$）上，×0.5 / ×0.75 / ×1.0 三个倍率均在 $\kappa\le 0.030$ 处就先触达理想电机峰值界（`843.513 N`），远早于曲线出现首个非正斜率段（$\kappa \ge 0.185$），**直接排除了在该电机包络下利用接触力平台改善铺装工作点的设想**。

---

## 8. 手算小例子与自测题

### 例题 5.1：边际推进效率 $\eta_m(s)$ 与 Routh 稳定判据验证

**题目**：设某地面归一化反力形状在 $s=0.12$ 附近满足 $g(0.12)=1.00$，斜率分别为：情况 A（硬土上升支）$g'(0.12)=8.34$；情况 B（软土缓升支）$g'(0.12)=1.47$（数源 PR #41 `nm_model.json` 中 $g_H, g_S$ 在 $s=0.12$ 的真实邻近斜率）。设 $R'(s)\approx 0$。
1. 分别计算情况 A 与情况 B 在 $s=0.12$ 处的边际推进效率 $\eta_m(0.12)$，并判断能否继续向更高滑移率放行（阈值 $\eta_{\min}=0.5$）。
2. 当 $s=0.23$ 时，硬土实测 $g_H(0.23)=1.779$、在 $s=0.24$ 处斜率降至 $g'_H(0.24)=4.469$，校核 $\eta_m(0.24)$ 为何在 $0.23\text{–}0.24$ 附近触发停止。

**分步手算**：
1. 在 $s=0.12$ 处，$1-s = 0.88$，$(1-s)^2 = 0.7744$：
   - **情况 A（硬土 `H`）**：
     $$\eta_{m,H}(0.12) = \frac{8.34 \times 0.7744}{8.34 \times 0.88 + 1.00} = \frac{6.4585}{7.3392 + 1.00} = \frac{6.4585}{8.3392} \approx 0.7745 \ge 0.50$$
     远高于 0.50，故硬土允许继续向右放宽工作滑移率。
   - **情况 B（软土 `S`）**：
     $$\eta_{m,S}(0.12) = \frac{1.47 \times 0.7744}{1.47 \times 0.88 + 1.00} = \frac{1.1384}{1.2936 + 1.00} = \frac{1.1384}{2.2936} \approx 0.4963 < 0.50$$
     已经跌破 0.50 门限！因此在 $s=0.13$ 处立即触发停止，`workzone()` 保留前一点 $s_{\mathrm{wz},S} = 0.12$。
2. 在 $s=0.24$ 处，$1-s=0.76$，$(1-s)^2=0.5776$，$g_H(0.24)=1.824$：
   $$\eta_{m,H}(0.24) = \frac{4.469 \times 0.5776}{4.469 \times 0.76 + 1.824} = \frac{2.5813}{3.3964 + 1.824} = \frac{2.5813}{5.2204} \approx 0.4945 < 0.50$$
   故硬土在 $s=0.24$ 跌破 0.50，工作区精确停在 $s_{\mathrm{wz},H} = 0.23$！这与 `nm_model.json` 中的冻结值 $0.23 / 0.12$ 丝毫不差。

### 例题 5.2：单拍速率盒、95% 横摆中性地板与松弛变量消元

**题目**：某拍四轮参数为 $r_w=0.292\text{ m},\ \Delta T_{\mathrm{step}} = 2.9776\text{ N}\cdot\text{m}$，需求 $F_d=2600\text{ N}$。假设本拍四轮名义硬盒上限 `base_cap = [800, 800, 750, 200] N`（右后轮 RR 被硬能力上限压低，故 `any(held)=true`），净力下界 `lo = [-10, -10, -10, -150] N`，软上限 `soft = [799.5, 650, 700, 220] N`，且速率盒裁剪后的执行上界恰好等于 `qu = base_cap`。求：
1. `sroc_allocate.m` 计算出的 95% 名义推进地板 $F_{\mathrm{nom}}$；
2. 哪几个车轮会保留松弛变量 $\sigma_i$（消元门限 $\delta = 1\text{ N}$）？对应松弛上界 $g_i$ 各是多少？

**分步手算**：
1. **95% 横摆中性推进地板**：
   - 先逐轮夹紧 $\mathrm{safe}_i = \min(\mathrm{base\_cap}_i, \max(\mathrm{soft}_i, \mathrm{lo}_i))$：
     `safe = [799.5, 650, 700, 200] N`。
   - 因 `any(held) = true`，按轴左右取最小值：
     - 前轴：$\min(799.5, 650) = 650\text{ N}$ → `[650, 650]`；
     - 后轴：$\min(700, 200) = 200\text{ N}$ → `[200, 200]`。
   - 对称后可用总力 $\sum \mathrm{safe} = 650 + 650 + 200 + 200 = 1700\text{ N}$；
   - 可用推进 $A = \min(2600, 1700) = 1700\text{ N}$；
   - 名义推进地板 $F_{\mathrm{nom}} = \max(-180,\ 0.95 \times 1700) = 1615.0\text{ N}$。
   （若不做左右取小，地板会被抬到 $0.95 \times 2349.5 = 2232\text{ N}$，迫使左后轮比右后轮多推 $500\text{ N}$ 而引发剧烈横摆失稳！）
2. **松弛变量消元（`gap = qu - soft >= 1 N`）**：
   - FL：$g_1 = 800 - 799.5 = 0.5\text{ N} < 1\text{ N}$ → **消去**（无条件满足或偏差 $<0.5\text{ N}$）；
   - FR：$g_2 = 800 - 650 = 150\text{ N} \ge 1\text{ N}$ → **保留**，$\sigma_2 \in [0, 150]\text{ N}$；
   - RL：$g_3 = 750 - 700 = 50\text{ N} \ge 1\text{ N}$ → **保留**，$\sigma_3 \in [0, 50]\text{ N}$；
   - RR：$g_4 = 200 - 220 = -20\text{ N} < 1\text{ N}$ → **消去**（硬盒 $200$ 严格紧于软上限 $220$，$\sigma_4^*\equiv 0$）。
   因此本拍缩维 QP 的变量数从 $4+4=8$ 降为 $4+2=6$，彻底规避退化盒数值病态。
