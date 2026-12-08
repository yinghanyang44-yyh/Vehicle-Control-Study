# 给第 10 章的变量、参数及公式素材（`10_SYMBOLS_PARAMS_FORMULAS_MATERIAL.md`）

> **用途**：供总控/第 10 章（统一符号、冻结参数与公式速查手册）直接汇编。全部参数核自 `yinghanyang44-yyh/offroad-2d-capability-lab` PR #71 (`67ea7bc22a5810970c6afb166565faa7cd5b4a3c`)、PR #72 (`2d13334ef2571fd5d8a9643199af91c8ffeaa3ea`)、PR #67 (`c54e735962c77ddf734eb3286db24c64b71377d5`) 与 PR #41 (`9ac5951636a252ec3aaa4e103742117aa565aa9c`)。  
> **本地导航**：[证据与冻结总账](TERRAIN_EVIDENCE.md) · [03 轮胎与轮土力学](03_tire_and_terramechanics.md) · [04 二维轮地能力估计与 TinyMLP](04_2d_capability_and_tinymlp.md) · [05 最优工作滑移率与驱动防滑](05_optimal_slip_and_asr.md) · [11 代码入口出处](11_CODE_ENTRYPOINTS_MATERIAL.md)

---

## 1. 统一物理参数定值表（全部 SI 单位，轮序 FL / FR / RL / RR）

### 1.1 整车、几何与电驱执行器参数

| 参数 | 符号 | 冻结数值 | 单位 | 来源与核验位置 |
|---|---|---|---|---|
| 整车质量 | $m$ | `1323.9` | $\text{kg}$ | PR #71 `full_parameters.tex:7` |
| 整车横摆转动惯量 | $I_z$ | `1771.513671` | $\text{kg}\cdot\text{m}^2$ | PR #71 `full_parameters.tex:8` |
| 质心至前/后轴距 | $a / b$ | `1.060699 / 1.539301` | $\text{m}$ | PR #71 `full_parameters.tex:9` |
| 前/后轮距 | $t_f / t_r$ | `1.480 / 1.485` | $\text{m}$ | PR #71 `full_parameters.tex:10` |
| 名义质心高度 | $h_{\mathrm{cg}}$ | `0.50443` | $\text{m}$ | PR #71 `notes_sc2d.tex:17` |
| 方向盘至前轮转角增益 | $k_\delta$ | `0.00105850987` | $\text{rad/deg}$ | PR #72 `LOSSQP_ADDENDUM.md:49`（`deg2rad((1.31/2.28)*38/360)`） |
| 软土刚性轮半径 / 宽 / 齿高 | $r_w / b_w / h_g$ | `0.292 / 0.175 / 0.010` | $\text{m}$ | PR #71 `full_parameters.tex:11`、`window_setup.m:16` |
| 铺装表胎参考滚动半径 | $r_e$ | `0.353` | $\text{m}$ | PR #71 `paved_transfer.tex:2`、`score_matrix.py:36` |
| 控制器有效车轮转动惯量 | $J_w$ | `0.89` | $\text{kg}\cdot\text{m}^2$ | PR #71 `full_parameters.tex:12`、`window_setup.m:16` |
| 控制器静态名义轮载 | $W_{\mathrm{stat}}$ | 前 `3843.226` / 后 `2648.286` | $\text{N}$ | PR #72 `budget_replay/REPORT.md:30` |
| TinyMLP 名义载荷归一化常数 | $W_0$ | `3245.75598375` | $\text{N}$ | PR #71 `network.mat`、`MODEL_RECEIPT.json` |
| 电机峰值转矩 / 一阶滞后 | $T_p / \tau_m$ | `297.76` / `0.050` | $\text{N}\cdot\text{m}$ / $\text{s}$ | PR #71 `full_parameters.tex:13-14`、`sroc_allocate.m:43-44` |
| 离散控制步长 / 变速率限 | $\Delta t / \dot T_{\max}$ | `0.0005` / `5955.2`（`2.9776` N·m/拍） | $\text{s}$ / $\text{N}\cdot\text{m/s}$ | PR #71 `full_parameters.tex:15-16`、`sroc_allocate.m:80` |
| 电机 11 点外特性 `(rpm, N·m)` | $T_{\lim}(\omega)$ | `(0,297.76),(128.04,297.76),(256.08,282.55),(384.12,187.63),(512.16,140.45),(640.2,112.18),(768.25,93.376),(896.29,79.972),(1024.3,70.011),(1152.4,63.197),(1536.5,46.567)` | $\text{rpm}, \text{N}\cdot\text{m}$ | PR #71 `sroc_allocate.m:43-44`、`nn_sustain.m:22-23` |
| 被动制动/轴承恒定阻力矩 | $T_b$ | `-0.5`（零制动压力下） | $\text{N}\cdot\text{m}$ | PR #71 `nn_state.m:9`、PR #64 `SOT_CURRENT.md` §15 |

### 1.2 轮土力学、能力推断、R3 防滑与 QP 控制器参数

| 参数 | 符号 / 字段 | 冻结数值 | 单位 | 来源 |
|---|---|---|---|---|
| 标定硬土 `H`（TMRW） | $n, k_c, k_\phi, \phi, c_s, K_s, \gamma_s$ | `0.5, 1000, 500000, 40.3645°, 3.71, 2.1, 15.7` | 见 03 章 §3.2 | PR #71 `full_parameters.tex:25-31` |
| 标定软土 `S`（TMRW） | $n, k_c, k_\phi, \phi, c_s, K_s, \gamma_s$ | `0.8, 16.5, 911, 25.6°, 3.71, 2.1, 15.7` | 见 03 章 §3.2 | PR #71 `full_parameters.tex:25-31` |
| 线性滚阻先验（族推理用） | $R_H(W), R_S(W)$ | $[0.00376709333W-3.98010485]_+$, $[0.124504965W-154.398468]_+$ | $\text{N}$ | PR #67 `SC2D_PARAMETERS_CORE.json`、PR #71 `notes_sc2d.tex:17` |
| 参考滑移 / 有效滑移域 | $s_0$ / `s_valid` | `0.12` / `[-0.02, 0.45]` | 无量纲 | PR #67 `SC2D_PARAMETERS_CORE.json` |
| 集员斜率界 / 反力容差 / 漂移 | $[k_{\min},k_{\max}]$, $\epsilon_Q$, $\rho$ | `[0, 8]`, `0.03`, `0.25` | $1, 1, \text{s}^{-1}$ | PR #67 `SC2D_PARAMETERS_CORE.json` |
| 滤波与幅值时间常数 | $\tau_\omega, \tau_Q, \tau_a$ | `0.02, 0.03, 0.20` | $\text{s}$ | PR #71 `full_parameters.tex:43-45` |
| 边际效率阈值与工作滑移边界 | $\eta_{\min}, s_{\mathrm{wz},H}, s_{\mathrm{wz},S}$ | `0.5`, `0.23`, `0.12` | 无量纲 | PR #41 `nm_model.json`、PR #71 `full_parameters.tex:38-39` |
| R3 恢复参数 | 触发偏移 / 死区 / 滞留 / $k_c$ / $k_a$ / $k_p$ | `+0.03` / `0.01` / `0.1 s` / `10` / `2` / `1` | $1,1,\text{s},\text{s}^{-1},\text{s}^{-1},1$ | PR #67 `SC2D_PARAMETERS_CORE.json` |
| TinyMLP 结构与窗口 | 层宽 / 激活 / 采样 / 活跃参数 | `140 -> 32(tanh) -> 32(tanh) -> 2(softmax)`；`10×50 Hz (180 ms)`；`5634/层`（归档向量 `6228`） | — | PR #71 `nn_predict.m`、`nn_state.m`、`network.mat` |
| 软土 TinyMLP 训练超参 | 优化器 / 种子 / 迭代 / 拟合窗 | `L-BFGS-B`, `seed=33`, `35 iter`, `5131` 窗（H2/S2/M2/M3）；`q_band_s = 0.01819264` | — | PR #71 `offline_weight_replay.tex:8`、`locked_weights.npz` |
| QP 基础尺度与权重 | $F_0, a_0, \rho_T, p_\sigma$, 地板比例 | `1000 N`, `0.25 rad/s²`, `0.02`, `4`, `0.95` | 见数值 | PR #71 `full_parameters.tex:48-50`、`sroc_allocate.m` |
| LossQP 实跑附加参数 | `power_scale_W`, `yaw_weight`, `deadzone/release` | `10000 W`, `0.75`, `0.0175 / 0.035 rad/s` | 见数值 | PR #72 `LOSSQP_ADDENDUM.md:41-46` |
| R2 决策窗 | 仿真时间 / 传入 tick | $5.5 \le t < 7.5\text{ s}$ / `9000 <= round((t_sim-1)/dt) < 13000` | $\text{s}$ / tick | PR #71 `tb_s2_sroc_step.m:24-26` |
| 横摆预测先验行（力坐标） | `u`（U3 三段核验） | `[-1.47102, +1.47102, -2.27471, +2.27471] × 1e-4` | $(\text{rad/s}^2)/\text{N}$ | PR #72 `u3_yaw_attribution/REPORT.md:33` |

---

## 2. 核心公式清单（按章节编号）

1. **单轮旋转动力学与扭矩等效反力（03 章）**：
   $$J_w\dot\omega_i = T_{m,i} + T_{b,i} + M_{yRR,i} - r_w F_{x,i}, \qquad Q_i = F_{x,i} + R_i = \frac{T_{m,i}+T_{b,i}-J_w\dot\omega_i}{r_w},\quad R_i = -\frac{M_{yRR,i}}{r_w}.$$
2. **功率四分拆与离线滑转损耗评分（03 章）**：
   $$T_m\omega = \underbrace{F_x v_w}_{P_u} + \underbrace{F_x(r_w\omega - v_w)}_{P_s} + \underbrace{(-M_{yRR})\omega}_{P_R} + \underbrace{J_w\omega\dot\omega}_{P_J}, \qquad E_{\mathrm{slip}} = \sum_{k,i}[F_{x,i,k}(r_{\mathrm{eff}}\omega_{i,k}-v_{w,i,k})]_+\Delta t.$$
3. **编码器滑移到驱动滑移换算（03 章）**：
   $$s = \frac{\kappa_e}{\max(1+\max(\kappa_e,0), 0.05)} \;\xRightarrow[\text{正驱无截断}]{}\; 1 - \frac{v_w}{r_w\omega}, \qquad \kappa_{\mathrm{paved}} = \frac{s}{1-s}.$$
4. **SROC 集员参考反力区间与土壤族坐标（04 章）**：
   $$\mathcal{M}_k = \bigl[\widehat Q_k - k_{\max}W_k[s_{2,k}-s_0]_+ - \epsilon_Q W_k,\ \widehat Q_k + k_{\max}W_k[s_0-s_{2,k}]_+ + \epsilon_Q W_k\bigr], \quad [\lambda^-,\lambda^+]=\operatorname{clip}_{[0,1]}\!\left(\frac{[C_0^-,C_0^+]-q_H}{q_S-q_H}\right).$$
5. **同窗约束单纯形最小二乘（04 章）**：
   $$v_q = A_2 - A_1,\qquad h = \operatorname{clip}_{[0,1]}\!\left(\frac{v_q^T(y-A_1)}{v_q^T v_q}\right),\qquad w_{\mathrm{LS}} = [1-h,\ h].$$
6. **TinyMLP 联合三力因果加权（04 章）**：
   $$w = \operatorname{softmax}\!\Bigl(\tanh\bigl(\tanh(x A_1 + b_1) A_2 + b_2\bigr) A_3 + b_3\Bigr),\qquad [\widetilde F_x, \widetilde F_y, \widetilde R] = \sum_{k=1}^{2} w_k [F_{x,k}, F_{y,k}, R_k].$$
7. **边际推进效率与幅值无关工作边界（05 章）**：
   $$\eta_m(s) = \frac{[Q'(s)-R'(s)](1-s)^2}{Q'(s)(1-s)+Q(s)} \;\xRightarrow[R'\approx 0,\ Q=a g_\lambda]{}\; \frac{g'_\lambda(s)(1-s)^2}{g'_\lambda(s)(1-s)+g_\lambda(s)} \ge 0.5.$$
8. **滑移率微分方程与 Routh 三阶阻尼稳定界（05 章）**：
   $$\dot s = \frac{r_w(1-s)^2}{J_w v_w}\!\left(T_m+T_b-r_w Q - \frac{J_w \dot v_w}{r_w(1-s)}\right), \qquad k < \frac{k_p}{\tau_m} = 20\text{ s}^{-1}.$$
9. **精确标量等价门控与 95% 横摆中性推进地板（04/05 章）**：
   $$A(\mathrm{soft}) = \min\!\left([F_d]_+,\ \sum_{i=1}^4 \mathrm{safe}_i\right),\qquad A(\mathrm{base}) == A(\mathrm{proposed}) \implies \mathrm{selected}=\mathrm{proposed}.$$
10. **实跑两阶段缩维 QP 目标（05 章，含 LossQP 实跑项核对）**：
    $$\min_{f,\sigma_J}\left(\frac{\mathbf{1}^T f - F_d}{1000}\right)^2 + 0.75\,\mathrm{mix}^2\left(\frac{u^T f - y_d}{a_0}\right)^2 + \rho_T\left\|\frac{r_w(f+\widehat R)-T_{k-1}}{297.76}\right\|^2 + 4\left\|\frac{\sigma_J}{1000}\right\|^2 + \frac{g^T(f-x_0)+(f-x_0)^T\mathrm{diag}(c)(f-x_0)}{10000} - \mathbf{1}_{\mathrm{r2}}\frac{w G^T f}{1000}.$$

---

## 3. 论文表述与实跑冻结代码差异速查表（供第 10 章红框提示）

| 核对项 | 冻结论文表述（PR #71 `20261204`） | 实际执行代码行为（`sroc_allocate.m` / `score_matrix.py`） | 核验来源 |
|---|---|---|---|
| QP 目标项 | Eq. (10) 仅含 4 项平方和 | 全程 `loss_on=true` 额外加入功率一/二阶项（`/10000 W`），R2 窗内再加线性牵引项 `-w*G*f/1000` | PR #72 `interface/REPORT.md` §4、`LOSSQP_ADDENDUM.md` §3 |
| 横摆目标权重 | Note S3 L33 写常数 `1` | 实际为 `yaw_cost_multiplier = 0.75 * mix^2`（最大 0.75，死区内为 0） | PR #72 `interface/REPORT.md:77` |
| 12%–30% 滑移零空间偏置 | 正文 §3.3 描述该偏置 | `sroc_allocate.m:126` 在 `loss_on=true` 时重置 `preferred = st.T`（已关闭） | PR #72 `interface/REPORT.md:79` |
| AB-2 交付检验范围 | 描述为全场共用技术门槛 | `score_matrix.py:240` 仅对土壤 8 场调用，铺装 3 场未调用 | PR #72 `interface/REPORT.md:133,218` |
