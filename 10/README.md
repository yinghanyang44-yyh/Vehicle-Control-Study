# 完整数学公式、符号及参数索引

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [源码导航](../11/README.md)

前置章节 [01](../01/README.md)、[02](../02/README.md)、[03](../03/README.md)、[04](../04/README.md)、[05](../05/README.md)、[06](../06/README.md)、[07](../07/README.md)、[08](../08/README.md)、[09](../09/README.md)

## 证据与适用范围

- [硕士主线证据](master-evidence.md) · [逐项出处](master-references.json)
- [轮地冻结与诊断证据](terrain-evidence.md) · [逐项出处](terrain-references.json)
- [脱困证据](recovery-evidence.md) · [逐项出处](recovery-references.json)

轮端请求、实交转矩、净力和力矩等效反力分别登记。轮胎半径、滑移分母和采样时间按工况核对。

## PHEV、整车、MCQP-C 与模式

每行给出所在章节、证据键（见 [MASTER_EVIDENCE.md](master-evidence.md)）与"通用机理 / 现行实现"标记。
> 标记：**G** = 通用机理（教科书形式）；**I** = 现行实现（源码直接给出）；**I-V1** = main A41 基线所用 V1；**I-D1** = V2-D1 候选；**H** = 历史。

## A. 公式索引

| ID | 公式 | 标记 | 章节 | 证据 |
|---|---|---|---|---|
| F01 | $T_F=(T_e+T_{P2})\,i_g i_0\,\eta_T\,k_s$ | I | 01 §4.1 | 〔E26〕 L100-106 |
| F02 | $T_F^{avail}=\min(1800,(T_e^{av}+T_{P2}^{av})i_gi_0\eta_Tk_s)$ | I | 01 | 〔E26〕 L78-80 |
| F03 | $k_s=1-(1-0.65)\sin^2(\pi p)$，$w_{new}=p^2(3-2p)$ | I | 01, 07 | 〔E26〕 L39-62 |
| F04 | $T^{req}_{shaft}=T_F^{cmd}/(i\eta_T)$（不除 $k_s$，A40） | I | 01 | 〔E26〕 L68-77 |
| F05 | $T_e[k+1]=T_e[k]+(1-e^{-T_s/0.25})(T_e^{req}-T_e[k])$；P2 8000 N·m/s 斜率 + $\tau$=0.03 s | I | 01 | 〔E26〕 L89-98 |
| F06 | $T_{RL,RR}=\tfrac12(T_R\mp\Delta T_R)$ | I | 01, 06 | 〔E33〕 L12；〔E64〕 |
| F07 | HG $T_R=\tfrac{80}{35}T_m$；LG $5.4857T_m$；TV $\Delta T_R=-3.2T_a$ | I-V1 | 01 | 〔E41〕〔E14〕 |
| F08 | HG $T_R=4T_m$；LG $18.4T_m$；$K_d=k_ag=15.84$ | I-D1 | 01 | 〔E38〕 L17-21 |
| F09 | 行星排齿圈固定增扭比 $1+k$，$k=Z_r/Z_s$ | G（由 F08 比值反推） | 01 | 〔E38〕〔E03〕 |
| F10 | 有损行星排效率积 $0.96\times0.98=0.9408$ | I-D1 | 01 | 〔E04〕〔E38〕 L26 |
| F11 | 车身 6DOF Newton–Euler；平面约化 $m(\dot u-rv)=\sum F_x$ … | G | 02 | – |
| F12 | $J_w\dot\omega=T_{drv}-T_{brk}-R_eF_x-M_y$ | G | 02 | – |
| F13 | $s_{drive}=(R_e\omega-v_{xw})/\max(|R_e\omega|,|v_{xw}|,0.5)$ | H/I（历史合同） | 02 | 〔E64〕 |
| F14 | $M_z\approx\frac{t_r}{2R}\Delta T_R$ | G→I | 02, 06 | 〔E33〕 L13 |
| F15 | $F=1919.2a+329.2H(a)$，$H$ 为 40π rad/s 低通 | I（缺陷记录） | 02 | 〔E44〕 L5-7 |
| F16 | 静载 $F_{z,f}=mgb/(2L)$，$F_{z,r}=mga/(2L)$ | G | 02 | 〔E44〕 L18 校核 |
| F17 | MCQP 目标（跟踪+横摆+利用率+平滑+正则） | I | 06 | 〔E33〕 L3-5, L23-30 |
| F18 | 约束：箱、TV 速率 720 N·m/s、$|\Delta T|\le T_R$、功率、$G_iu\le c_i$、D1 行 | I | 06 | 〔E33〕 L32-55；〔E37〕 |
| F19 | 能力释放律 $c[k]=\min(c^{raw},c[k-1]+4000T_s)$ | I | 06 | 〔E31〕 L98-99 |
| F20 | 自适应权重 $w_M,w_F,w_{U,i},w_D$ | I（现行 yaw_risk=p_soft=0） | 06 | 〔E34〕；〔E31〕 L141 |
| F21 | NET：$Q_i=(T_i-J_i\alpha_i)/r_i$，$F^{net}=Q-R_c$ | I | 06 | 〔E32〕 L3-6 |
| F22 | 模式代价 $J_m+0.05+\text{loss}/H$；换模判据 $J^*<J_0-0.02$ | I | 06, 07 | 〔E31〕 L274-295 |
| F23 | 评分时域 $H=\max(1,2T^{path}_{max}+T_{dwell},H_{mission})$ | I | 07 | 〔E31〕 L181 |
| F24 | D1 事务时长保守上界（卸载+空挡+同步+接合+恢复） | I-D1 | 07 | 〔E37〕 transition_profile |
| F25 | 速度域：LG 无滑移基速 10.031 m/s（V1）；D1 LG 1000 rad/s ↔ 约 16.5 m/s（r=0.304，手算） | I-V1 / 推算 | 01 | 〔E11〕 |

## B. 参数索引

| 参数 | 值 | 单位 | 口径 | 证据 |
|---|---|---|---|---|
| 发动机峰值功率/转矩/最高转速 | 120 / 280 / 6500 | kW / N·m / rpm | I（main） | 〔E25〕 |
| P2 峰值功率/驱动转矩/再生 | 70 / 200 / −160（55 kW） | kW / N·m | I（main） | 〔E25〕 |
| 8AT 速比 | 4.71 3.14 2.11 1.67 1.28 1.00 0.84 0.67 | – | I（main） | 〔E25〕 |
| 主减速比 | 3.23 | – | I（main） | 〔E25〕 |
| 换挡时间 / 中点转矩系数 | 0.35 / 0.65 | s / – | I（main） | 〔E25〕 |
| 共享 HV 驱动功率上限 / SOC 窗 / 母线 | 310 kW / 0.20–0.90 / 330–450 V | – | I（main） | 〔E25〕 |
| 前桥轴端峰值 | 1800（再生 −900） | N·m | I（main） | 〔E25〕 |
| V1 后桥 HG/LG/TV 比 | 2.2857 / 5.4857 / 3.2 | – | I-V1 | 〔E14〕 |
| V1 Main/Aux 低速上限（H21） | 220 / 80 | N·m | I-V1 | 〔E11〕〔E14〕 |
| V1 TV 差矩策略上限 / 速率 | 140 / 720 | N·m / N·m/s | I-V1 | 〔E35〕 L26-27 |
| D1 齿数 | 26/104 (m3.5)，31/99 (m3.5)，20/26/72 (m2.25)，25/37/99 (m1.5) | – | I-D1 | 〔E03〕〔E38〕 L19-20 |
| D1 $g,l,k_m,k_a$ | 4，99/31，3.6，3.96 | – | I-D1 | 〔E38〕 L17 |
| D1 Main 峰值/30 s/连续 | 170 / 136 / 85 N·m；80 kW；1000 rad/s | – | I-D1（声明额定） | 〔E03〕 |
| D1 Aux 峰值/30 s/连续 | 90 / 72 / 45 N·m；40 kW；1000 rad/s | – | I-D1（声明额定） | 〔E03〕 |
| D1 同步器使用限 / 半轴设计限 / 半轴静限 | 800 / 1150 / 1120 | N·m | I-D1 | 〔E38〕 L26-27 |
| D1 请求策略同步器/半轴 | 780 / 1100 | N·m | I-D1 | 〔E38〕 L31-33 |
| D1 后桥电预算（峰/30 s/连续） | 110 / 110 / 45 | kW | I-D1 | 〔E38〕 L22-25 |
| 整车质量 / 轴距 / 轮距 | 1919.2 / 2.950 / 1.575 | kg / m / m | I（候选绑定，SOT 认可为 Host 运行值） | 〔E42〕〔E13〕 |
| 质心距前轴/后轴/高 | 1.2404 / 1.7096 / 0.663 | m | I | 〔E42〕 |
| $I_{xx}/I_{yy}/I_{zz}$ | 1060.6 / 3493.9 / 3572.9 | kg·m² | I | 〔E42〕 |
| 轮胎 | 265/75R16，$R_0$ 0.402，RRE 0.393，28 kg，MF 系数来源 NONE | – | I | 〔E42〕 |
| 车轮转动惯量（铺装执行） | 0.74063 | kg·m² | I | 〔E48〕 |
| 半径口径 | 0.30404 / 0.309384 / 0.402 / 0.340(F1 内部) | m | 见 01 §4.5 | 〔E13〕〔E18〕〔E25〕〔E35〕 |
| QP 归一化 $F_n/M_n/T_n$ | 1000 / 200 / 100 | N / N·m / N·m | I | 〔E35〕 L50 |
| 权重 $w_F/w_M/w_U/w_D$/reg | 1 / 1 / 0.05 / 0.02 / 1e-6 | – | I（设计值） | 〔E35〕 L51 |
| switch_cost / switch_hyst / 原型时域 | 0.05 / 0.02 / 1.0 s | – | I | 〔E35〕 L52-53 |
| 能力释放速率 | 4000 | N/s | I | 〔E35〕 L47 |
| QP / 评分 / 执行周期 | 10 ms / 100 ms / 1 ms | – | I | 〔E31〕 L2-3 |
| 驻留 / 持续（原型） | 0.40 / 0.10 | s | I（宿主值未读回） | 〔E35〕 L32 |
| 失败边屏蔽 | 5 s；二次失败锁死 | – | I | 〔E39〕 |
| 历史乘用车参数 | 1921 kg / 2.890 / 1.636 / h 0.620 | – | H（作废于目标车定量） | 〔E21〕 |

## 轮土、估计、防滑

> **本地导航**：[证据与冻结总账](terrain-evidence.md) · [03 轮胎与轮土力学](../03/README.md) · [04 二维轮地能力估计与 TinyMLP](../04/README.md) · [05 最优工作滑移率与驱动防滑](../05/README.md) · [11 代码入口出处](../11/README.md)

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

## 脱困

| 变量 | 单位 | 算法定义 | 出处 |
| --- | --- | --- | --- |
| $T_R,dT$ | N·m | 后桥总矩及 $T_{RR}-T_{RL}$ | [第 08 章](../08/README.md) |
| $g,l,k_m,k_a,\eta$ | 1 | $4,99/31,3.6,3.96,0.96\cdot0.98$ | [dctg_gains](../11/snapshots/recovery/S1/dctg_gains.m) 3–15 |
| $J$ | N·s | 同窗比较可保推进冲量 | [dctg_control](../11/snapshots/recovery/S1/dctg_control.m) 187 行起 |
| 控制拍、物理半拍 | s | 0.001、0.0005 | [第 09 章](../09/README.md) S1 #33 |
| 准备、再次接管冷却、释放准入驻留 | s | 0.100、3.000、0.500 | [dctg_tick](../11/snapshots/recovery/S1/dctg_tick.m) 20–33 与 107–131 |

手算：正向功率 LG、$T_M=10$ N·m 时 $T_R=4(1+3.6\cdot0.96\cdot0.98)T_M=175.4752$ N·m。
