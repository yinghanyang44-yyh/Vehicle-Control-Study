# 二维轮地能力估计与TinyMLP

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [03](../03/README.md)

> **本地导航**：[上一章：03 轮胎与轮土力学](../03/README.md) · [证据与冻结总账](../10/terrain-evidence.md) · [下一章：05 最优工作滑移率与驱动防滑](../05/README.md) · [代表实验小表素材](../09/README.md) · [变量参数公式素材](../10/README.md) · [代码入口出处](../11/README.md)

---

## 1. 学习目标

学完本章后，应能清晰掌握并严格区分以下五个核心问题：

1. **为什么“一维附着上限 + 静态摩擦圆/椭圆”在越野联合滑移下会失真？** 理解“状态条件化联合力对 $(F_x(s,\alpha), F_y(s,\alpha), R(s,\alpha))$”与“无条件极值角点拼装”的本质区别。
2. **SC2D-TYC 冻结系统里“三层能力表示”如何分工？** 理清底层双族集员模型（`sroc_capability` / `sroc_family` / `capability_2d`）、中层残差加权响应库（`dev_sustain` / `builtin_workpoint`）与上层因果神经网络（`TinyMLP`）各自的输入、输出与降级关系。
3. **TinyMLP 的 140 维输入如何逐位打包？权重系数从何而来？网络输出如何进入闭环？** 弄清 10×50 Hz（180 ms）严格因果窗口、双层 32 单元 `tanh` + 2 路 `softmax`、联合三力解码、以及 `nn_soft_gate` 精确标量等价门控的真实行为。
4. **如何理性评估 TinyMLP 相对同窗约束最小二乘（LS）与残差规则（A）的真实表现？** 基于 PR #72（2026-12-08）同窗三路复算，区分“局部侧向优势”与“尚未确立总体联合力或闭环绝对优势”。
5. **为什么早期 TERRA-BRIDGE 的 V2/V3-K 路线被冻结止步，而现行论文采用 SC2D-TYC + TinyMLP 冻结线？** 准确区分“单状态联合可行”与“跨状态全材料共享参数可行”。

---

## 2. 物理直觉

### 2.1 为什么不能把最大纵力和最大侧力拼成一个椭圆？

传统车辆控制常先估计最大纵向力 $A_x$ 和最大侧向力 $A_y$，再用摩擦椭圆
$$
\left(\frac{F_x}{A_x}\right)^2 + \left(\frac{F_y}{A_y}\right)^2 \le 1
$$
给出任意侧向需求 $F_{y,\mathrm{req}}$ 下的可用纵向力。这个简化隐含了两个在越野软土中经常失效的假设：
1. **忽略滑移率 $s$ 作为共同控制变量**：在给定轮载 $W$ 和当前侧偏角 $\alpha$ 下，驱动电机转矩只能沿当前滑移率 $s$ 这条一维曲线移动，无法“选 $s_1$ 拿最大纵力、同时选 $s_2$ 拿最大侧力”。真正物理可达的力对是**同一滑移率 $s$ 下的配对轨迹** $\{(F_x(s), F_y(s), R(s))\}$。
2. **忽略软土中的压实滚阻与非椭圆耦合**：在 CarSim TMRW 软土 `S3` 低滑移区（$s\le 0.09032$），零滑移锚定椭圆低估侧向力达 65.4%（假不可行率 98.2%）；而在高滑移干砂台架（`3d-terramechanics` $s_P>0$ 缩尺子集）上，零滑移椭圆反而系统性高估侧向力 $+0.13\text{–}0.16\,W$。

### 2.2 为什么必须用“同一组权重”同时混合 $(F_x, F_y, R)$？

第 03 章证明了在线传感器只能重构扭矩等效反力 $\widehat Q = \widehat{F_x + R}$，无法直接测出 $F_x$、$F_y$ 和 $R$。如果我们把离线扫掠得到的典型地面响应作为“候选物理基底”，每个基底在任意查询状态 $(W, s, \alpha)$ 上都成套保存了原生一致的三元组 $(F_{x,k}, F_{y,k}, R_k)$，那么只要在线利用可观测的过去一段 $\widehat Q$ 历史序列，推断出这几个候选基底的**共享凸组合权重** $w_k \ge 0,\ \sum_k w_k = 1$，再用同一组权重解码：
$$
\begin{bmatrix}\widetilde F_x & \widetilde F_y & \widetilde R\end{bmatrix}
= \sum_{k} w_k \begin{bmatrix}F_{x,k} & F_{y,k} & R_k\end{bmatrix}
$$
就能在推断软/硬地面混合比例的同时，自动维持纵力、侧力与滚阻三者之间的物理一致性——而无需读取任何地面真值标签。

---

## 3. 变量、单位与核心假设

### 3.1 能力估计与 TinyMLP 变量表

| 符号 | 含义 | 单位 | 冻结定值 / 范围（来源 PR #71 `67ea7bc2`） |
|---|---|---|---|
| $s_0$ | 参考归一化滑移率 | 无量纲 | $s_0 = 0.12$ |
| $C_0 = Q(s_0)$ | 参考滑移处扭矩等效反力 | $\text{N}$ | 由集员区间 $[C_0^-, C_0^+]$ 界定，上截断 $C_{\mathrm{ceiling}}=T_p/r_w=1019.73\text{ N}$ |
| $\lambda \in [0,1]$ | 土壤族插值坐标（0=硬土 H，1=软土 S） | 无量纲 | 区间 $[\lambda^-, \lambda^+]$；宽度 $\ge 0.5$ 判定为未分辨（`nm_unresolved=0.5`） |
| $g_H(s), g_S(s)$ | 硬/软两族归一化反力形状函数 | 无量纲 | 满足 $g_\lambda(s_0)=1$；网格 $s\in[0,0.60]$ 步长 $0.01$（`nm_model.json`） |
| $a_i^{(-)}, a_i^{(+)}$ | 第 $i$ 轮两族端点的纵向反力幅值 | $\text{N}$ | 时间常数 $\tau_a = 0.2\text{ s}$，激励门限 $0.05\le s_2 \le 0.37,\ \widehat Q>0.02W$ |
| $b_i$ | 第 $i$ 轮无量纲侧向能力缩放锚点 | 无量纲 | 合法域 $[1/3, 3]$；越界置 `NaN`（声明侧向模型证伪，不做侧向限幅） |
| $\epsilon_Q, k_{\max}, \rho$ | 集员反力容差、斜率上界、漂移率 | 无量纲 / $\text{s}^{-1}$ | $\epsilon_Q=0.03,\ k_{\min}=0,\ k_{\max}=8,\ \rho=0.25\text{ s}^{-1}$ |
| $W_0$ | TinyMLP 轮载归一化常数 | $\text{N}$ | $W_0 = 1323.9 \times 9.80665 / 4 = 3245.75598375\text{ N}$ |
| $x \in \mathbb{R}^{140}$ | TinyMLP 单个车轮因果输入特征向量 | 无量纲 | 40 维状态 + 20 维有效候选残差 + 80 维零填充 |
| $w = [w_1, w_2]$ | TinyMLP / 约束 LS 输出的两候选单纯形权重 | 无量纲 | $w_1, w_2 \ge 0,\ w_1+w_2=1$；软土 `[S-BASE, S-HI]`，铺装 `[P-Touring@0.5, P-Touring@1.0]` |

### 3.2 冻结字典网格与适用域假设

直接核验 PR #71 冻结文件 `network.mat`（SHA-256 `575cb00b99c7224df4bc5eb7584af12f64fd3e4677c9e43c16f87a31f9f11def`）：

| 响应库 | 候选材料顺序 | 轮载轴 $W$ (N) | 滑移轴 | 侧偏角轴 $\alpha$ (deg) | 张量形状与空缺（NaN） | 适用速度与有效条件（`nn_state.m:19-20`） |
|---|---|---|---|---|---|---|
| `layer_0`（`S-LIB` 软土） | `["S-BASE", "S-HI"]` | `[2000, 3200, 4250, 4700]`（4 档） | $s\in\{0, 0.02, 0.05, 0.08, 0.12, 0.20, 0.35, 0.50, 0.55\}$（9 档） | `[-12, -9, -6, -3, 0, 3, 6, 9, 12]`（9 档，带符号） | `(4, 9, 9, 2, 3)`，含 594/1944 NaN（无外推掩码） | 无主动制动（`abs(brake+0.5)<=1e-9`）、$W\ge 300\text{ N}$、$v_w > 2\text{ m/s}$ |
| `layer_1`（`P-LIB` 铺装） | `["P-Touring@0.5", "P-Touring@1"]` | `[1800, 2400, 3200, 4000, 5200]`（5 档） | $\kappa\in[0, 0.35]$ 步长 $0.005$（71 档；查询前由 $s/(1-s)$ 转换） | `[0, 0.5, 1.0, 2.0, 3.0]`（5 档，取 $|\alpha|$ 后还原 $F_y$ 符号） | `(5, 71, 5, 2, 3)`，0/10650 NaN（全满） | 无主动制动、$W\ge 300\text{ N}$、$3 \le v_w \le 22\text{ m/s}$ |

> **关键边界（表面类别 vs 轮下材料）**：运行配置（`nn_setup.m:8-18`）先指定本场是土壤（`layer_0`）还是铺装（`layer_1`），即**表面大类由测试配置给定**；每个车轮脚下究竟是哪一种软土、硬土或附着倍率，**不传入任何地面标签**，仅通过因果观测历史经权重 $w$ 推断。

---

## 4. 逐步公式推导（标明“通用机理”与“现行实现”对应关系）

### 4.1 底层：SROC 条件集员区间与双族二维能力模型

**[现行实现：`sroc_capability.m:28-39` & `sroc_family.m:10-18`]**
1. **二次滤波滑移对齐**：对原始驱动滑移 $s_{\mathrm{raw}}$ 先以 $\tau_\omega=0.02\text{ s}$ 滤波得 $s_1$，再以 $\tau_Q=0.03\text{ s}$ 滤波得 $s_2$，使 $s_2$ 与观测反力 $\widehat Q$ 具有完全相同的滤波相位。
2. **有界斜率集员区间**：假设反力曲线局部斜率落在 $[k_{\min}W, k_{\max}W]=[0, 8W]$，反力有效误差上界为 $\epsilon_Q W = 0.03W$。记 $\Delta_k = s_{2,k} - s_0$，则由单拍有效观测（满足 $v_x>2\text{ m/s},\ |\alpha|\le 12^\circ,\ -0.02\le s_2 \le 0.45$）可反推参考滑移 $s_0=0.12$ 处 $C_0=Q(s_0)$ 的当拍相容区间：
$$
\mathcal{M}_k = \bigl[\,\widehat Q_k - k_{\max}W_k[\Delta_k]_+ - \epsilon_Q W_k,\;\; \widehat Q_k + k_{\max}W_k[-\Delta_k]_+ + \epsilon_Q W_k\,\bigr].
$$
3. **带漂移膨胀的递归求交与右截尾**：每拍先按漂移率 $\rho=0.25\text{ s}^{-1}$ 膨胀历史区间 $[C_{0,k-1}^-, C_{0,k-1}^+] \pm \rho W_k\Delta t$，再与 $\mathcal{M}_k$ 求交；若交集为空则重置为 $\mathcal{M}_k$；最后截断到 $[0, C_{\mathrm{ceiling}}]$，若上界触发 $C_{\mathrm{ceiling}}$ 则置右截尾标志 `censored=true`（说明电机封顶，无法辨识上界）。
4. **映射至土壤族区间 $[\lambda^-, \lambda^+]$**：利用双族参考曲线 `contact_v4('H'/'S')` 与线性滚阻先验 $R_H(W), R_S(W)$ 计算 $q_H(W,\alpha)$ 与 $q_S(W,\alpha)$，当 $q_S - q_H > 1\text{ N}$ 时：
$$
[\lambda^-, \lambda^+] = \operatorname{clip}_{[0,1]}\!\left(\frac{[C_0^-, C_0^+] - q_H(W,\alpha)}{q_S(W,\alpha) - q_H(W,\alpha)}\right)
$$
且若 `censored=true` 则强制 $\lambda^+ = 1$。
5. **低维幅值与二维能力映射（`sroc_budget.m:157-194` & `capability_2d.m:48-78`）**：
   - 在激励条件 $v_x>2,\ 0.05\le s_2 \le 0.37,\ \widehat Q > 0.02W$ 下，对两族端点 $j\in\{-,+\}$ 分别递推更新纵向幅值：
     $$a_{i,k+1}^{(j)} = a_{i,k}^{(j)} + \frac{\Delta t}{\tau_a + \Delta t}\left(\frac{\widehat Q_{i,k}}{\max\{g_{\lambda_i^{(j)}}(s_{2,i,k}), 10^{-3}\}} - a_{i,k}^{(j)}\right).$$
   - 保守纵向反力曲线与未分辨容许曲线分别取：
     $$Q_i^c(s) = \min\{a_i^-, a_i^+\}\cdot \min_{\lambda\in\{\lambda_i^-, \bar\lambda_i, \lambda_i^+\}} g_\lambda(s), \qquad Q_i^p(s) = \max_{j\in\{-,+\}}\bigl[a_i^{(j)} g_{\lambda_i^{(j)}}(s)\bigr].$$
   - 侧向能力采用家族中点 $\bar\lambda_i$、保守降载 $W_i^- = W_i(1-\eta_{W,i})$ 以及 5 点侧偏角预测带 $\mathcal{A}_i^{(5)} \subset [|\alpha_i|-0.02172,\ |\alpha_i|+0.02172]\text{ rad}$ 上的包络：
     $$L_i(s) = b_i \max_{\alpha\in\mathcal{A}_i^{(5)}} |\Phi_{\bar\lambda_i}(s, \alpha, W_i^-)|$$
     其中硬土支 $\Phi_H$ 采用原生标定侧偏刚度（饱和于 $4^\circ$，因单轮库 H 侧向力低估 2.5–6 倍），软土支 $\Phi_S$ 查 `contact_v4('S')`。

### 4.2 中层：默认残差加权（`dev_sustain`）与同窗单纯形 LS

**[现行实现：默认软土响应库残差融合 `dev_sustain.m:4-13`（PR #67 `c54e7359`）]**
在包含 4 种软土（`S-BASE, S-LO, S-CAL, S-HI`，共 747 稳态点、639/756 个分段 PCHIP 区间）的 `dev_bank` 上，每 10 ms 刷新拍对每个有支撑的候选材料 $k$ 计算归一化反力残差平方并一阶指数平滑：
$$
z_k = \min\!\left\{100,\ \left(\frac{Q_k - \widehat Q}{0.03 W}\right)^2\right\}, \qquad
u_k \leftarrow (1 - \gamma_{\mathrm{ref}}) u_k + \gamma_{\mathrm{ref}} z_k, \qquad
\gamma_{\mathrm{ref}} = \frac{20\Delta t}{\tau_a + 20\Delta t} = \frac{0.01}{0.21}
$$
再按平移指数加权得归一化混合权重：
$$
w_k = \frac{\exp\bigl(-(u_k - \min_j u_j)/2\bigr)}{\sum_j \exp\bigl(-(u_j - \min_j u_j)/2\bigr)}.
$$

**[现行实现：同窗约束单纯形最小二乘（LS，用于消融对照 `nn_state.m:27-32`）]**
在完全相同的 10 样本因果窗口（$t_1,\dots,t_{10}$）上，令无量纲观测向量 $y\in\mathbb{R}^{10}$ 为 $y_m = \widehat Q_m / W_m$，两候选预测反力向量 $A_1, A_2 \in \mathbb{R}^{10}$ 为 $A_{k,m} = (F_{x,k,m} + R_{k,m})/W_m$，求最小二乘标量 $h\in[0,1]$ 使 $\|(1-h)A_1 + h A_2 - y\|_2^2$ 最小，闭式解为：
$$
v_q = A_2 - A_1, \qquad
h = \begin{cases}
0.5, & \|v_q\|_2^2 = 0,\\
\operatorname{clip}_{[0,1]}\!\left(\dfrac{v_q^T(y - A_1)}{v_q^T v_q}\right), & \|v_q\|_2^2 > 0,
\end{cases}
\qquad w_{\mathrm{LS}} = [1-h,\ h].
$$

### 4.3 上层：TinyMLP 网络结构、140 维特征打包与系数来源

**[现行实现：`nn_predict.m:1-13` & `prepare_models.py:39-72`（PR #71 `67ea7bc2`）]**

1. **严格因果 10×50 Hz 滑动窗口（`nn_state.m:14-38`）**：
   - 控制器主频 2 kHz（$\Delta t=0.5\text{ ms}$），每 40 拍（20 ms，即 50 Hz）将各轮历史缓存左移 1 格并写入最新样本，10 个样本首尾跨度为 $9\times 20\text{ ms} = 180\text{ ms}$。
   - 任一拍若发生主动制动（`abs(brake+0.5)>1e-9`），立即清空当前权重并封锁本 20 ms 间隔的入窗；若当前样本不满足载荷、速度或三线性查表无 NaN 条件，则第 10 格留 `NaN`，**绝不跨缺口插值**；只有 10 格全部有限才触发推理。
   - 生成的权重在未来 40 拍（20 ms，即 `tick - st.tick < 40`）内保持有效（`live=true`）。

2. **140 维输入特征精确打包（`nn_predict.m:5-8`）**：
   - 第 $m\in\{1,\dots,10\}$ 个时间步的 4 维状态向量为 $[s_m,\ \alpha_m,\ W_m/W_0,\ \widehat Q_m/W_m]$，按**样本优先（sample-major）**展平为前 40 维：$x_{1:40} = \operatorname{vec}([s_m,\alpha_m,W_m/W_0,\widehat Q_m/W_m]^T)$。
   - 对 2 个候选计算归一化反力残差矩阵 $r\in\mathbb{R}^{10\times 10}$：前 2 列填入 $r_{m,k} = \widehat Q_m/W_m - (F_{x,k,m}+R_{k,m})/W_m\ (k=1,2)$，后 8 列补 0；按 MATLAB **列优先（candidate-major）**展平为后 100 维 $x_{41:140}$（其中 $41\dots 60$ 为有效残差，$61\dots 140$ 为 80 个零）。

3. **前向传播与联合三力解码（`nn_predict.m:9-12`）**：
$$
\begin{aligned}
h_1 &= \tanh(x A_1 + b_1) \in \mathbb{R}^{1\times 32}, \qquad A_1 \in \mathbb{R}^{140\times 32},\ b_1\in\mathbb{R}^{1\times 32},\\
h_2 &= \tanh(h_1 A_2 + b_2) \in \mathbb{R}^{1\times 32}, \qquad A_2 \in \mathbb{R}^{32\times 32},\ b_2\in\mathbb{R}^{1\times 32},\\
z &= h_2 A_3 + b_3 \in \mathbb{R}^{1\times 2}, \qquad A_3 \in \mathbb{R}^{32\times 2},\ b_3\in\mathbb{R}^{1\times 2},\\
w &= \operatorname{softmax}(z) = \frac{\exp(z - \max z)}{\sum_{k=1}^2 \exp(z_k - \max z)}, \qquad
\begin{bmatrix}\widetilde F_x & \widetilde F_y & \widetilde R\end{bmatrix}
= w \begin{bmatrix}F_{x,1}^{(10)} & F_{y,1}^{(10)} & R_1^{(10)}\\ F_{x,2}^{(10)} & F_{y,2}^{(10)} & R_2^{(10)}\end{bmatrix}.
\end{aligned}
$$

4. **模型参数量与冻结系数来源（经 `network.mat` 与 `.npz` 实测核验）**：
   - 训练态 `TinyMLP` 共含 $140\times 32 + 32 + 32\times 32 + 32 + 32\times 20 + 20 = 6228$ 个双精度参数（预留 2 层 × 10 候选槽输出头）。
   - 导出脚本 `prepare_models.py` 从两份独立训练并冻结的 `.npz` 中分别切片提取对应层活跃权重（每层 $4512 + 1056 + 66 = 5634$ 个活跃参数）写入 `network.mat`：
     - **`layer_0`（软土 S-LIB）**：来自 `locked_weights.npz`（SHA-256 `6f37173c...fb8d738`，同时记录 `q_error_halfwidth_Fz_ratio = 0.01819264`），使用 4 个标定软土闭环工况（`H2, S2, M2, M3` 共 5,131 个有效轮窗），经 **L-BFGS-B（随机种子 33，35 次迭代）** 拟合后锁定，随后才开封回放 `J, U1, U2, U3`（4,365 窗）。
     - **`layer_1`（铺装 P-LIB）**：来自 `tinymlp_development.npz`（SHA-256 `8c7bfbe8...99cd036`），在 `high` 与 `low` 两场均匀附着铺装运行上拟合，随后在 `split`（旧版与 WheelFix 修正版各 1,542 窗）离线回放。
   - **闭环使用中不再在线反向传播或重训**，全部 11 场共用同一冻结 `network.mat`。

### 4.4 历史候选方法（M0 / V2 / V3-K）与正式退场证据

为避免混淆“旧 TERRA-BRIDGE 离线几何路线”与“现行 SC2D-TYC + TinyMLP 路线”，下表按固定提交记录其真实数学机制与停止证据（来源 `origin/main` `75127298...` `docs/SOT_CURRENT.md` §2、§8、§22）：

| 候选模型 | 固定 PR / 40 位 SHA（日期） | 数学核心 | 实测结果与停止/退场证据 |
|---|---|---|---|
| **M0** | PR #51 `34bbcf7da664b7474380cfa82d33dd552c041340` & PR #53 `1e2be5073920624cf7598c6150e03e5ebe08f61d`（2026-11-23） | 滑移 PCHIP + 侧偏线性 + 材料单元共同单权重 $w$ | 四组留出单状态 684/684（占全计划 864 点的 79.17%）联合可行，但 `S-I` 全材料跨状态共同权重为空；`S-N` 盲测单状态仅 93/126（73.81%），全局超带 `+0.7138% Fz`。 |
| **V2** | PR #54 `28ca83de25c4ee6ca755f764437c61980c3babce` & PR #57 `da2a38341bd6bc6e3321c4972a9aad14b8c8742c`（2026-11-23） | 在 M0 上增设 1 个全局软土侧向剪切动员形状参数 $\eta$ | 独立盲测新软土 `S-N`（24 扫线：20 通过、4 在 4250 N 轮高不收敛）：单状态提升至 121/126（96.03%），但 **2000 N 跨状态共同参数集仍为空**（首冲突 `W-S-N-2000-00|-3` 侧力超带 5.16785 N，全局超带 `+0.3948% Fz`），正式裁决 `V2_FAILED_SHARED_STRUCTURE`。 |
| **V3-K** | PR #59 `55835ce43a1ddc725e31b0e30faac9e64321a593`（2026-11-24） | $(w, k)$ 承载/剪切双坐标 + 一阶剪切动员核 | 揭盲开发拟合 `S-I/S-B/S-N` 共 378 点，逐状态 378/378，但 `S-N` 跨载荷合并共同域仍为空（超带 `+0.04304% Fz` 约 0.861 N），裁决 `FAIL_DEVELOPMENT_NO_SECOND_STRUCTURE`；后续 `S2-LIVE-001` 接线后在历史 S2 低滑移前缀上 V3-K 激活次数为 **0**（被 20 ms 窗与静力支撑域下界卡住），未形成整车三算法成绩。 |

**核心方法论教训**：单状态存在一个混合权重能够覆盖 $(F_x, F_y, R, Q)$，**绝不等于**整条载荷/滑移/侧偏曲面可由同一组固定参数解释；同时静态单轮稳态扫掠在低滑移高载荷区存在原生数值不收敛（PR #62 中 `S-LO` 3200 N $s=0.05$ 轮高迭代 4000 次仍残差 $128.89\text{ N}>1\text{ N}$），因而现行论文采用以因果观测窗在线更新权重、并受硬保护层兜底的 SC2D-TYC + TinyMLP 架构。

---

## 5. 真实代码入口与调用/I/O

全部路径核自 `yinghanyang44-yyh/offroad-2d-capability-lab`（除注明 PR #41/#67 外，均在 PR #71 `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` 树内）：

| 文件路径与行号 | 固定 SHA（40 位） | 输入 | 输出与核心作用 |
|---|---|---|---|
| `.../neural_weight_closedloop/nn_setup.m:1-31` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `matrix` 配置、`mode` (`'reference'`/`'off'`/`'nn'`/`'ls'`) | 按场景选择 `controller/`（土壤）或 `controller_paved/`（铺装），加载 `network.mat` 对应层至 `M2C.p.neural` |
| `.../neural_weight_closedloop/nn_state.m:1-39` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `st, tick, W, alpha, s, Q, v, brake, settings` | 维护 10×50 Hz 严格因果缓存；检查被动制动、载荷、速度；调用 `nn_query` 与 `nn_predict`（或 LS 分支）输出 `st.w`, `st.joint`, `st.live` |
| `.../neural_weight_closedloop/nn_query.m:1-38` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `B, W, s, alpha, v, layer` | 无外推三线性插值，返回 2×3 候选基底 `[Fx, Fy, R]`；`layer=1` 执行 `s/(1-s)` 变换、侧偏符号还原与滚阻车速修正 |
| `.../neural_weight_closedloop/nn_predict.m:1-13` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `B, s, a, W, Q, basis, nominal` | 打包 140 维输入 → `tanh`×2 → `softmax` → 输出 `w (1×2)` 与联合解码 `force (1×3)` |
| `.../neural_weight_closedloop/controller/nn_sustain.m:1-47` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `W, alpha, s, FyReq, v, swz, p, wH` | 沿包含当前 $s$ 的连通支撑网格 $[0, s_{\mathrm{wz}}]$（步长 0.005），按 TinyMLP 权重混合 $(F_x, F_y, R)$，在 $|F_y|\ge|F_{y,\mathrm{req}}|$ 且 $Q\le Q_{\mathrm{motor}}$ 下求最大净力 $F$ 及对应工作滑移 `s` |
| `.../neural_weight_closedloop/controller_paved/nn_paved_workpoint.m:1-81` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `W, alpha, s, Qobs, FyReq, v, p, memory, raw_s, weights` | 铺装表胎四维插值（含无传感器有界外倾扰动角集合 `gamma_angles`），将 `weights` 赋给 `0.5/1.0` 两端点求最大可行净力工作点 |
| `.../neural_weight_closedloop/controller/nn_soft_gate.m:1-36` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `Fd, b, negative, base, diag, p, rc, omega, hard, eng` | 计算替换前后的后钳位标量推进可用量 `available(base)` 与 `available(proposed)`；**仅当两者精确相等（`==`）时整体接受 `proposed` 替换软上限向量** |
| `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_capability.m:1-58` | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `s_raw, Q, W, active, vx, alpha, a_w, p, overridden` | 二次滤波 $s_1, s_2$、集员区间 $[lo, hi]$ 递归求交、右截尾、积分估计 $c$ 与单边阻尼软保持 `hold` |
| `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/capability_2d.m:1-113` | `9ac5951636a252ec3aaa4e103742117aa565aa9c` | `state, unc, demand, mode, p` | 双族工作区边界 $s_{\mathrm{wz}}$、侧向兼容滑移 $s_{\mathrm{lat}}$、保守/容许反力查询 $Q_c, Q_p$（注：该文件位于 PR #41 树，PR #71 运行时由外部路径提供） |
| `tests/SC2D-R11-NATIVE-MATRIX-001/candidate/dev_sustain.m:1-46` | `c54e735962c77ddf734eb3286db24c64b71377d5` | `W, a, s, Qobs, FyReq, v, cap, p, state` | 默认 4 软土 PCHIP 响应库残差指数加权与连通滑移段最大净力工作点搜索 |

---

## 6. 在线推理与精确等价门控流程

```mermaid
flowchart TD
    A["2 kHz 传感更新<br/>W, alpha, s, Q_hat, v_w, brake"] --> B["sroc_capability + sroc_family<br/>更新集员区间 [C0-, C0+] 与 [lam-, lam+]"]
    A --> C["nn_state.m<br/>每 40 拍 (20 ms) 采样一次<br/>检查被动制动 / W>=300 / 速度 / 无 NaN"]
    C --> D{"10 个因果样本<br/>全部有限?"}
    D -- "否（缺测不插值）" --> E["st.live = false<br/>维持默认软上限 base"]
    D -- "是" --> F["nn_predict.m (或 LS 分支)<br/>140 -> 32(tanh) -> 32(tanh) -> 2(softmax)<br/>输出 w=[w1, w2] 并联合解码 [Fx, Fy, R]"]
    B --> G["默认软预算 soft_base<br/>双族 capability_2d + dev_sustain 融合"]
    F --> H["每 20 拍 (10 ms) 切片搜索<br/>软土 nn_sustain / 铺装 nn_paved_workpoint<br/>生成候选软上限 soft_proposed"]
    G --> I["nn_soft_gate.m 精确标量等价门控<br/>比较 available(base) == available(proposed)"]
    H --> I
    I -- "严格相等 (==)" --> J["整体采纳 proposed 替换四轮软上限向量<br/>（推进地板不变，逐轮松弛价格与分配可改变）"]
    I -- "不等或不可行" --> E
```

> **核心门控机制辨析（来自 PR #72 `ablation/REPORT.md` §5 与 `estimator_replay/REPORT.md`）**：
> `nn_soft_gate.m:25` 检查的是**后钳位标量推进可用量** $A(\mathrm{soft}) = \min([F_d]_+, \sum_i \mathrm{safe}_i)$ 的精确相等（无容差 `==`），**绝不等于四轮软上限向量相等**！在被受理的每一拍里，标量 $A$ 严格相等（从而不改变 QP 的 95% 推进地板），但单轮软上限向量仍可发生最高 $77.63\text{–}207.29\text{ N}$ 的变化（因为同轴取 `min` 或总需求 $F_d$ 饱和抹平了标量差），进而通过松弛项 $\sigma_i = [f_i - b_i^s]_+$ 的二次代价 $p_\sigma \|\sigma/F_0\|^2$ 改变四轮转矩分配。

---

## 7. 代表实验及证据边界

### 7.1 同源离线回放与 PR #72 三路同窗复算

在 PR #72（`2d13334ef2571fd5d8a9643199af91c8ffeaa3ea`，`paper/SROC_Manuscript/research/20261208/estimator_replay/REPORT.md`）中，使用**完全相同的 10 点因果窗口、候选库与离线评分支撑**，比较了三路估计器：
- **A（残差规则同窗投影）**：将 `dev_sustain` 的指数残差规则投影到同一两候选 10 点窗（每窗清零记忆）；
- **B（约束单纯形 LS）**：10 点闭式单纯形最小二乘；
- **C（冻结 TinyMLP）**：导入 `network.mat` 无重训。

| 库与回放工况（同源仿真，非盲父源） | 共同窗数 | A 残差投影 $F_x/F_y/R$ RMSE (N) | B 约束 LS $F_x/F_y/R$ RMSE (N) | C TinyMLP $F_x/F_y/R$ RMSE (N) | 轮载归一化三力联合误差 A / B / C (%) |
|---|---:|---:|---:|---:|---:|
| 软土 `S-LIB` · J（4×转向） | 770 | 60.86 / 190.06 / 13.92 | 47.77 / 195.76 / 15.72 | 60.02 / 190.29 / 14.02 | 6.005 / 6.119 / **5.999** |
| 软土 `S-LIB` · U1（未见软左） | 1,376 | 208.38 / 144.70 / 17.00 | 51.26 / 148.97 / 41.25 | 75.36 / 143.70 / 41.96 | 7.659 / **4.976** / 5.052 |
| 软土 `S-LIB` · U2（未见软右） | 1,390 | 211.02 / 135.84 / 17.32 | 51.15 / 138.23 / 40.94 | 69.65 / 131.68 / 43.57 | 7.619 / **4.633** / 4.655 |
| 软土 `S-LIB` · U3（中间软土） | 829 | 41.95 / 207.13 / 31.07 | 37.55 / 207.74 / 32.76 | 41.19 / 207.47 / 31.82 | **6.589** / 6.590 / 6.599 |
| **软土 `S-LIB` 四段合计** | **4,365** | **169.87 / 164.31 / 20.10** | **48.29 / 167.44 / 36.30** | **65.52 / 163.08 / 37.23** | **7.182 / 5.431 / 5.437** |
| 铺装 `P-LIB` · WheelFix split | 1,542 | 45.01 / 168.83 / 0.27 | 29.66 / 168.70 / 0.27 | 56.58 / 166.50 / 0.27 | 5.244 / **5.131** / 5.388 |

### 7.2 必须守住的四条证据边界

1. **TinyMLP 仅获证“局部侧向改善”，而非总体估计优越性**：在 `S-LIB` 四段 4,365 窗上，TinyMLP 的 $F_y$ RMSE 比 LS 低 $4.36\text{ N}$，但 $F_x$ RMSE 比 LS 高 $17.23\text{ N}$、$R$ 高 $0.92\text{ N}$，轮载归一化三力联合误差为 $5.437\%$ 对 LS 的 $5.431\%$（几乎持平略逊）；在铺装 WheelFix split 上，TinyMLP 的侧向优势集中在弱候选分离层（1,084 窗分离 RMS $<0.03$），整段联合误差由 LS 取得更低值（$5.131\%$ vs $5.388\%$）。
2. **整段留出 ≠ 盲父源独立泛化**：如冻结稿 Note S9 第 8 行明确披露，J 的软土父源与 `S-BASE` 相同，U1/U2 含已见工程 `H` 与已揭晓的 `S-N`，U3 含已揭晓的 `S-I`，铺装 4 场共用同一 `Touring 225/60 R18` 父胎卡；全 12,512 个软土窗中满足跨机制物理台架迁移条件的窗口数为 **0/12,512**。
3. **闭环内部消融边界（PR #72 `ablation/REPORT.md` §7.2）**：在已归档原生配对的 U1 和 split 上，TinyMLP 与同窗约束 LS、以及未启用网络的冻结原始控制器分数非常接近（例如 U1 横摆 RMSE：TinyMLP `43.249` vs LS `43.268` vs 原始控制器 `43.243 mrad/s`；split 横摆 RMSE：TinyMLP `65.049` vs LS `65.018` vs 原始控制器 `65.091 mrad/s`）。“双赢 3 场”是相对于外部基线 TRC 与 Zhu-4W，**不代表 TinyMLP 相对无网络原控制器具有全面压倒性优势**。
4. **日志缺口**：现有 `controller.ndjson` 未单独落盘 `nn_state.m` 每轮拒绝的细粒度原因（制动/速度/载荷/缺格），全部汇总在未提议桶内。

---

## 8. 手算小例子与自测题

### 例题 4.1：SROC 集员区间更新、$\lambda$ 映射与同窗约束 LS 联合三力解码

**题目**：某时刻某车轮处于软/硬混合过渡区，已知 $W = 3200\text{ N}$，当前二次滤波滑移 $s_2 = 0.10$（参考滑移 $s_0 = 0.12$），实测滤波扭矩等效反力 $\widehat Q = 480\text{ N}$。取冻结参数 $k_{\min}=0,\ k_{\max}=8,\ \epsilon_Q=0.03$。
1. 计算该单拍给出的参考反力 $C_0=Q(0.12)$ 测量相容区间 $\mathcal{M}_k$。若此时双族参考值 $q_H(W,\alpha)=320\text{ N}$、$q_S(W,\alpha)=720\text{ N}$，假设上一拍区间足够宽，求求交截断后的 $[\lambda^-, \lambda^+]$，并判断家族是否“已分辨”（`nm_unresolved=0.5`）。
2. 若在 10 样本简化演示窗（假设 10 拍状态恒定）中，无量纲观测 $y_m = \widehat Q/W = 0.150$，候选 1（`S-BASE`）预测 $(F_{x,1}, F_{y,1}, R_1) = (448, 300, 192)\text{ N}$，候选 2（`S-HI`）预测 $(F_{x,2}, F_{y,2}, R_2) = (310, 520, 10)\text{ N}$。求同窗约束 LS 权重 $w_{\mathrm{LS}}$ 以及联合解码出的 $(\widetilde F_x, \widetilde F_y, \widetilde R)$。

**分步手算**：
1. **集员区间与 $\lambda$ 映射**：
   - $\Delta_k = s_2 - s_0 = 0.10 - 0.12 = -0.02 < 0$，故 $[\Delta_k]_+ = 0,\ [-\Delta_k]_+ = 0.02$。
   - 反力容差 $\epsilon_Q W = 0.03 \times 3200 = 96.0\text{ N}$；斜率项 $k_{\max} W [-\Delta_k]_+ = 8 \times 3200 \times 0.02 = 512.0\text{ N}$。
   - 因此单拍相容区间：
     $$C_0^- = 480 - 0 - 96 = 384.0\text{ N}, \qquad C_0^+ = 480 + 512 + 96 = 1088.0\text{ N}.$$
   - 经电机反力天花板 $C_{\mathrm{ceiling}} = 297.76 / 0.292 \approx 1019.73\text{ N}$ 右截断：$C_0^+ = 1019.73\text{ N}$，触发 `censored = true`！
   - 映射到 $\lambda$：分母 $q_S - q_H = 720 - 320 = 400\text{ N} > 1\text{ N}$，
     $$\lambda^- = \operatorname{clip}_{[0,1]}\!\left(\frac{384 - 320}{400}\right) = 0.16, \qquad \lambda^+ = 1.0\text{（因右截尾强制取 1）}.$$
   - 区间宽度 $\lambda^+ - \lambda^- = 0.84 \ge 0.5$，因此该轮判定为**家族未分辨（`unresolved = true`）**——这也直观说明了低滑移单拍信息量弱、容易右截尾的物理机理。
2. **约束 LS 权重与联合解码**：
   - 候选 1 预测毛反力 $Q_1 = 448 + 192 = 640\text{ N}$，归一化 $A_1 = 640/3200 = 0.200$；
   - 候选 2 预测毛反力 $Q_2 = 310 + 10 = 320\text{ N}$，归一化 $A_2 = 320/3200 = 0.100$；
   - 差值 $v_q = A_2 - A_1 = -0.100$，残差 $y - A_1 = 0.150 - 0.200 = -0.050$；
   - 10 拍恒定时分子分母同乘 10 约去：$h = \operatorname{clip}_{[0,1]}((-0.100)(-0.050)/(-0.100)^2) = 0.50$，故 $w_{\mathrm{LS}} = [0.50,\ 0.50]$。
   - 共享权重联合解码：
     $$\widetilde F_x = 0.5\times 448 + 0.5\times 310 = 379\text{ N},\quad
       \widetilde F_y = 0.5\times 300 + 0.5\times 520 = 410\text{ N},\quad
       \widetilde R = 0.5\times 192 + 0.5\times 10 = 101\text{ N}.$$
   - 闭合校核：$\widetilde F_x + \widetilde R = 379 + 101 = 480\text{ N} = \widehat Q$，同时 $F_y$ 与 $R$ 随同一权重协同输出，无自相矛盾。

### 自测题 4.2：TinyMLP 特征维数与门控语义辨析

1. **维数核对**：`nn_predict.m` 中输入向量 $x$ 为什么是 140 维而不是 60 维？`locked_weights.npz` 存有 6,228 个浮点数，而导出到 `network.mat` 里的 `layer_0` 仅有 5,634 个神经网络权重，多出的 $6228 - 5634 = 594$ 个参数去了哪里？
   - *参考答案*：140 = 10 拍×4 维状态（40）+ 10 拍×10 槽残差块（100，当前仅 2 个候选非零、其余 8 槽补 0）；训练态输出层为 `A3 (32×20)` + `b3 (20)` 共 660 参数（2 层×10 槽），`prepare_models.py` 导出某单层 2 候选时切片为 `A3 (32×2)` + `b3 (2)` 共 66 参数，恰好省去 $(20-2)\times(32+1) = 18\times 33 = 594$ 个未激活输出槽参数。
2. **门控判断**：某拍中 `nn_soft_gate.m` 输出 `diag.equivalent = true`，原软上限 `base = [814.9, -2.1, 840.2, 11.5] N`，TinyMLP 提议 `proposed = [814.9, -2.1, 846.8, 11.5] N`。既然 RL 轮软上限变了 $+6.6\text{ N}$，为什么 `available(base)` 和 `available(proposed)` 仍能精确相等（均为 $18.76\text{ N}$）？
   - *参考答案*：当时至少有一轮处于硬保持（`held` 为真），`available()` 对前后轴分别取左右轮最小值（后轴取 $\min(\mathrm{RL}, \mathrm{RR})$），由于 RR 仅 $11.5\text{ N}$ 远小于 RL，提高 RL 软上限并不改变后轴最小值 $\min(840.2, 11.5) = \min(846.8, 11.5) = 11.5\text{ N}$，因此后钳位标量推进可用量精确不变，门控放行了整组向量替换（该数字取自 PR #72 `ablation/REPORT.md` §5.2 的 U1 真实受理拍反例）。
