# 给第 11 章的真实代码入口与调用链出处（`11_CODE_ENTRYPOINTS_MATERIAL.md`）

> **用途**：供总控/第 11 章（工程代码地图、调用链与复算索引）直接引用。所有路径均相对于源仓库 `yinghanyang44-yyh/offroad-2d-capability-lab`，并绑定 40 位固定提交 SHA 与精确行号；不包含任何本机绝对路径或商业文件镜像。  
> **本地导航**：[证据与冻结总账](TERRAIN_EVIDENCE.md) · [03 轮胎与轮土力学](03_tire_and_terramechanics.md) · [04 二维轮地能力估计与 TinyMLP](04_2d_capability_and_tinymlp.md) · [05 最优工作滑移率与驱动防滑](05_optimal_slip_and_asr.md) · [机器溯源清单](sources.json)

---

## 1. 冻结闭环真实调用栈（PR #71 `67ea7bc22a5810970c6afb166565faa7cd5b4a3c`）

```text
运行入口：tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/
  ├── native_matrix/nn_native_entry.m           [实际原生矩阵入口，SHA 6873af34...]
  ├── nn_setup.m:1-31                           [按场景选 controller/（土壤）或 controller_paved/（铺装），加载 network.mat]
  └── controller/m2_closed_sfun.m:1-39          [2 kHz S-function；Outputs 发上拍 Dwork，Update t>=1s 调 step]
        └── controller/tb_s2_sroc_step.m:1-49   [传感观测 + 滑移解算 + R2 决策窗 tick 判定]
              ├── alignment_observe.m:1-21      [20 ms 同常数滤波 T/omega -> 30 ms 滤波 Q_hat；net_force_observable=false]
              ├── alignment_slip.m:1-11         [车体->轮系速度、编码器滑移 kappa_e、侧偏角 alpha]
              └── controller/tb_s2_sroc_control.m:272-295  [唯一 SROC 编排入口]
                    ├── yaw_effectiveness.m:1-28           [在线岭回归 -> model.row, desired, T_baseline]
                    ├── controller/sroc_budget.m:1-225     [土壤预算；铺装走 controller_paved/sroc_budget.m]
                    │     ├── sroc_capability.m:1-58       [s1/s2 滤波、集员区间、c 积分与单边阻尼 hold]
                    │     ├── sroc_family.m:1-21           [集员区间映射至土壤族 [lam_lo, lam_hi]]
                    │     ├── capability_2d.m:1-113        [PR #41 渊源：workzone(eta_m>=0.5), s_lat, Q_cons/Q_perm]
                    │     ├── dev_sustain.m:1-46           [PR #67 渊源：默认 4 软土 PCHIP 残差混合工作点]
                    │     ├── nn_state.m:1-39              [10×50 Hz (180 ms) 因果窗、被动制动/速度/载荷门控]
                    │     │     ├── nn_query.m:1-38        [S-LIB/P-LIB 无外推三线性插值，铺装 s/(1-s) 与车速滚阻修正]
                    │     │     └── nn_predict.m:1-13      [140->32(tanh)->32(tanh)->2(softmax) + 联合三力解码]
                    │     ├── controller/nn_sustain.m:1-47 [软土 TinyMLP 权重连通网格最大净力搜索]
                    │     │   (或 controller_paved/nn_paved_workpoint.m:1-81 [铺装表胎四维插值工作点])
                    │     └── sroc_recovery.m:1-64         [PR #41 渊源：R3 硬防滑恢复状态机]
                    ├── controller/nn_soft_gate.m:1-36     [后钳位标量可用量精确相等 (==) 门控]
                    └── controller/sroc_allocate.m:1-277   [速率盒、95% 横摆中性地板、横摆走廊、两阶段缩维 QP]
```

> **土壤与铺装目录哈希核对**（来源 PR #72 `interface/REPORT.md:9` 与 `CONTROLLER_RECEIPT.json`）：
> `controller/` 与 `controller_paved/` 下的 `tb_s2_sroc_step.m`、`tb_s2_sroc_control.m`、`sroc_allocate.m`、`nn_soft_gate.m` 四文件字节**完全相同**；差异仅在于 `m2_closed_sfun.m`、`sroc_budget.m`（铺装分支调用 `builtin_workpoint` + `nn_paved_workpoint`）与工作点函数（`nn_sustain.m` vs `nn_paved_workpoint.m`）。

---

## 2. 逐文件入口、I/O 契约与固定提交速查表

> 注：下表路径中 `<NN_ROOT>` 统一代表 `tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop`。

| 模块 | 固定 40 位 SHA（源仓库） | 路径与行号 | 核心输入 / 输出 | 证据身份 |
|---|---|---|---|---|
| 模型导出器 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/prepare_models.py:39-72` | 读 `locked_weights.npz` & `tinymlp_development.npz` → 切片导出 `network.mat` 与 `MODEL_RECEIPT.json` | 正式冻结（PR #71） |
| 模式路由与网络加载 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/nn_setup.m:1-31` | 输 `matrix, mode` → 设定 `M2C.p.neural` 并断言 `which(...)` 指向冻结 overlay | 正式冻结（PR #71） |
| 10×50 Hz 因果状态机 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/nn_state.m:1-39` | 输 `st, tick, W, alpha, s, Q, v, brake, settings` → 出 `st.w, st.joint, st.live`（含 `ls` 闭式分支 L27–32） | 正式冻结（PR #71） |
| 响应库三线性查询 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/nn_query.m:1-38` | 输 `B, W, s, alpha, v, layer` → 出 `2×3` `[Fx, Fy, R]`（含 NaN 拦截、铺装坐标与车速滚阻修正） | 正式冻结（PR #71） |
| TinyMLP 前向推理 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/nn_predict.m:1-13` | 输 `B, s, a, W, Q, basis, nominal` → 140 维打包 → 出 `w (1×2), force (1×3)` | 正式冻结（PR #71） |
| 软土学习工作点 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller/nn_sustain.m:1-47` | 输 `W, alpha, s, FyReq, v, swz, p, wH` → 出连通网格最大净力 `out.{ok, F, s}` | 正式冻结（PR #71） |
| 铺装学习工作点 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller_paved/nn_paved_workpoint.m:1-81` | 输 `W, alpha, s, Qobs, FyReq, v, p, memory, raw_s, weights` → 出 `r.{ok, s, Q, F, reserve, w, status}` | 正式冻结（PR #71） |
| 精确标量门控 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller/nn_soft_gate.m:1-36` | 输 `Fd, b, negative, base, diag, p, rc, omega, hard, eng` → 出 `selected, diag.{eligible, equivalent, available_*}` | 正式冻结（PR #71） |
| 土壤预算调度 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller/sroc_budget.m:1-225` | 协调集员、2D 能力、R3 恢复、默认库与 TinyMLP 软提议，出 `soft_q, cs, d` | 正式冻结（PR #71） |
| 铺装预算调度 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller_paved/sroc_budget.m:1-247` | 在 `paved_mode` 下优先调用 `builtin_workpoint` 与 `nn_paved_workpoint` | 正式冻结（PR #71） |
| 主步进与控制编排 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller/tb_s2_sroc_step.m:1-49` & `tb_s2_sroc_control.m:1-383` | 传感器处理、R2 时钟窗 `9000<=tick<13000`、`yaw_effectiveness -> sroc_budget -> nn_soft_gate -> sroc_allocate` | 正式冻结（PR #71） |
| 两阶段缩维 QP | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `<NN_ROOT>/controller/sroc_allocate.m:1-277` | 速率盒、95% 横摆中性地板、横摆走廊、`traction_target` 投影、`quadprog` 与回退链 | 正式冻结（PR #71） |
| 反应力与滑移观测 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_observe.m:1-21` & `alignment_slip.m:1-11` | `Q=(Tf-J*od)/r` 滤波与轮系 `(kappa_e, alpha, vlong)` 解算 | 正式冻结（PR #71 继承） |
| 集员能力与族映射 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_capability.m:1-58` & `sroc_family.m:1-21` | `s1/s2` 滤波、参考反力集员求交、右截尾与 `[\lambda^-, \lambda^+]` 映射 | 正式冻结（PR #71 继承） |
| 横摆有效性回归 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `tests/OFFROAD2D-CARSIM-FINAL-YAW-CLOSURE-001/yaw_effectiveness.m:1-28` | 在线岭回归输出 `row = [-g1; g1; -g2; g2]/2` | 存在于 PR #71 树（不在 overlay 回执内） |
| 边际效率与 R3 恢复 | `9ac5951636a252ec3aaa4e103742117aa565aa9c` | `tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/capability_2d.m:1-113` & `sroc_recovery.m:1-64` | `workzone(eta_m>=0.5)` 与 R3 条件积分滑移恢复状态机 | 历史底层源码渊源（PR #41） |
| 默认软土库工作点 | `c54e735962c77ddf734eb3286db24c64b71377d5` | `tests/SC2D-R11-NATIVE-MATRIX-001/candidate/dev_sustain.m:1-46` & `sustain_slice.m:1-24` | 4 软土 PCHIP 响应库残差指数融合与连通网格最大净力搜索 | 前代冻结源（PR #67） |
| 33 组冻结复算器 | `67ea7bc22a5810970c6afb166565faa7cd5b4a3c` | `tests/SC2D-TINYMLP-FROZEN-20261204/verify.py` | 一键核验 381 文件 SHA-256、33 组评分、23 组 `.vsb` 速度/横摆及论文 Table 2 | 正式冻结（PR #71） |

---

## 3. 7 个外部 MATLAB Helper 的补核结果与残留缺口声明

> 详见专项核查报告 [EXTERNAL_HELPERS_AUDIT.md](EXTERNAL_HELPERS_AUDIT.md)。本节区分“在 GitHub 同源分支中已按 `INPUT_LOCK.json` 逐字节核验并安全收录的 5 个 LossQP 原件”与“仍未入树且本机直接关联目录缺失的 2 个铺装 R2 实跑文件（及伴随 1 个辅助文件）”。

### 3.1 已在 GitHub 源仓库逐字节核验并收录（5/7）

以下 5 个文件虽不在 PR #71 (`67ea7bc2`) 单一提交树内，但已完整归档于同一仓库 `yinghanyang44-yyh/offroad-2d-capability-lab` 的固定提交 `a9e30af88439c8ce22e5e69d566d6e9051135076`（分支 `research/sc2d-tyc-lossqp-r2`，2026-11-25，作者 `yinghanyang44-yyh`，并由 `traction_window/INPUT_LOCK.json:3` 显式登记为 `original_r2_commit`）。经逐字节比对，全部 5 项 SHA-256 与 `INPUT_LOCK.json` 及 PR #72 `LOSSQP_ADDENDUM.md` §1 完全一致，属本人原创控制源码且无厂商代码/个人路径，已收录至 `audit/terrain/helpers/lossqp_r2/`：

1. [lossqp_terms.m](helpers/lossqp_r2/lossqp_terms.m)（2,139 B，SHA-256 `5989344c90437527d753fb64a6beea08603810325b84041acb220ac5f0de4f8a`；土壤与铺装同哈希）
2. [lossqp_r2_objective.m](helpers/lossqp_r2/lossqp_r2_objective.m)（708 B，SHA-256 `4104c285e5a304b58e9c78d7c4e3b9f6f35a75c1d557f60a151b868ea5831806`；土壤与铺装同哈希）
3. [lossqp_r2_budget.m](helpers/lossqp_r2/lossqp_r2_budget.m)（1,068 B，SHA-256 `1ea0614cd7792c70b931df4dfcb1e0df34df36035e81864d060b459a6504d27b`；土壤与铺装同哈希）
4. [lossqp_response.m](helpers/lossqp_r2/lossqp_response.m)（1,974 B，SHA-256 `f2e1b231a8b8248f0a6cf00772cf484e1b1dbbf4e440c53b433c0f34198444c9`）
5. [lossqp_setup.m](helpers/lossqp_r2/lossqp_setup.m)（933 B，SHA-256 `7e819da48ed5900d01c068db3b58b1995b5aea52cd1ce4db45c8c93976a5651d`）

### 3.2 仍未取得实跑原件的铺装缺口（2/7 + 1 伴随文件）

以下 PR #71 铺装实跑版文件在源仓库全部 GitHub 分支及当前机位直接关联路径均不存在，严格保留为缺口，**不以 PR #69 (`91e0f278...`) 的前代 WheelFix 非 R2 脚本冒充**：

6. `builtin_setup.m`（PR #71 实跑铺装 R2 版锁定 SHA-256 `2ed5d4a2398f4b9b3167db1d46b30071e74f01fd70f56fc34bdef45348bce228`；PR #69 仅存前代 `77478f0c...`）
7. `builtin_workpoint.m`（PR #71 实跑铺装 R2 `revision02` 版锁定 SHA-256 `80b98c70139390fc4ee024616df702ea22d5a522ab12e3fc158d50a708f7c6de`；PR #69 仅存前代两输出离线参考 `42b48b5c...`）
7b. `paved_loss_response.m`（伴随被 `nn_paved_workpoint.m:186` 与铺装工作点调用，锁定 SHA-256 `a3da3a977a5dda85448e7b38b58f5cc88d2527f48d5b09e13e148be894b5e5f7`）

**复现边界**：仅检出 `67ea7bc2` 可通过 `verify.py --recompute` 独立离线复算全部 33 组闭环分数与 23 组二进制通道；本次补齐 5 份 LossQP 原件仅闭合了 LossQP 数学与代码逻辑溯源，**不代表**脱离原始工位即可一键独立重跑 MATLAB 土壤或铺装影子回放（铺装仍缺上述 3 份文件与 `capability.mat`，土壤还需跨提交装配 setup 胶水）。
