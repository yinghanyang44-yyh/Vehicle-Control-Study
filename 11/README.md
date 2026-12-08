# 最新有效控制源码及调用关系

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md)

前置章节 [06](../06/README.md)、[07](../07/README.md)、[08](../08/README.md)、[09](../09/README.md)

[固定文件导航](generated/README.md) · [完整出处和 SHA256](generated/SOURCE_INDEX.md)

## PHEV 及 MCQP-C

从 [A41 前桥评估](generated/files/master/A41/f1_front_powertrain_eval_v1.m) 读发动机与 P2 的能力边界。
11 月 30 日候选由 [统一步摘录](generated/files/master/p0_unified_step.m.md) 分流，
经过 [原生 MCQP 入口](generated/files/master/mcqp_a41_native_step.m)、
[宿主 QP](generated/files/master/mcqp_host_qp.m) 与模式和后桥执行接口。
统一步输入驾驶目标、车轮、车身、动力源和当前模式，输出两桥请求、差矩、模式准入和诊断。
[第 06 章](../06/README.md) 给出分配目标，[第 07 章](../07/README.md) 给出事务约束。
原生整车的模型、编译产物、接触档与厂商运行时属于源端依赖。

## SC2D-TYC 冻结链

> **本地导航**：[证据与冻结总账](../10/terrain-evidence.md) · [03 轮胎与轮土力学](../03/README.md) · [04 二维轮地能力估计与 TinyMLP](../04/README.md) · [05 最优工作滑移率与驱动防滑](../05/README.md) · [机器溯源清单](../10/terrain-references.json)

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

> 详见专项核查报告 [轮地证据账](../10/terrain-evidence.md)。本节区分“在 GitHub 同源分支中已按 `INPUT_LOCK.json` 逐字节核验并安全收录的 5 个 LossQP 原件”与“仍未入树且本机直接关联目录缺失的 2 个铺装 R2 实跑文件（及伴随 1 个辅助文件）”。

### 3.1 已在 GitHub 源仓库逐字节核验并收录（5/7）

以下 5 个文件虽不在 PR #71 (`67ea7bc2`) 单一提交树内，但已完整归档于同一仓库 `yinghanyang44-yyh/offroad-2d-capability-lab` 的固定提交 `a9e30af88439c8ce22e5e69d566d6e9051135076`（分支 `research/sc2d-tyc-lossqp-r2`，2026-11-25，并由 `traction_window/INPUT_LOCK.json:3` 显式登记为 `original_r2_commit`）。经逐字节比对，全部 5 项 SHA-256 与 `INPUT_LOCK.json` 及 PR #72 `LOSSQP_ADDENDUM.md` §1 完全一致，属本人原创控制源码且无厂商代码/个人路径，已收录至 `11/generated/files/terrain/lossqp/`：

1. [lossqp_terms.m](generated/files/terrain/lossqp/lossqp_terms.m)（2,139 B，SHA-256 `5989344c90437527d753fb64a6beea08603810325b84041acb220ac5f0de4f8a`；土壤与铺装同哈希）
2. [lossqp_r2_objective.m](generated/files/terrain/lossqp/lossqp_r2_objective.m)（708 B，SHA-256 `4104c285e5a304b58e9c78d7c4e3b9f6f35a75c1d557f60a151b868ea5831806`；土壤与铺装同哈希）
3. [lossqp_r2_budget.m](generated/files/terrain/lossqp/lossqp_r2_budget.m)（1,068 B，SHA-256 `1ea0614cd7792c70b931df4dfcb1e0df34df36035e81864d060b459a6504d27b`；土壤与铺装同哈希）
4. [lossqp_response.m](generated/files/terrain/lossqp/lossqp_response.m)（1,974 B，SHA-256 `f2e1b231a8b8248f0a6cf00772cf484e1b1dbbf4e440c53b433c0f34198444c9`）
5. [lossqp_setup.m](generated/files/terrain/lossqp/lossqp_setup.m)（933 B，SHA-256 `7e819da48ed5900d01c068db3b58b1995b5aea52cd1ce4db45c8c93976a5651d`）

### 3.2 仍未取得实跑原件的铺装缺口（2/7 + 1 伴随文件）

以下 PR #71 铺装实跑版文件在源仓库全部 GitHub 分支及当前机位直接关联路径均不存在，严格保留为缺口，**不以 PR #69 (`91e0f278...`) 的前代 WheelFix 非 R2 脚本冒充**：

6. `builtin_setup.m`（PR #71 实跑铺装 R2 版锁定 SHA-256 `2ed5d4a2398f4b9b3167db1d46b30071e74f01fd70f56fc34bdef45348bce228`；PR #69 仅存前代 `77478f0c...`）
7. `builtin_workpoint.m`（PR #71 实跑铺装 R2 `revision02` 版锁定 SHA-256 `80b98c70139390fc4ee024616df702ea22d5a522ab12e3fc158d50a708f7c6de`；PR #69 仅存前代两输出离线参考 `42b48b5c...`）
7b. `paved_loss_response.m`（伴随被 `nn_paved_workpoint.m:186` 与铺装工作点调用，锁定 SHA-256 `a3da3a977a5dda85448e7b38b58f5cc88d2527f48d5b09e13e148be894b5e5f7`）

**复现边界**：仅检出 `67ea7bc2` 可通过 `verify.py --recompute` 独立离线复算全部 33 组闭环分数与 23 组二进制通道；本次补齐 5 份 LossQP 原件仅闭合了 LossQP 数学与代码逻辑溯源，**不代表**脱离原始工位即可一键独立重跑 MATLAB 土壤或铺装影子回放（铺装仍缺上述 3 份文件与 `capability.mat`，土壤还需跨提交装配 setup 胶水）。

## S1 实跑 MATLAB 源链

2026-12-07，车型 ef8e763d5196d1263b7197f08a91fa4eb28a0c55，MANUAL/ACTIVE 后 CANCEL_DRIVER 回交。
[车型回调](snapshots/recovery/S1/p0_unified_controller_sfun.m) 150–162 行加载参数和帧，
306–313 行读上一拍持权、调用、发布及分流，339–351 行连接普通驾驶。
[权限入口](snapshots/recovery/S1/authority_tick.m) 150–179 行汇集输入并调用
[实际 dctg_tick](snapshots/recovery/S1/dctg_tick.m)。
[实际分配器](snapshots/recovery/S1/dctg_control.m) 与 [保载分扭](snapshots/recovery/S1/dctg_axle_split.m)
形成两桥请求。[同拍帧](snapshots/recovery/S1/authority_frame.m) 和
[发布映射](snapshots/recovery/S1/authority_outputs.m) 定义帧生命周期。
后桥由 [MSS 回调](snapshots/recovery/S1/d1_mss_lifecycle_sfun.m) 和
[机械请求映射](snapshots/recovery/S1/d1_rear_source_request.m) 消费。
来源项目为 yinghanyang44-yyh/offroad-self-recovery-lab，#33 的固定归档提交为
7427503804de1dd2c297ca262613c3094a0996ea。每项副本保存车型提交、成员名、原始和副本 SHA256。

本章跟踪一次 1 ms 控制拍里，请求从驾驶员包走到电机端口的顺序。试验数字见 [09_实验数据及边界.md](../09/README.md)。力矩公式见 [08_DCTG自主脱困与LG_TV控制.md](../08/README.md)。

## 学习目标

能画出持权为 0 和持权非 0 的两条发布路径，并说明 MATLAB 在线链、Python 理论库、Python 车主对象、Python 复算各自读什么、写什么。

## 物理直觉

整车每个毫秒只能有一个发布者。脱困算法若掌权，它必须交出前桥合矩、后桥主辅电机力矩、目标物理模式和是否准入。它若不掌权，原来的统一驾驶步继续发布，后桥仍可能换挡。接触模型在更细的 500 µs 上把轮端力矩变成地面六维力。控制算法看不到本拍尚未发生的地面力。

## 入口与 I/O

执行回调是车端 `integration/mcqp_m1/control/p0_unified_controller_sfun.m`。四个车端头上这份文件不是同一个 blob。`authority_outputs.m` 则是同一个 blob `ee6e86d9f32583cbcd78933fbcab2ed07d3df237`。

| 车端提交 | 场景 | `p0_unified_controller_sfun.m` 的 git blob | 装载 DCTG 参数 | `authority_tick` | 持权非 0 时改走专用输出 | 否则 |
|---|---|---|---|---|---|---|
| `bf1a7f5adeee92793a09f8baca888d14fb2634b6` | S1 截断 | `edf4a4bb3d6a926f5531ebf86e7f7ff0038eb418` | 第 150 行起的 DCTG 分支 | 第 308 行 | 第 312–313 行 | 第 339 行 `p0_unified_step` |
| `66cb9810a946bcce06900dd58c6d7378da1cb3bc` | S2 | `8f2ff9f085ab1976a9a534225a04ca63b5cc4b42` | 第 155 行 | 第 309 行 | 第 313 行 | 第 342 行 |
| `dbf3cc5833a3aca8a9c9b25c491c58b8a1ee281d` 与 `d5e734c528f34adba2459bd7e3802b221c8fb46d` | S3 与 RR20 | `9a00adac11448a4e94b42ab03d3b4c8a04e8606e` | 第 130–135 行 | 第 287 行 | 第 291–292 行 | 第 318 行 |

行号不同，分支结构相同。S1 全长重放按本节前列出的实际回调和归档标识阅读。

初始化时，环境标明 DCTG 情形才执行：

```text
读入封存三元组
P.dctg = dctg_parameters(爬升, 加速度目标, 换模裕量)
authority_frame('reset', ...)
```

同一初始化里，非 DCTG 的直接权限情形才把 Python 模块 `recovery_owner` 插进路径。S1 至 RR20 的帧字段（持权、阶段、原因、`S1_MANUAL_HMI` 诊断名）由 MATLAB `dctg_tick.m` 第 138–149 行写出。这五次运行走的是 MATLAB 分支。Python 车主对象留在另一条初始化分支上，本次帧不是它 `exchange` 出来的 JSON。

每个控制拍的输入在回调里收成结构体 `U`：前桥可用与实交、挡位、高压、后桥物理模式、半轴力矩、MSS 生命周期、驾驶员包，以及 500 µs 侧的车身通道。后桥半轴差矩取两轮传感器之差（S3/RR20 稿第 268 行），不用优化器里的请求冒充实测。

然后：

1. 读上一拍已发布的权限帧，取出上一拍持权。
2. `authority_tick` 产生本拍帧。
3. `authority_frame('publish', ...)` 把帧交给同拍的前桥与 MSS 消费者。发布必须早于直接馈通的负载，这是 `authority_frame.m` 的时钟约定。
4. 若 `frame.owner ~= 0`，调用 `authority_outputs` 后返回，不再走普通步。
5. 若持权为 0，置普通标志；若本拍刚刚交还，按实车物理模式重置普通状态。然后 `p0_unified_step`，再 `d1_vehicle_motor_request`。

持权非 0 时，S-Function 输出端口是：

| 端口 | 内容 | 单位 |
|---|---|---|
| 1 | 前桥轮端合矩请求 `frame.wheel(1)` | N·m |
| 8 | 后桥请求五元组：轮端合矩、差矩、物理模式、准入、再写一次合矩 | N·m，N·m，1，0 或 1，N·m |
| 9 | 生命周期字 | 原 MSS 定义 |

`authority_outputs.m` 第 13–17 行把电机轴请求写成 `Main = q(3)`、`Aux = q(4)`，模式与准入直接来自帧。旧的参考端口被填成不驱动 D1 的占位。

后桥执行请求再进入 `d1_live_rear_request.m`。它调用 `d1_rear_source_request` 做几何映射，并调用能力行把请求裁进功率、电压和保护。注释写明这里执行的是能力模块和映射，不是整车二次规划。映射失败时电机请求清零、准入清零。MSS 生命周期 S-Function 消费裁剪后的请求。实交半轴要等下一拍硬件样本才回到控制器。

前桥请求分开发动机与 P2，经前桥传动评估。换挡进行中，DCTG 的前桥写许可关闭。

轮地在植物侧。S1 报告确认在线样本带有四轮独立 4×1 标记。车端接触步文件 `integration/tmrw_contact/tmrw_sc2dtyc_step_4x1_candidate.m` 的 SHA-256 在 S1 与 S3 收据里都是 `b2204c2b58fafae625da53596651ab2e731197662d10eb658f02c143dfcfc8e3`，宿主 `tmrw_host_step.m` 为 `058c4b4e2ba2b05fcf65d0baa609a06cbbe8347d0496b0d6a11d4bda3ed9e432`。实验室分支 `dctg-antigravity-runtime` 的提交 `d027f5b96c3005a63870b237ac48f62492add5ba`（2026-12-06）另有一份 4×4 与 4×1 的节拍对照，路径在 `integration/dctg/`。那份对照可拉取，哈希与车端执行文件不是同一个对象，不能代替车端锁定。

地面反力回到控制器，要经过地形捕获再进入 `dctg_observe`。未知上界保持非有限值。

## 控制流（按持权）

```text
驾驶员包 + 上一拍硬件
        |
        v
authority_tick
        |
        +-- 持权 0：帧内请求写 0
        |       发布权回到 p0_unified_step 与 d1_vehicle_motor_request
        |
        +-- 持权 1，前 100 ms：阶段 TAKEOVER，写许可关
        |
        +-- 持权 1，其后：阶段 ACTIVE
        |       dctg_observe -> dctg_evidence -> dctg_control
        |         -> 保载分扭 -> LG/TV 映射 -> 必要时经 HG 的模式准入
        |       authority_outputs 成为本拍唯一发布
        |
        +-- 持权 2：释放斜坡，阶段 RELEASE
                斜坡走完或超时后持权回到 0
```

S3 与 RR20 的分数显示持权始终为 0，所以它们的电机与换模发布走图的上支。S1 在 5.500 s 之后走下支，直到截断或直到重放里的 `CANCEL_DRIVER` 把持权交回。交回之后又回到上支。

机械执行请求和实交要分列。5.600 s 的 1312.82 / 1461.71 N·m 是发布。同刻四轮 225.74 N·m 量级是实交。差一个传动增益，也差一拍执行延迟。复算冲量用的是地面接触力，不是这两列请求。

## MATLAB 与 Python 各读什么

| 程序 | 角色 | 本次闭环 |
|---|---|---|
| MATLAB `dctg_tick` / `dctg_control` | 唯一在线分配器。理论库文件头写明单链在 `authority_tick` 装好，Python 库不是第二个分配器 | S1 掌权后发布。S2/S3/RR20 每拍仍被调用，但持权保持 0，不发布 |
| MATLAB `d1_rear_source_request` | 把轮端请求映射成电机请求并裁剪 | 掌权时由后桥执行入口调用；持权为 0 时普通链有自己的电机请求函数 |
| Python `recovery_owner` | 直接权限的另一条车主。输入输出是 JSON | 初始化只在非 DCTG 情形绑定。本次帧字段不是这条路径 |
| Python `dctg_lib.py`、`capability.py` | 离线闭式与顶点扫描，提交 `f65b146c981d10dbc5c90d9ee56e06d311d02663` | 不在 SID168 回调里。前桥效率写死 0.96×0.97，轮半径写死 0.402 m。在线前桥效率来自传动参数，轮半径来自 `P.radius_m` |
| Python `score_*.py` | 读封存二进制，重算冲量、出辙、持权直方图 | 不积分，不调用 `dctg_tick`。S1 重放说明使用的是 Python 与数组库读原档 |

因此“解析参考”至少有三处不能混用。理论库是公式对照，数值常数与在线参数不是同一字段。车主 Python 是另一条权限实现，本次没有绑定。评分 Python 解析的是跑完以后的记录，它的通过与否是判据复算，不是控制器内部的 `auto_success`。

实验室可拉取的 `integration/dctg/dctg_control.m`（SHA-256 `135f9d10…`）也不是这四次的执行稿（SHA-256 `ab616193…`）。执行稿多了保载分扭，并且冲量斜率写死为 1200 N·m/s 而不是封存 JSON 的 1500 N/s。读 GitHub 上那份旧 MATLAB 不能复现 S1 的 5.600 s 发布。

## 和判据有关的时钟

| 事件 | 拍数 × 1 ms | 在哪次运行里被走到 |
|---|---|---|
| 接管保持 | 100 | S1：5.500 s 到 5.600 s |
| 再次接管冷却 | 3000 | 代码有。重放在 11.142 s 交回后没有第二次接管 |
| 无成功则放弃 | 10000 | 代码有。S1 截断在 8.171 s 被捕获打断，未走到这条 |
| 成功斜坡 | 连续 500 拍的 h1∧h2∧h3 | 重放的成功锁存为 0，斜坡拍数为 0 |
| 驾驶员包过期 | 超过 100 拍 | 作为取消条件存在。本次封存原因不是这条 |

相邻控制拍的墙钟间隔是秒级（S1 同窗中位数约 1 s，RR20 中位数约 1.5 s）。这个间隔含积分、调度和日志，不是控制步长。控制步长仍是 1 ms 的仿真时间。

## 自测

RR20 的 811 个控制帧里，`authority_tick` 有没有被调用？发布端口是谁写的？

调用了。阶段全是 NORMAL、持权全是 0，说明 MATLAB 帧每拍都生成了。发布走 `p0_unified_step` 与其后的普通电机请求，不走 `authority_outputs`。依据是 S3/RR20 回调里持权为 0 时不会提前返回，以及分数里的持权直方图。

## 依赖和复算边界

- 未纳入厂商库、DLL、SLX、模型二进制、网络 MAT/NPZ、个人环境和原始大档。受控执行文件按逐项固定成员留档。
- SC2D 10 组历史基线缺物理原件。评分可复算，无法只用提交树从零重跑 33 臂。LossQP 五个 helper 已有固定源码，三件铺装依赖见上。
- S1 发布主链已可读与验哈希。S3 与 RR20 的回调 Git blob 虽在执行车型读到，固定原件清单未给出可等同的该成员，未另存该源码。按本章运行表与各自证据回执阅读普通链。
