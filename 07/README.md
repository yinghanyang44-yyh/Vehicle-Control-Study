# DC-TVDS模式选择及动态切换

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [01](../01/README.md)、[06](../06/README.md)

> 证据编号见 [MASTER_EVIDENCE.md](../10/master-evidence.md)；机器可读 [sources.json](../10/master-references.json)。
> 版本口径：模式**选择**的现行执行 = MCQP-C R3.1 + D1（`9d509a9aeb4413a70df6168d5012a4cee5952e30`，Draft/无 PR）；模式**切换执行**（MSS 生命周期、真实 ACK）沿用 Issue21/A38/A41 原核心并经候选扩展。正式 main 只含 A41 基线的 HG→TC 有界验收 〔E19〕〔E24〕。
> 前置：[01](../01/README.md) 四模式映射，[06](../06/README.md) 评分公式。

---

## 1. 学习目标

1. 区分四层"模式"：**候选（candidate）→ 请求（requested）→ 机械事务（interlock/sync/shift_active）→ 实际（actual，须真实 ACK）** 〔E22〕。
2. 写出现行模式选择的数学判据（MCQP 评分 + 切换代价 + 事务损失 + 滞环 + 推迟收益）与机械可达图（经 HG 中转）。
3. 写出 MSS 事务的状态机（HOLD→UNLOAD→NEUTRAL→SYNC→ENGAGE→RESTORE→COMPLETE / FAULT）及其准入条件。
4. 能如实报告切换的实测证据：哪些方向有真实 ACK、哪些仍有掉线/缺口/零交付。

---

## 2. 物理直觉

- 后桥换模 = 用同步器把齿套从一个齿位推到另一个齿位。推之前必须**卸载**（电机转矩降到接近零），推的过程中要**同步**两侧转速，推到位才算**接合**，接合后再**恢复**转矩。这段时间后桥基本不出力，必须由前桥补偿（跨轴 handover）〔E20〕。
- 所以模式选择不能只看"目标模式稳态更好"，还要看"换过去要亏多少、能不能在需要的时刻前完成"。
- LG→HG 返回时若恰与前桥 8AT 换挡重叠，前后两路同时下陷，就形成实测的 399 ms 恢复缺口 〔E10 L175〕。
- TV 是横摆执行器，不是纵向挡；直线对称脱困默认不选 TV，只有存在真实横摆/左右能力不对称且在相同纵向能力约束下有独立差动收益时才参与 〔E05 L77〕。

---

## 3. 变量、编码与假设

| 名称 | 编码/含义 | 证据 |
|---|---|---|
| CTRL 码 | 0=LG, 1=HG, 2=TV, 3=TC | 〔E39 L3〕 |
| PHYS 码 | 1=HG, 2=LG, 3=TC, 4=TV（`physToCtrl=[1 0 3 2]`） | 〔E48 r3_parameters〕 |
| MSS 相位 | 0 HOLD, 1 UNLOAD, 2 NEUTRAL, 3 SYNC, 4 ENGAGE, 5 RESTORE, 6 COMPLETE, 7 FAULT（8 = 恢复分支，生命周期 S-Function 中出现） | 〔E40 L4-5〕 |
| `minimum_dwell_s`, `persistence_s` | 原型值 0.40 s、0.10 s（p4_parameters_v1 来源）；宿主 `P.*` 实际值未逐项读回 | 〔E35 L32〕 |
| 评分周期 | 100 ms（1 ms tick 计数 ≥100）；QP 10 ms | 〔E31 L144〕 |
| `switch_cost`, `switch_hyst` | 0.05, 0.02（无量纲，归一化代价） | 〔E35 L52〕 |

**假设**：MSS 独占物理模式与 ACK；分配器"不发硬件命令，物理授权需要真实 ACK" 〔E30 L3-5〕〔E31 L2〕；ACK 来源为真实拨叉位置/同步误差，不按请求模式生成 〔E46 README〕。

---

## 4. 逐步推导与现行判据

### 4.1 可用性门（每 1 ms）

$$\text{avail}=\big[\,|\omega_{R}|\le\omega_{LG}^{max};\ |\omega_R|\le\omega_{HG}^{max};\ |\omega_R|\le\omega_{TV}^{max};\ |\omega_R|\le\omega_{TC}^{max};\ 0\,\big]\wedge\text{development\_mask}$$
其中 $|\omega_R|=\max(|\omega_{RL}|,|\omega_{RR}|)$ 〔E30 L34-41〕。S3/Recovery 任务还会按任务规则屏蔽 TV 〔E30 L42-54〕。

### 4.2 评分（离散—连续联合，见 06 §5）

对每个可达候选 $m$：
$$J_m=J^{QP}_m(\text{稳态})+\mathbb 1[m\ne m_0]\Big(0.05+\frac{1}{H}\sum_k\Delta t_k\,[J^{(k)}_{\text{过渡}}-J^{QP}_m]^+\Big),$$
过渡段按目标路径的事务剖面把后桥能力置 0、只计入"已实测可信的后桥交付"〔E31 L236-275〕。评分时域
$$H=\max\big(1\,\text{s},\ 2\,\max_m T^{path}_m+T_{dwell},\ H_{mission}\big)\quad〔E31\ L181〕.$$
选择规则 〔E31 L279-295〕：
$$m^*=\arg\min_m J_m,\quad\text{仅当 } J_{m^*}<J_{m_0}-0.02\ \text{且（R3 预瞄下）推迟 100 ms 的收益}>0.02\ \text{才换}.$$
附加业务门：
- **墙事件服务门**：若目标模式只能在路面"墙"服务截止之后才能交付，则该候选记 ∞（理由 `TARGET_SERVICE_AFTER_WALL_DEADLINE`）〔E31 L215-227〕。
- **TV 任务准入**：S1 式任务中 TV 须证明"同一纵向策略下的差动收益"才可当选 〔E31 L208-214〕〔E05 L77〕。
- **静态支配剪枝（可选）**：HG 当前时若 TC 后桥能力不高于 HG，则 TC 记 ∞ 〔E31 L201-205〕。

### 4.3 机械可达图（经 HG 中转）

```text
LG ⇄ HG ⇄ TC
      ⇅
      TV
```
`m1_mode_route`：源或目标是 HG 时一步直达；否则走 `[源, HG, 目标]`，并且每条边要通过健康检查 〔E39 L1-12〕。健康检查：某条以 HG 为端点的边失败一次，双向屏蔽 5 s；同一边第二次失败则本次运行锁死 〔E39 m1_transition_health〕。目标拆成路径后**只请求下一跳** 〔E31 L296-299〕。

### 4.4 请求准入（每 1 ms）〔E30 L119-127〕

请求被准入当且仅当同时满足：
1. `desired≠mode`、编码映射成功、`avail(desired)`；
2. 后桥处于物理授权（`authority==2`）、`can_request`、**不在事务中**；
3. 健康图允许该 PHYS 边；
4. 自上次实际模式变化起 ≥ `minimum_dwell_s`，且 `desired` 持续 ≥ `persistence_s`；
5. 非 S3 停车段、Recovery 允许；若目标是 TV，还要 `yaw_force_mapping_verified`。
Recovery 覆盖时，再对下一跳与最终目标用 D1 源端映射复核运动学/持续可行性/`TR_max>0`/HV 有效 〔E30 L128-136〕。源码强调："**发起新事务不需要完成 ACK；实际状态只由已确认观测更新**" 〔E30 L137-138〕。

### 4.5 MSS 事务状态机（Issue21 核心 + TV/返回扩展）〔E40〕

```text
0 HOLD --(actual=HG 且 target∈{LG,TC,TV})--> 1 UNLOAD --> 2 NEUTRAL --> 3 SYNC --> 4 ENGAGE
   --> 5 RESTORE --> 6 COMPLETE --(actual=target ∧ engagement_verified ∧ shift_status=4)--> 0
任一步：输入非有限 → 7 FAULT(4)；超时/失败 → FAULT 或 8 恢复分支
返回 HG：源为 TC/TV → m1_return_hg_step；源为 LG → m1_lg_return_step
```
（注：源码 HOLD 分支以 PHYS 码判断 `mode_actual==1`（HG）且 `mode_target∈{2,3,4}`（LG/TC/TV）〔E40 L49-55〕。）
A38 修订：RESTORE 期间保持 `shift_enable=1`；TC RESTORE 把保持的旧路径轮矩按 TC 份额重分配，直到上游请求获得物理授权（受 `restore_authority_wait_s` 限）〔E40 L6-8〕。

**D1 事务时长（保守上界，非实测）**：
$$T^{path}=\sum_{\text{edges}}\Big(\frac{|T_{m}|}{\dot T_{unload}}+t_{neutral}+\max(t_{sync},t_{sync}^{TC})+t_{engage}+t_{restore\,wait}\Big)+\mathbb{1}_{\text{复合路径}}\cdot(T_{dwell}+T_{persist})$$
源码标签 `D1_CURRENT_MSS_CONSERVATIVE_BOUNDS_NOT_MEASURED_DURATION`，且"不把 V1 实测时长计给 D1" 〔E37 d1_vehicle_transition_profile〕。

### 4.6 历史规则式 P4（对照用，非现行）

`strategy≠2` 时：有横摆需求→TV；低速且后轮滑移>κ_LG→LG；滑移>κ_TC→TC 〔E30 L114-116〕。这是 SOT §4 冻结的 P2/P3/P4 历史资产 〔E22〕，现行连续任务使用 MCQP 评分。

### 4.7 Recovery（脱困）与新 Owner 决策的关系

- 现行执行提交中，Recovery Supervisor 每 100 ms 计算到 LG/TV 的事务预算，覆盖时改写 $M_z$ 与允许请求，但**连续分配仍由 MCQP-C 完成** 〔E30 L81-108〕〔E62〕。
- **2026-12-04 Owner 决策**：RECOVERY 独立直接接管 Engine、P2、Main、Aux 转矩、8AT 挡位与后桥模式请求，**不使用 QP 或 MCQP-C 二次分配**；最终目标 LG/TV，HG 必要过渡；保留真实 TCU/MSS 〔E01〕。
> ⚠ 相异：现行执行（11-30）早于该决策；新决策的实现与证据位于 `offroad-self-recovery-lab`，**不在本审计源内**，此处仅说明缺口（G07-4）。

---

## 5. 代码入口、调用与 I/O（候选 9d509a9）

| 文件 | 作用 | I/O |
|---|---|---|
| `integration/mcqp_m1/control/p0_unified_step.m` 〔E30〕 | 可用性门、准入、执行解码 | O：`mode_request_PHYS`、`transaction_admitted`、`reason` 位 8（被拦） |
| `integration/mcqp_m1/control/mcqp_a41_native_step.m` 〔E31〕 | 100 ms 评分、路径拆分 | O：`desired`、`goal_desired`、`scores`、`steady_scores`、`transaction_loss`、`candidate_conditioned_cap_Nm` |
| `integration/mcqp_m1/m1_mode_route.m`、`m1_transition_health.m` 〔E39〕 | 机械可达图、失败屏蔽 | I：源/目标 CTRL → 路径与可行标志 |
| `integration/mcqp_m1/control/r14_issue21_transition_step.m` 〔E40〕 | MSS 相位机 | I：同步误差、拨叉位移、电机转矩/能力；O：`mode_to_P1C0`、`shift_enable`、电机命令 |
| `integration/mcqp_m1/control/r14_mss_lifecycle_sfun.m`（176 行） | 生命周期 S-Function、真实同步器载荷读回 | 断言：非恢复分支下 `fault==0` |
| `integration/v2d1_vehicle/d1_vehicle_transition_profile.m` 〔E37〕 | D1 保守事务时长 | → `duration_s`、`route_CTRL` |
| `integration/mcqp_m1/control/r3_parameters.m`、`r31_parameters.m` 〔E48〕 | 用 native08 实测事件表标定"已观测边时长/ACK 时长/入口转矩" | 读 `evidence/NATIVE08_MODE_EVENTS.json` |

---

## 6. 代表实验与证据边界（按方向）

| 方向 / 主题 | 实测（原证据） | 状态与边界 |
|---|---|---|
| HG→TC（A41 正式） | 两次原生 0–3.121 s，真实 HG 与 TC/ACK，功能 12/12；事件差 ≤1 个 1 ms 控制拍 〔E19 L412〕 | **正式有界 PASS（单场景）** |
| HG→TV（A41+MCQP-C） | 请求/准入/ENGAGE/ACK/COMPLETE = 0.660/0.955/1.127/1.682/1.700 s，经原控制器、MSS、Main/Aux、Simscape、轮胎兑现 〔E17 L336〕 | 候选；单工况 |
| 四模式机械贯通（PR #44） | 指定请求一次连续 12.624 s，HG→TC→HG→LG→HG→TV→HG 六笔 ACK/齿位/释放 〔E12 L207〕 | 有界 PASS；**指定请求≠自主选择** |
| 返回 HG 后掉线 | TC→HG、TV→HG 释放后 B 套筒越 ±0.5 mm 门，掉线 72/74 ms（R2 TV→HG 71 ms）〔E12 L208〕 → PR #48 修回中伺服后 **0/0 ms**，门不放宽 〔E10 L175〕 | 修复在该窗口成立 |
| LG→HG 带载 | ACK 后 399 ms 才恢复入口 90%，与前桥 2→3 换挡重合（$k_s\approx0.652$）〔E10 L175〕〔E11 L193〕 | **无缺口动力连续 FAIL**；PR #52 保挡握手：早期窗缺口 −88.13%，全窗仅 −5.46%（延期换挡回吐）〔E08〕 |
| 连续性口径修订 | Owner：持续交付但低于需求是"缺口"，不是"中断"；缺口积分保留为指标、不再要求为零；PR52 A/B 按新口径**均无中断** 〔E07〕 | 工况识别结果，不是通用认证 |
| TV 独立贡献 | 同 0.3 s 预瞄下 TV vs HG-only：横向 RMS 0.44264 vs 0.44208 m（TV 略差 0.13%）；TV 有真实差矩 RMS 92.37 N·m 〔E09 L161〕 | **否定性结果须写入论文**：当前弯道无独立横向优势 |
| V2-D1 台架六方向 | HG↔LG、HG↔TC、HG↔TV 各双向真实 ACK，无掉扭、故障 0，同步器峰 520、半轴 633 N·m 〔E02 L35〕 | 部件级；s30 跨降额振铃 FAIL |
| 850 m P2（D1 整车） | TV 请求 9999.0 ms，实际机械接合 11299.0 ms，接合期实际差扭峰值 108.52 N·m 〔E50〕 | 分段原生；约 1.3 s 事务时长为此次实测，非通用值 |
| S1-C2（PR #72） | 1.560 s 自主选 LG，1.660 s 准入，2.332 s 机械 ACK，2.334 s 可驱动；5.240 s MSS 经 HG 前往 TC；5.955 s 触发 0.05 m 倒退保护，未越顶 〔E61〕 | Draft；30 s 科学验收无结果；PR 正文另记后续 10 m 出辙证据（本稿未逐文件复核） |
| S3（PR #77） | 自主 C 组坑内九次评分均有 TV 候选、均未选 TV；固定 B 组 2.000 s 请求 TV，出辙前未获 ACK；B/C 坑内 TV 主动差矩 0 N·m；三组均由前桥牵引出辙 〔E60〕 | **TV 辅助增益无实测证据** |
| Recovery RA/RB/RC（PR #79） | RA 3.171 s、RB（固定 LG）3.081 s 到终点；RC 2.5835 s 中止（监控回执替换被 Windows 拒绝）；三组 TV 请求/ACK/差矩均为 0 〔E62〕 | Draft；已被 12-04 决策在方法上取代（见 §4.7） |

---

## 7. 手算小例与自测题

**例 1（D1 事务时长量级）**：设 $|T_m|=100$ N·m，卸载率 $\dot T=500$ N·m/s，$t_{neutral}=0.1$、$t_{sync}=0.3$、$t_{engage}=0.1$、$t_{restore}=0.1$ s（**仅示例数，非源码值**）：单边 $0.2+0.1+0.3+0.1+0.1=0.8$ s；LG→TC 经 HG 两边再加驻留 0.4+0.1：$\approx2.1$ s。于是评分时域 $H\ge2\times2.1+0.4=4.6$ s——解释了源码为何把 1 s 的原型时域放大。

**例 2（滞环判定）**：$J_{HG}=0.30$，$J_{TC}=0.27$：$0.27<0.30-0.02=0.28$ → 若推迟收益也 >0.02，则请求下一跳 TC（HG→TC 一步直达）。若当前为 LG、目标 TC，则请求下一跳 HG。

**例 3（换挡叠加缺口）**：LG→HG 返回窗口前桥请求 1799.4、实际 1044.4 N·m（$k_s\approx0.65$），后桥 ACK 当拍 −1.71 N·m 〔E10 L175〕〔E11 L193〕：此刻整车驱动主要靠前桥 ≈1044 N·m，相对请求缺 ≈755 N·m——这就是"缺口而非中断"的典型样本（新口径下不判动力中断）。

**自测题**
1. 为什么"发起事务不需要 ACK"，但"实际模式只能由已确认观测更新"？两者分别防止什么错误？
2. 当前为 TV、目标 LG，`m1_mode_route` 给出的路径与请求的第一跳分别是什么？
3. S3 中九次评分都有 TV 候选却从未选中，可能的代价项原因有哪些（列出 §4.2 中的三项）？如何设计公平实验验证 TV 独立贡献？

---

## 8. 缺口

- G07-1：宿主实际 `minimum_dwell_s`、`persistence_s`、MSS 超时参数未逐项读回（只读了原型值）。
- G07-2：LG→HG 带载动力连续仍 FAIL/缺口；TCU–MSS 协调保持 Draft，进一步调参已被 Owner 暂停 〔E08〕。
- G07-3：D1 各方向整车级事务时长仅有个别实测（850 m P2 的 TV），通用时长仍为保守上界。
- G07-4：12-04 新脱困决策（不经 MCQP-C）的实现/证据在独立仓库，不在本源范围。
- G07-5：TV 在整车层面的独立收益尚无正向实测（PR50 否定性、S3 零交付）。
