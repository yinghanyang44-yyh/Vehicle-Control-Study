# MCQP-C与多动力源联合分配

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [01](../01/README.md)、[02](../02/README.md)、[04](../04/README.md)、[05](../05/README.md)

> 证据编号见 [MASTER_EVIDENCE.md](../10/master-evidence.md)；机器可读 [sources.json](../10/master-references.json)。
> **版本口径（重要）**：MCQP-C **从未合并进 main**——main 只有 A41 正式工程基线与前桥 F1；MCQP-C 全部位于 Draft PR / 工程分支。因此本章"现行执行"= 850 m 联合回归冻结执行提交 `9d509a9aeb4413a70df6168d5012a4cee5952e30`（`MCQP_REVISION='R3.1'`，2026-11-30）〔E46 Run-V2D1 L172〕〔E53〕；SOT 正式登记的研发执行版本是 R2 `234dcb07…`（PR #26）〔E17〕。两者差异在 §8 标出。
> 前置：[01](../01/README.md)（能力映射）、[02](../02/README.md)（轮胎能力切片）。后续：[07](../07/README.md)（离散模式与 MSS）。

---

## 1. 学习目标

1. 写出 MCQP-C 的决策变量、目标函数、约束，并能从源码逐项对应。
2. 理解"**模式条件化（Mode-Conditioned）**"：同一个连续 QP 在不同后桥拓扑下用不同的能力上界与不等式行；离散模式由"每个候选模式解一次 QP 后比较代价"决定。
3. 理解"**能力感知（Capability-aware）**"对轮胎的依赖：每轮纵向能力切片来自 MF（铺装）或原生 TMRW/NET 坐标（软土），并有"降得快、升得慢"的释放律。
4. 清楚 MCQP-C 与执行层的分工：MCQP-C 只出 $[T_F,T_R,\Delta T_R]$ 与目标模式；真实 ACK、同步器、TCU 选挡**不归它管**。

---

## 2. 物理直觉

前桥（发动机+P2 经 8AT）和后桥（Main/Aux 经 DC-TVDS）是两个**独立**动力源，要共同满足驾驶员的纵向力 $F_x^{req}$ 和稳定控制的横摆力矩 $M_z^{req}$。
- 若只看总力，前后怎么分都行——冗余；冗余用"**轮胎利用率均衡**"消解：哪根轴附着余量大就多给（$\sum w_U\,\eta_i^2$）。
- 横摆力矩只有后桥差矩能直接给（前桥开式差速，左右相等），且只有 TV 拓扑下才有差矩自由度。
- 动力源/HV 功率/同步器/半轴都有硬限，写成线性不等式。
- 后桥换模要付出代价（卸载→空挡→同步→接合→恢复期间后桥转矩下降），所以"换不换模式"要把这段损失算进去，并加滞环防止抖动。

SOT 的上位表述：可执行能力 $=A_{drv}\cap C_{tire}\cap D_{req}$；MCQP-C **独占**模式与动力分配转矩权 〔E15 L258〕；优先级：硬安全/物理可行 > 任务完成/牵引/稳定 > 驾驶性/切换品质 > 能耗 〔E23〕。

---

## 3. 变量、单位与假设

| 符号 | 含义 | 单位 | 源码 |
|---|---|---|---|
| $u=[T_F,T_R,\Delta T_R]^\top$ | 前桥总轮端转矩、后桥公共转矩、后桥差矩 $T_{RR}-T_{RL}$ | N·m | `u` 〔E33 L3〕 |
| $G\in\mathbb R^{4\times3}$ | 转矩→每轮力映射，$G=\frac1{2R}\begin{bmatrix}1&0&0\\1&0&0\\0&1&-1\\0&1&1\end{bmatrix}$ | 1/m | 〔E33 L12〕 |
| $d_F=[1,1,0]/R,\ d_M=[0,0,t_r/(2R)]$ | 总纵向力、横摆力矩的线性化 | – | 〔E33 L13〕 |
| $c_i$ | 每轮纵向能力切片 `Fx_slice_N` | N | 〔E31 L99〕 |
| $R_{c,i}$ | 软土滚动/推土阻力 | N | 〔E32 L3〕 |
| $F_n,M_n,T_n$ | 归一化：1000 N、200 N·m、100 N·m | – | 〔E35 L50〕 |
| $w_F,w_M,w_U,w_D$ | 权重（原型设计值 1, 1, 0.05, 0.02；正则 1e-6） | – | 〔E35 L51〕 |
| $T_s$ | QP 周期 10 ms；模式评分 100 ms；执行 1 ms | s | 〔E31 L2-3〕〔E35 L8〕 |

**假设**：仅正驱动（drive-only，$T_{RL},T_{RR}\ge0$），制动/再生不在本 QP 内 〔E33 L50〕〔E30 L4〕；前桥开式差速；权重为"本原型的设计选择"，非辨识结果 〔E35 L49〕。

---

## 4. 逐步推导

### 4.1 每轮纵向力与两个合成量

$$F_{x,i}=G_iu\quad\Rightarrow\quad F_x^{tot}=d_Fu=\frac{T_F+T_R}{R},\qquad M_z=d_Mu=\frac{t_r}{2R}\Delta T_R .$$
（推导：后右 $-$ 后左 $=\frac{(T_R+\Delta T)-(T_R-\Delta T)}{2R}=\Delta T/R$，再乘 $t_r/2$。）

### 4.2 目标函数（mode-conditioned capability-aware QP）

源码注释原式 〔E33 L3-5〕：
$$\min_u\ w_F\Big(\frac{F_x^{tot}(u)-F_x^{req}-\sum R_c}{F_n}\Big)^2+w_M\Big(\frac{M_z(u)-M_z^{req}}{M_n}\Big)^2+\sum_i w_{U,i}\Big(\frac{F_{x,i}(u)}{c_i}\Big)^2+w_D\Big\|\frac{u-u_{prev}}{T_n}\Big\|^2+\text{reg}\Big\|\frac{u}{T_n}\Big\|^2 .$$
- 第 1 项：总牵引跟踪（软土时把阻力 $\sum R_c$ 加到目标里，即"毛力 = 需求 + 阻力"）。
- 第 2 项：横摆力矩跟踪。
- 第 3 项：每轮利用率平方和——**这是前后分配的真正决定项**；分母 $c_i$ 用 $\max(c_i,50)$ 防除零，50 N 只作用于归一化，不作用于约束 〔E33 L25-29〕。
- 第 4 项：与上一周期指令的平滑；模式评分时 `D.steady=true` 令 $w_D=0$（比较稳态价值，不比较过渡）〔E33 L22〕。

展开为标准二次型 $\tfrac12u^\top Hu+f^\top u$：
$$H=2\Big[w_F\frac{d_F^\top d_F}{F_n^2}+w_M\frac{d_M^\top d_M}{M_n^2}+\frac{w_D+\text{reg}}{T_n^2}I+\sum_i w_{U,i}\frac{G_i^\top G_i}{\max(c_i,50)^2}\Big],$$
$$f=-2\Big[w_F\frac{t_F}{F_n^2}d_F^\top+w_M\frac{M_z^{req}}{M_n^2}d_M^\top+\frac{w_D}{T_n^2}u_{prev}\Big],\quad t_F=F_x^{req}+\textstyle\sum R_c .$$
对应 〔E33 L23-30〕。

### 4.3 约束

| 约束 | 数学式 | 源码 |
|---|---|---|
| 驱动箱约束 | $0\le T_F\le T_F^{avail}$，$0\le T_R\le T_R^{max}(\text{mode})$，非 TV 时 $\Delta T_R=0$ | 〔E33 L32-33〕 |
| TV 差矩箱 + 速率 | $-\Delta T^{max}\le\Delta T_R\le\Delta T^{max}$；$|\Delta T_R-\Delta T_R^{prev}|\le 720\,T_s$（N·m/s）| 〔E33 L35-47〕〔E31 L346〕 |
| 后轮非负 | $\Delta T_R\le T_R,\ -\Delta T_R\le T_R$ | 〔E33 L50〕 |
| 共享功率 | $\dfrac{T_F+T_R}{R}\,v\le P_{HV}+P_{eng}$ | 〔E33 L51-53〕〔E31 L61-62〕 |
| 每轮二维能力切片 | $G_iu\le c_i$（$c_i$=当前 $F_y$ 下的 MF 纵向上限） | 〔E33 L54-55〕 |
| D1 源端行（V2-D1） | $A_{D1}u\le b_{D1}$：电机源端、六端同步器、半轴、HV 源端 | 〔E37 d1_vehicle_qp_rows〕 |

**降得快、升得慢**：$c_i[k]=\min(c_i^{raw},\,c_i[k-1]+4000\,T_s)$（N/s）——能力下降立刻生效，回升被限速 〔E31 L98-99〕〔E35 L47〕。软土走 SC2D-TYC 适配器时由适配器在 1 ms 侧做唯一一次限速，避免重复 〔E31 L100-105〕。

### 4.4 自适应权重（现行执行用 `'adaptive'`）〔E31 L142〕〔E34〕

$$s_{lat}=\mathrm{clip}\Big(\frac{\max(\eta_{lat,RL},\eta_{lat,RR})-0.60}{0.30},0,1\Big),\quad s_{yaw}=\max(\text{yaw\_risk},s_{lat}),$$
$$w_M=w_{M0}(1+4s_{yaw}),\quad w_F=w_{F0}(1+1.0\,\bar p_{soft})(1-0.5s_{yaw}),$$
$$w_{U,i}=w_{U0}\Big(1+10\big[\tfrac{(\eta_i-0.7)^+}{0.3}\big]^2\Big)(1+3(1-\text{conf}_i)),\quad w_D=w_{D0}\,\mathrm{clip}(e^{0.5\rho_{cap}},0.2,3.0).$$
**现行实现的实际输入**：宿主把 `yaw_risk=0`、`p_soft_est=0` 写死 〔E31 L141〕，所以现行 $s_{yaw}=s_{lat}$（只由后轮侧向利用率驱动），$w_F$ 的软土项**不起作用**；软土影响只经能力切片 $c_i$ 与 $R_c$ 进入。
> 通用机理 vs 实现：论文若写"权重随地形概率自适应"，需注明现行执行未接入地形概率（缺口 G06-2）。

### 4.5 软土 NET 坐标（宿主扩展）〔E32〕

软土轮以"净力"建模：$Q_i=(T_i-J_i\alpha_i)/r_i$，$F^{net}_{x,i}=Q_i-R_{c,i}$。宿主把软土轮的映射行替换为 $G_i=\text{torqueMap}_i/r_i$、偏置 $c_i=$`force_offset_N`，并注明：**不要既从 D1 中减 $R_c$、又把 $R_c$ 加到力目标** 〔E32 L1-6, L24-35〕。可选（默认关闭）的 M1–M3 候选用原生 TMRW 轮轴转矩带 $[T_{brk},T_{drv}]$ 代替对称 NET 行 〔E32 L40-81〕。

### 4.6 从 QP 解到执行（分层截断）

1. QP 解 $u^*$ 经 `mcqp_r2_solve`：R2025a `mpcActiveSetSolver` 求解同一 SPD QP，失败则回退原 `mcqp_solve`；源码注明"这是同一 QP 的实现适配，**不是 MPC 控制器**" 〔E36 L2-3, L19-21〕。
2. 宿主再取 $F=\min(T_F^{cap},u_1^+)$、$T=\min(T_R^{cap},u_2^+)$，过共享功率比例缩放 〔E30 L200, L221-225〕。
3. TV 时差矩再按当前车轮能力夹紧 $\max(-T,T-c^{\tau}_{RL})\le\Delta\le\min(T,c^\tau_{RR}-T)$，不可行则 $T=\Delta=0$ 并置原因位 〔E30 L227-235〕。
4. 后桥经"冻结的模式控制器"（各模式自身的速率/滑移律）得到 $T_{exec},\Delta_{exec}$ 〔E30 L299, L444-475〕；前桥按"后桥可信道路贡献"重新补足（只把路面可承受的后桥转矩记作已交付，不把打滑轮的多余轴矩算牵引）〔E30 L266-277 区段〕。
5. 解码为电机请求：V1 LG/HG $T_m=T/K$；TC $T_m=T_a=T/(2K_{TC})$；TV `mcqp_tv_motor_map`；D1 由真实源映射接管 〔E30 L336-347〕。

---

## 5. 离散模式联合（"MC"部分，详见 07 章）

每 100 ms（且后桥不在事务中、能力有效）对候选集合评分 〔E31 L144, L167-300〕：
- 候选：默认 {LG, HG, TC}；TV 仅在"已注册"（V1 需原生证明；D1 由 Owner 授权的实验候选注册）后加入 〔E31 L56-58, L169-170〕。
- 每个候选 $m$：用该模式的 $T_R^{max},\Delta T^{max}$ 及 D1 行解一次稳态 QP，代价 $J_m$；非当前模式再加
 $$J_m\leftarrow J_m+\underbrace{0.05}_{\text{switch\_cost}}+\frac{1}{H}\sum_k \Delta t_k\big[J^{(k)}_{\text{过渡,后桥=0}}-J_m\big]^+,$$
 其中 $H$ = 评分时域（≥1 s，且 ≥ 往返事务时长×2+驻留）〔E31 L181, L240-275〕。
- 选择：$\arg\min J$，只有当 $J_{best}<J_{cur}-0.02$（滞环）才换 〔E31 L295〕；R3 预瞄下还要求"推迟 100 ms 的收益"大于滞环 〔E31 L279-292〕。
- 经 `m1_mode_route` 把目标拆成机械可达路径（经 HG 中转），只请求下一跳 〔E31 L296-299〕〔E39〕。

---

## 6. 真实代码入口、调用与 I/O（候选 9d509a9）

```text
p0_unified_controller_sfun (1 ms)                      〔E30 外层, 359 行〕
 └ p0_unified_step(U,S,P)                              〔E30〕  I: Fx_req,Mz_req,70维车辆,wheels(4),front,rear,hv
     ├ (可选) recovery_supervisor_step                 Recovery 覆盖 Mz/目标
     ├ mcqp_a41_native_step(U,S,P,mode,avail)          〔E31〕  10 ms QP / 100 ms 评分 / 1 ms 保持
     │   ├ mcqp_params (原型参数)                     〔E35〕
     │   ├ mcqp_weights('adaptive',...)                〔E34〕
     │   ├ nativeCaps → p2_prepare_capabilities_v1 ; modeMap → d1_vehicle_mode_map  〔E37〕
     │   ├ mcqp_host_qp → mcqp_build (+ mcqp_force_qp, d1_vehicle_qp_rows)          〔E32〕〔E33〕
     │   └ mcqp_r2_solve → mpcActiveSetSolver | mcqp_solve                           〔E36〕
     ├ 截断/功率缩放/TV 夹紧 → modeStep(冻结模式控制器) → 电机请求解码
     └ O: front_axle_request_Nm, rear_axle_request_Nm, DeltaT_rear_Nm, mode_request_PHYS, transaction_admitted, 诊断位 reason
```
`reason` 位：1 域无效、2 功率缩放、4 TV 切片不可行、8 换模被拦、16 后桥不可用、32 TV 映射未核证、64/128/256 软土观测临时/冲突/地面能力不足 〔E30 L190-252 区段〕。

---

## 7. 代表实验与证据边界

| 实验（提交） | 结果（原证据数字） | 边界 |
|---|---|---|
| 原 MCQP-C vs A41 同工况（`234dcb07`，2026-11-03/05） | 附加横摆力矩误差 RMS −42.84%，高滑移时长 −75.19%，轮胎系 Fx 积分 −2.32%，峰值 jerk +19.1% 〔E17 L336-338〕 | 单一 3.5 s TV 工况；Fx 积分≠车身净牵引 |
| 原/R1/R2 3.5 s（同上） | Fx 积分 16332.9→16455.8→16544.5 N·s；峰值 jerk 178.0→157.6→157.6；Mz 误差 RMS 189.3→185.9→181.6 N·m；p99 更新 18.0→28.9→24.6 ms；351/351 QP 〔E17 L340-350〕 | 8/351 次 >10 ms，最大 130 ms；10 ms 硬实时未达资格 |
| R2 410 m 连续（PR #27 `3d69b658`） | 410 m / 29.375 s，2938/2938 QP，真实 HG→TV、TV→HG、HG→LG 〔E16 L264〕 | LG→HG 未 ACK、TC 未真实接合 |
| R3.1 vs R2 同 Plant 130 m（PR #31 `8a8d6ce5`） | 弯道横向 RMS 1.1455→0.2709 m（−76.35%）；爬坡最大 |κ| 1.214→0.136；纵向接触合力均值 +24.68%；jerk RMS 1.972→2.734 变差 〔E16 L267〕 | 研究候选；短坡保持 TV 不证明 LG/TC 优势 |
| 46 次评分回放（PR #45/#47） | 原 4 候选 184 分数回放最大差 3.46e−11；39.404 m 处 TV 局部代价更低但路径积分较 HG 高 357.57 〔E11 L191〕 | 静态集合包含不能证明评分全时域违反 |
| 850 m 联合回归 P5 软土（`9d509a9`） | 453.53–505.22 m：速度误差 MAE 0.4282（历史关闭）→0.0237（已验收）→0.0238 m/s（联合），净牵引冲量 −0.57→329.95→330.04 N·s 〔E50〕 | 改善主要来自**驾驶员软土积分**开关，不是 MCQP 本体修改（FREEZE `compiled_source_changes=[]`，驾驶员开关 `integral=true`）〔E53〕；分段运行 |

---

## 8. 冻结/登记版本 vs 现行执行的相异

| 项 | SOT 登记 R2（`234dcb07`）〔E17〕 | 现行执行 R3.1 + D1（`9d509a9`）〔E31〕〔E48〕 |
|---|---|---|
| 评分 | 稳态 QP + 事务损失 | + R3 路面预瞄（8 节点、≤10 s）、R3.1 "已交付预瞄"与推迟收益 |
| TV 评分 | `scoreFiltered=mode==2`（旧工况锁定 TV 不评出口） | `scoreFiltered=false`："评分所有可达候选，包括 TV 出口" 〔E31 L143〕 |
| 后桥能力 | V1 固定增益 | D1 源端/同步器/半轴/HV 行进入 QP 〔E37〕 |
| 软土 | MF 铺装 | NET 坐标 + 原生接触域；SC2D-TYC 在混合路面仅 shadow 〔E32〕〔E45〕 |
| 车辆 | 1921 kg 旧乘用车 | 1919.2 kg CarSim SUV 绑定 〔E42〕 |

> **提请抛弃的旧方法（附证据）**：(1) R2 的 `scoreFiltered=mode==2` 只适用于无 TV 出向候选的旧工况，连续任务须恢复退出决策——SOT v23 原文 〔E17 区段 L379〕，现行源码已改 〔E31 L143〕。(2) `mcqp_params.m` 中 `P.veh.m=1921, track=1.636` 是旧乘用车值；宿主只覆盖了 `R` 与 `track` 〔E31 L53〕，其余车辆字段若被引用即为过时值（未追踪使用点，缺口 G06-3）。(3) 12-04 Owner 决策：脱困 RECOVERY **不再经 QP/MCQP-C 二次分配** 〔E01〕；而现行执行提交（11-30）中 Recovery Supervisor 仍通过 MCQP-C 分配 〔E30 L81-108〕〔E62〕——在本研究源内该新规则尚无实现证据。

---

## 9. 手算小例与自测题

**例 1（无约束最优）**：$R=0.31$ m，$t_r=1.575$ m，$F_x^{req}=3000$ N，$M_z^{req}=300$ N·m，四轮能力相等，忽略 $w_D$、reg。
跟踪项最优：$T_F+T_R=3000\times0.31=930$ N·m；$\Delta T_R=300\times2\times0.31/1.575\approx118.1$ N·m。利用率项 $\propto T_F^2+T_R^2+\Delta T_R^2$（四轮能力相等时可证），在和固定下取 $T_F=T_R=465$ N·m。验证非负：$118.1\le465$ ✓。功率：$v=20$ m/s 时 $3000\times20=60$ kW ≪ 310+120 kW ✓。

**例 2（能力不对称）**：若前轮能力 $c_F$ 是后轮 $c_R$ 的一半，利用率项 $\propto T_F^2/c_F^2+T_R^2/c_R^2$，最优比 $T_F/T_R=c_F^2/c_R^2=1/4$，即 $T_F=186$、$T_R=744$ N·m。——"能力感知"的实质：**按能力平方比分配**（在利用率项主导时）。

**例 3（换模判据）**：当前 HG 代价 0.300；LG 稳态 0.200，事务损失项 0.040。$J_{LG}=0.200+0.05+0.040=0.290$，$0.290<0.300-0.02=0.280$？否 → 不换。

**自测题**
1. 为什么评分时令 $w_D=0$，而实际 10 ms 分配保留 $w_D$？
2. 若某后轮 $c_{RL}=0$（陷地失撑），TV 模式下约束 $G_{RL}u\le0$ 与 $\Delta T\le T_R$ 共同意味着什么？
3. 现行执行中 $w_F$ 的软土项为何不起作用？如果要让它起作用，需要接入哪个输入？

---

## 10. 缺口

- G06-1：现行执行中权重/归一化是否被宿主参数（`P.*`）进一步覆盖，只核到 `R/track/power/allow_unverified`；其余沿用原型值（推断）。
- G06-2：`yaw_risk`、`p_soft_est` 写死为 0，地形概率自适应未实现。
- G06-3：`mcqp_params` 旧车辆字段的使用点未追踪。
- G06-4：10 ms QP 的硬实时资格未取得（历史 p99 24.6 ms、最大 130 ms）〔E17〕；850 m 运行的分配耗时统计未在已读回执中出现。
- G06-5：能量优化（SOC/效率目标）**未进入**现行 QP 目标——SOT 保留为论文章节但独立 SAC/DP/SC 实施暂缓 〔E15〕〔E11 区段〕。
