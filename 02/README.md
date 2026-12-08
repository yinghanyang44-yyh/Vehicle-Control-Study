# 14DOF整车动力学

学习状态 **已审阅**

[课程目录](../README.md) · [来源登记](../SOURCE_INDEX.md) · [公式索引](../10/README.md) · [源码导航](../11/README.md)

前置章节 [00](../00/README.md)

教材的 14DOF 描述是 6 个车身自由度、4 个车轮旋转与 4 个轮端垂向自由度。实际后刚桥引入桥体刚性约束，执行状态按动力学支路、约束与积分器逐项核查。以下保留候选车型自由度验数的缺口。

> 证据编号见 [MASTER_EVIDENCE.md](../10/master-evidence.md)；机器可读 [sources.json](../10/master-references.json)。
> 版本口径：主稿默认 **main 正式 A41 所用原生 Plant + SOT 冻结的结构口径**；850 m 候选 `9d509a9a…` 的 SUV/接触绑定用「⚠ 相异」标出。
> 前置：[01 动力系统](../01/README.md)；后续：[06 MCQP-C](../06/README.md) 使用本章的轮力/滑移/能力切片。

---

## 1. 学习目标

1. 写出"14DOF"的名义构成（车身 6 + 四轮各 2），并知道**本课题实际执行 Plant 的自由度与名义不完全一致**（后整体桥）。
2. 写出车身 Newton–Euler、车轮转动、轮胎纵向滑移与 Magic Formula 联合滑移的关系，知道各量的单位与符号约定。
3. 说清本课题车辆参数的**当前绑定**（CarSim E-Class SUV 工程基线 1919.2 kg）与**历史乘用车参数**（1921 kg）的区别，以及哪些"质量/惯量/半径"问题仍未闭合。
4. 能从代码索引找到车辆参数绑定、质量拆分、MF 能力切片和软土接触的入口。

---

## 2. 物理直觉

- 车身是一个刚体：三个平动（纵/横/垂）+ 三个转动（侧倾/俯仰/横摆）= 6 个自由度。
- 每个车轮有"上下跳动"（悬架/轮胎垂向）和"绕轴旋转"两个自由度：4×2 = 8，于是名义 6+8 = 14 〔E21〕〔E64〕。
- 驱动/制动控制真正作用的是**车轮转动方程**：电机/发动机转矩先改变轮速，轮速与车速之差形成滑移，滑移经轮胎模型产生地面力，地面力才推动车身。所以分配器只能"请求转矩"，能否变成牵引力取决于轮胎—路面能力（06 章的能力切片）。
- 软土上地面不再是刚性：有沉陷、推土阻力、负的"阻力力矩"，零速附近接触力对极小扰动很敏感——这正是 S1/S3 脱困难以认证的原因 〔E12〕〔E05〕。

---

## 3. 变量、单位与假设

| 符号 | 含义 | 单位 |
|---|---|---|
| $u,v,w$ | 车身坐标系纵/横/垂速度 | m/s |
| $p,q,r$ | 侧倾/俯仰/横摆角速度（代码中 `v(3)` 作为横摆率传给 TV 控制器 〔E30 L464〕） | rad/s |
| $\omega_i$ | 车轮 i 转速（i = FL, FR, RL, RR；整车向量 `v(8:11)`） | rad/s |
| $\kappa_i$ | 纵向滑移率（整车向量 `v(24:27)`） | – |
| $F_{x,i},F_{y,i},F_{z,i}$ | 轮胎坐标系三向力 | N |
| $J_w$ | 车轮转动惯量（铺装执行值 0.74063 kg·m²） | kg·m² 〔E48 r3_parameters〕 |
| $R_e$ | 有效滚动半径（多口径，见 01 §4.5） | m |
| $m, I_{zz}$ | 整车质量、横摆惯量 | kg, kg·m² |

**符号约定**（历史 14DOF 集成合同，项目坐标与 MathWorks 坐标的映射）〔E64〕：项目 $Y$ 向左、$Z$ 向上、横摆左转为正；MathWorks Vehicle Body 6DOF 为 SAE J670（$Y$ 右、$Z$ 下），适配层做符号翻转。$\Delta T_R=T_{RR}-T_{RL}$，$T_{FL}=T_{FR}=T_F/2$。

**假设与限制（源证据原话的转述）**：
- 轮胎：MathWorks 内置 `vdynPassCar` MF 参数，**不是目标 SUV 轮胎标定**；SUV 轮胎基线 `FAIL_NO_DEFENSIBLE_SOURCE`，手写 MF 系数禁止 〔E21〕〔E64〕（SOT §3.3，见 〔E21〕 行段说明）。
- 软土：原生 CarSim TMRW 接触（商用 DLL，本库不含其任何文件），只在其有效速度域与已核证工况内使用；低 μ MF 不得冒充软土 〔E16 L281〕〔E12〕。

---

## 4. 逐步推导（通用机理）→ 与现行实现的对应

### 4.1 车身 6DOF（通用 Newton–Euler，车身系）

$$m(\dot u - r v + q w)=\textstyle\sum F_x,\quad m(\dot v + r u - p w)=\sum F_y,\quad m(\dot w - q u + p v)=\sum F_z - mg\cos\theta\cos\phi$$
$$I_{xx}\dot p=\textstyle\sum M_x+\dots,\quad I_{yy}\dot q=\sum M_y+\dots,\quad I_{zz}\dot r=\sum M_z+\dots$$
（省略惯性积与陀螺耦合项）。平路平面约化：$m(\dot u-rv)=\sum F_x$，$m(\dot v+ru)=\sum F_y$，$I_{zz}\dot r=\sum M_z$。

**横摆力矩来自左右纵向力差**（后桥差矩的物理作用）：
$$M_z^{TV}=\frac{t_r}{2}\,(F_{x,RR}-F_{x,RL})\approx \frac{t_r}{2R_e}\,\Delta T_R\quad(\text{忽略滑移/惯性损失}).$$
这一关系就是 06 章 QP 中 $d_M=[0,0,t_r/(2R)]$ 的来源 〔E33 L13〕。

**→ 现行实现对应**：原生 Plant 的车身来自 MathWorks Vehicle Dynamics Blockset `Vehicle Body 6DOF`（继承自 M3/M4 集成，SOT 记录 `M3 integration commit = 6ae4f654…`）〔E21〕。车身方程在 SLX 内部，**本稿不改写成手写代码**。

### 4.2 车轮转动

$$J_w\dot\omega_i = T_{drv,i}-T_{brk,i}-R_e F_{x,i}-M_{y,i}.$$
SOT 对软土的重要修正：`MyRR = My + r·Fx` 是轮心/名义参考点的**有符号力矩**，不能仅凭 $R_c=-M_{yRR}/r<0$ 判定能力无效 〔E05 L76〕。

### 4.3 纵向滑移与 MF 联合滑移（通用）

驱动滑移常用定义（历史 14DOF 合同中项目自定义滑移）〔E64〕：
$$s_{drive}=\frac{R_e\omega-v_{xw}}{\max(|R_e\omega|,|v_{xw}|,0.5)} .$$
Magic Formula 纯纵滑：$F_x=D\sin\{C\arctan[B\kappa-E(B\kappa-\arctan B\kappa)]\}$；联合滑移时 $F_x$ 的可达上限随侧向力 $F_y$ 降低（"二维能力"）。

**→ 现行实现对应**：分配器不自己算 MF，而是读 Plant 每轮**同一接触包**里的 $F_z,F_y$，在当前 $F_y$ 下查询 MF 的纵向上限 `Fx_max_N`（"能力切片"），并要求包时间、轮号、接触通道逐项对齐，否则该轮无效 〔E45 p0_mf_domain L1-25〕。源码注释明确"Fx_max 已是当前 Fy 下的 MF 切片，**不得再套第二个摩擦椭圆**" 〔E31 L97〕。

### 4.4 质量与静载（与当前绑定的手算对应）

静态单轮载荷：$F_{z,f}=\dfrac{mg\,b}{2L},\ F_{z,r}=\dfrac{mg\,a}{2L}$。

---

## 5. 当前参数绑定（现行执行）与历史参数

| 参数 | 当前运行绑定（CarSim E-Class SUV V2 工程基线）〔E42〕 | 历史乘用车（已作废于目标车定量结论）〔E21〕 |
|---|---|---|
| 总质量 | 1919.2 kg（簧上 1590 + 前簧下 158.2 + 后簧下 171） | 1921 kg |
| 轴距 / 前后轴距质心 | 2.950 m / 1.2404 / 1.7096 m | 2.890 / 1.298 / 1.592 m |
| 质心高（整车/簧上） | 0.663 / 0.720 m | 0.620 m |
| 轮距 | 1.575 m（前后） | 1.636 m |
| $I_{xx}/I_{yy}/I_{zz}$（整车） | 1060.6 / 3493.9 / 3572.9 kg·m² | 1111.4 / 3432.3 / 3523.5 kg·m² |
| 轮胎 | 265/75 R16，$R_0$=0.402 m，**MF 系数来源 NONE** | vdynPassCar（乘用车） |

SOT v25.6 记录实际 Host 运行车为 1919.2 kg、轴距 2.95 m、轮距 1.575 m，并提醒工位早期场景的 2.89 m / 1.636 m 不能直接覆盖真实 Plant 〔E13〕。
**SUV 资产三层口径**：CarSim SUV 工程资产存在（`NOT_OEM_TARGET_CALIBRATED`）≠ 已完整绑定当前链 ≠ OEM 实车标定 〔E18〕。

> ⚠ 相异（850 m 候选 vs 名义）：`m1_bind_suv` 把簧上/簧下、质心、惯量与悬架线性化弹簧/阻尼写入原生模型工作区，并声明"完整 K&C 不等价""轮胎兼容另项" 〔E42〕。轮胎层面候选仍使用继承 MF（铺装）和 TMRW（软土）两套接触，不是 SUV MF 标定。

---

## 6. "14DOF"的实际自由度（重点核查结果）

| 口径 | 构成 | 证据 |
|---|---|---|
| SOT 冻结结构口径 / 历史 PassVeh14DOF | 车身 6 + 四轮（垂向 + 转动）×4 = 14 | 〔E21〕〔E64〕 |
| 当前执行 Plant（native08 / `ISSUE33_HG_NATIVE_PLANT_R1`） | 6DOF 车身 + **前 MacPherson**（无独立前载体惯量，前轮垂向即轮胎垂向积分器）+ **后整体桥**（两个后轮胎垂向积分器 + 一个独立桥体垂向自由度；桥体侧倾状态在原块内）+ 四轮转动 | 〔E43 m1_bind_split_mass L2,L25-26〕〔E43 m1_bind_split_dynamics L3〕 |

按源码注释计数：$6+2+2+1(\text{桥垂向})+1(\text{桥侧倾})+4(\text{转动})=16$ 个机械广义坐标（不含轮胎松弛、滤波等非机械状态）。**名称"14DOF"是继承标签**。
> 这是由源码注释推出的计数；本稿**未从 SLX 状态表逐项读回**，列为缺口 G02-1。请勿据此在论文中改写自由度数，直到 SLX 读回确认。

**质量重复计入问题（真实缺陷记录）**：冻结 native08 中，一条"平面簧下惯性支路"把 329.2 kg 经 40π rad/s 低通再次计入水平平动：$F=1919.2a+329.2H(a)$，低频等效 2248.4 kg；native08 平路纵向冲量残差 RMS 取 1919.2 kg 时 985.99 N、取 2248.4 kg 时 47.82 N 〔E44 L3-7〕。候选修复 `split_translation_v1/split_dynamics_v2`（车身 1590、前轮垂向各 79.1、后轮胎各 28、桥体 115 kg）**为可选开关**；850 m 冻结启动器未设置 `M1_MASS_MODEL`（推断默认不启用拆分，需运行归档核实，缺口 G02-2）〔E43 m1_patch_model L17-22〕〔E46〕。

**三维守恒问题**：PR #49 坡面角动量冲量差 119.514 N·m·s、能量账差 2.098 J，`PHYSICS_PASS` HOLD；PR #51 修复后四短窗 `PASS_BOUNDED_FOUR_SHORT_WINDOWS`（坡面能量差 0.0358 J），但不外推到长时、转向/外倾或 Accelerator 等价 〔E10 L179〕〔E09 区段 L165〕。850 m 运行器验收仍为 `PHYSICS_PASS=false`、严格能量/角动量 `NOT_PROMOTED` 〔E52〕。

---

## 7. 真实代码入口、调用与 I/O

| 作用 | 文件（候选 9d509a9 除非注明） | I/O |
|---|---|---|
| SUV 参数源 | `integration/mcqp_m1/suv_source/01_parameter_set/target_vehicle_suv_v2_parameters.m` L6-24 〔E42〕 | → `P.Vehicle/Tire/Aero/Steering` |
| 参数绑定 | `integration/mcqp_m1/m1_bind_suv.m` 〔E42〕 | 原生模型工作区 `VEH` → 写入质量/质心/惯量/静载 `F0z`/弹簧阻尼；返回绑定回执 |
| 模型补丁入口 | `integration/mcqp_m1/m1_patch_model.m` L1-22 〔E43〕 | 选模型 `ISSUE33_HG_VEHICLE_CANDIDATE_R1` / `ISSUE33_HG_NATIVE_PLANT_R1`；调用 SUV 绑定、可选质量拆分、求解器配置、空间驾驶员 S-Function |
| 质量拆分（可选） | `m1_bind_split_mass.m`、`m1_bind_split_dynamics.m` 〔E43〕 | 车身/桥体/轮垂向质量与惯量重写，带闭合断言 |
| MF 能力切片 | `integration/mcqp_m1/control/p0_mf_domain.m` 〔E45〕 | 70 维车辆反馈 + 接触包 → 每轮 `Fz_N, Fy_query_N, Fx_max_N, valid` |
| 混合路面域 | `integration/v2d1_vehicle/m1_mixed_controller_domain.m` 〔E45〕 | 23×4 原生接触包（延迟 ≤1 ms）→ 每轮能力；**SC2D-TYC 仅 shadow** |
| 原生 SLX | `ISSUE33_HG_NATIVE_PLANT_R1.slx` 等（SHA 见 〔E24〕〔E53〕） | 二进制，未在本库复制 |
| 历史 14DOF 合同 | 分支 `feat/14dof-highfidelity-fourwheel-r1` `models/final_14dof/evidence/*`（2026-09-13，历史）〔E64〕 | 坐标/符号/50:50 前桥合同 |

---

## 8. 代表实验与证据边界

| 实验 | 结果 | 边界 |
|---|---|---|
| TMRW 平地零速起步（PR #37/#39） | FULL Normal 连续 2.0 s、前进约 0.624 m、201/201 QP 〔E12 区段〕 | 平地工程链有界 PASS；零速 Fx/Fy 对微小侧向输入敏感 |
| 三维整车四短窗（PR #51） | 0.080 s × 4 窗守恒 PASS_BOUNDED 〔E09 区段〕 | 不外推长时/转向/外倾/Accelerator |
| S3 右后单轮陷地（PR #77） | 三组均出辙，前桥提供正向净冲量；求解器侧严格角动量/能量核算通过，500 μs 保持采样能量项与初始静平衡仍 FAIL 〔E60〕 | Draft；TV 差矩实际交付 0 |
| 850 m 联合回归 | A/B/C 三段原生到 850 m，接缝最大站差 0.0545 / 0.1022 mm；P5 软土速度误差 MAE 0.0238 m/s 〔E50〕 | 分段 + 接缝重建，整车连续性、能量、角动量资格未证 〔E51〕〔E52〕 |

---

## 9. 手算小例与自测题

**例 1（静载）**：$mg=1919.2\times9.81=18827$ N。前单轮 $18827\times1.7096/(2\times2.95)\approx5455$ N，后单轮 $18827\times1.2404/5.9\approx3958$ N——与质量闭合文件中的 5455.341 / 3958.335 N 一致 〔E44 L18〕。前重后轻，意味着后桥纵向能力天然小于前桥。

**例 2（加速载荷转移）**：$a_x=2$ m/s²（空间驾驶员加速上限 〔E47〕）：$\Delta F_z=m a_x h/L=1919.2\times2\times0.663/2.95\approx863$ N（整轴），后轴每轮增约 431 N。

**例 3（TV 横摆力矩）**：$t_r=1.575$ m，$R_e\approx0.304$ m，$\Delta T_R=140$ N·m（V1 TV 策略上限）：$M_z\approx1.575\times140/(2\times0.304)\approx363$ N·m。对照 PR #48 C 组实测纵向接地力差横摆 RMS 247.5 N·m 〔E10 L177〕。

**自测题**
1. 为什么 4.1 节中 $F=1919.2a+329.2H(a)$ 在低频等效为 2248.4 kg，而高频接近 1919.2 kg？
2. 若某轮 $F_y$ 增大，`Fx_max_N` 会怎样变化？为什么源码禁止在其上"再套一个椭圆"？
3. 已知名义 14DOF 与实际 Plant 构成，列出你需要从 SLX 读回的状态清单来确认实际自由度数。

---

## 10. 缺口

- G02-1：实际广义坐标数（≈16）未从 SLX 读回确认。
- G02-2：850 m 运行实际 `M1_MASS_MODEL`/求解器取值未在已提交启动器中出现，需运行归档读回。
- G02-3：SUV 轮胎 MF 标定仍无可辩护来源 〔E21〕；TMRW 非零转向/外倾功率门未解决 〔E46〕〔E06〕。
- G02-4：车身 6DOF 方程的具体惯性积/陀螺项以 MathWorks 库实现为准，本稿只给通用形式。
