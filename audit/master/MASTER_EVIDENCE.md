# MASTER_EVIDENCE — 硕士课题源审计（01/02/06/07 章）

> 唯一审计源：私有仓库 `yinghanyang44-yyh/master-thesis-dctvds`（只读，经 gh/API 与独立只读克隆读取；未写入、未改 refs、未评论、未运行仿真）。
> 审计日：2026-12-08。机器可读清单：[sources.json](sources.json)。章节：[01](01_PHEV动力系统构型与动力学.md) · [02](02_14DOF整车动力学.md) · [06](06_MCQP-C与多动力源联合分配.md) · [07](07_DC-TVDS模式选择及动态切换.md) · [公式/参数索引](FORMULA_PARAMETER_INDEX.md) · [给 09 的实验小表](09_实验小表素材.md) · [给 00 的学习依赖](00_学习依赖素材.md)

---

## 1. 版本审计结论（先读这里）

| 层级 | 对象 | 固定提交 | 日期 | 本稿用法 |
|---|---|---|---|---|
| 最新 SOT | `main:MASTER_PROJECT_SOT.md`（头标 v26.1 + 2026-12-04 Owner 专项决策） | `8599e98df93e46f93d3b011c55c88479a13b1314` | 2026-12-04 | 一切状态口径以此为准 |
| 正式工程基线（main） | `R14_A41_FRONT8AT_BOUNDED_ENGINEERING`，PR #21 合并 | 合并提交 `903973a1915c73f59a57dda7b6e190cc4a30e5dc`；指针 `integration/CURRENT_MAIN_BASELINE.json` @ `8599e98d…` | 2026-11-03 | 01/07 主稿默认（前桥 F1、V1 后桥、HG→TC 有界验收） |
| Owner 路线冻结（未合并） | V2-D1 后桥（G1 齿轮 + D1 电机包） | 记载于 SOT v26.0-A（`8599e98d…` L55-61） | 2026-11-16 | 01 主稿与 V1 并列 |
| SOT 登记的 MCQP-C 研发执行版本 | R2（PR #26） | `234dcb070789f6e13c09a89454859f21ca0fc9b6` | 2026-11-05 | 06 冻结口径参照 |
| **现行执行（最新工程候选）** | 850 m 联合回归冻结执行提交（分支 `yinghanyang44-yyh/m1-opt25-joint850`，**无 PR、未入 SOT**） | 执行 `9d509a9aeb4413a70df6168d5012a4cee5952e30`；回执归档 `1cfa530423fbe4c0c6253a535380362dce145d9f` | 2026-11-30 / 2026-12-02 | 02/06/07 代码讲解依据；结论按其回执原文 |

**关键事实**
1. **MCQP-C 不在 main**：main 树中不存在 `research/terrain_adaptive_allocator/…/mcqp_build.m`、`mcqp_params.m`、`integration/mcqp_a41/mcqp_tv_motor_map.m` 等文件（以 `git rev-parse <main>:<path>` 失败核对）。MCQP-C 的一切结果都是候选证据。
2. **2026-11-22 批量关闭**：58 个未合并 PR 于 2026-11-22 统一关闭（含 SOT 中称"OPEN/DRAFT"的 #26/#31/#35/#44/#45/#48/#52/#54/#63/#67 等），关闭评论为 "Archived: superseded by current lineage; full history preserved in verified cold backup"（示例：#67）。**SOT 未记录该批关闭**。本稿处理：关闭≠结果失效、≠晋级；其固定提交仍作证据，状态标 `DRAFT_PR_CANDIDATE`（关闭）。
3. **仍 OPEN（全部 Draft）**：#25、#27、#28、#32、#47、#50、#55、#56、#65、#71、#72、#77、#78、#79、#80。已合并：#2、#9、#21、#22、#23、#24。
4. **prestudy 工作区不是正式版本**：PR #73 `orca/prestudy-20261119-handoff` 与 #74–#76（Orca 阶段二 B/C/D）均已关闭，仅是离线研究归档；#75 的"9 km 能量接口与 SOC 再平衡"是离线接口研究，**不是** 9 km 整车运行证据。
5. **SOT 与现行执行的时间差**：SOT 最后整车状态快照为 v26.1（2026-11-16，`V2_D1_VEHICLE_NATIVE=NOT_RUN`）；其后 PR #72/#77/#79/#80 与 850 m 分支的整车原生结果**尚未被 SOT 收口**（SOT 12-04 段原文："其他历史整车状态待实际成果再统一收口"）。

## 2. 850 m 与 9 km：只按原证据

| 项 | 原证据原文要点 | 本稿口径 |
|---|---|---|
| 850 m | 三段原生 A（0→440.0024 m，冷启动）、B（438.838→510.0002 m）、C（509.894→850.000 m），A→B / B→C 接缝 5/5、9/9；P2 19/19、P5 11/11、P6 14/14；`failed=[]`；`full_vehicle_continuity_proven=false`；`formal_promotion=false`；原运行器各段 `M1_ROUTE_ENDPOINT_NOT_REACHED`（B/C 另有 `M1_MISSION_CLOCK_INCOMPLETE`）、`PHYSICS_PASS=false`、`MAIN_PROMOTION=NO` [E50][E51][E52] | **分段原生 + 实测接缝重建的 850 m 工程路线回归通过其预声明门**；不是单次连续 850 m，也不是整车能量/角动量资格 |
| 850 m 路线 | `six_phase_short`：P1 0、P2 100、P3a 230、P3b 285、P4 340、P5 440、P6 510–850 m [E47] | 工程短路线，不是原 9000 m 路谱 |
| 9 km（9000 m M1） | SOT 定义六阶段 9000 m 顺序 [E17]；V2-D1 README："M1 九公里连续整车候选……**全段原生执行当前为 HOLD**" [E46]；850 m README："正式晋级与 9 km 原路验证**待业主决策**" [E50 README] | **计划/候选，未完成**；无任何 9 km 原生完成回执 |

## 3. 正式 / 冻结 / 候选 / 历史 / 停止与失败（逐项分清）

| 类别 | 项目 | 证据 |
|---|---|---|
| 正式（main） | A41 有界工程基线；HG→TC 单场景 12/12、扩展 9/10、H3 PASS、**H4 FAIL** | [E19][E24] |
| Owner 冻结（路线/口径） | 架构冻结（前 P2+8AT / 后 DC-TVDS 四互斥模式 / 前后解耦）；V2-D1 唯一后桥开发主线；S1 R1 十项判据冻结（SHA256 `096b472c…`）；连续性"缺口≠中断"新口径；12-04 Recovery 不经 MCQP-C | [E20][E03][E10][E07][E01] |
| 工程候选 | MCQP-C R2/R3.1/D1 集成；V2-D1 部件 Scope C；S1-C2、S3、Recovery RA/RB/RC；850 m 联合回归 | [E17][E16][E02][E61][E60][E62][E50] |
| 历史 | 乘用车参数 1921 kg/2.89 m/1.636 m；PassVeh14DOF 历史集成；P2/P3/P4 规则式模式监督；V1 后桥（保留为正式历史基线与回退参照） | [E21][E64][E22][E03] |
| 停止 | V1 后桥新增研发与反复仿真；TCU–MSS 进一步调参、8AT×四模式联合重构与新能量算法实施；独立 SAC/DP/SC 节能算法；外部架构/算法对照（暂缓） | [E03][E08][E15] |
| 失败且保留 | A41 H4 Aux 过零；LG→HG 带载无缺口连续；s30 跨降额振铃；高速 TC+前桥 80 kW `ACTUAL_DC_OVERDRAW_TRIP`；原无损 1%/0.5% 映射门；严格 H/E；500 μs 保持采样能量项与初始静平衡；TV 同参考无独立横向优势（否定性结果）；S3 TV 差矩交付 0 | [E19][E10][E02][E04][E09][E60] |

## 4. 提请抛弃的过时方法（每条附证据）

| 过时方法/口径 | 替代 | 证据 |
|---|---|---|
| LG 1200 N·m 恒定外推到 0–17 m/s | 按 H21 电机速度断点与 LG 基速 10.031 m/s 绘速度域 | [E11] |
| R2 `scoreFiltered=mode==2`（锁住 TV 不评出口） | 评分所有可达候选含 TV 出口 | [E17] SOT 原文；[E31] L143 现行源码 |
| 旧乘用车参数作为目标 SUV 定量依据 | CarSim E-Class SUV 工程基线（1919.2 kg），并区分 OEM 未标定 | [E21][E18][E42] |
| "每拍零牵引缺口"的动力连续要求 | 有效牵引连续优先；缺口积分保留为指标 | [E07] |
| Recovery 经 MCQP-C 二次分配（PR #79 设计） | 12-04：RECOVERY 直接接管各动力源与挡位/模式 | [E01][E62] |
| 把模式最大能力相加（LG+TV） | 四层能力口径，模式并集 | [E14][E20] |
| 把"14DOF"直接当作实际广义坐标数 | 以 SLX 实际构成为准（后整体桥，按注释约 16 个机械坐标，待读回） | [E43][E21] |

> 注意：以上建议都基于 SOT 正文或现行源码，不基于分支名、Draft 标记或关闭状态。

## 5. 边界外更新成果（只说明缺口，不纳入）

- `offroad-self-recovery-lab`：12-04 Owner 决策指向的脱困事实源（PROJECT_SOT @ `7dc789a4fd0685c5cca6cc2abe2accc1080fa8c5`，PROJECT_INSTRUCTIONS @ `c6724c9390bd0e936e46c9c10bdc489491c556c8`，由 SOT L17-18 给出）。本审计源外，未读取。
- `offroad-2d-capability-lab`：SC2D-TYC（冻结 `9ac5951636a252ec3aaa4e103742117aa565aa9c`，由 SOT L275 给出）与 PR #71 TinyMLP 四轮二维能力。本审计源外。
- `UPC-AwardLab`：Issue #131（Accelerator B-A-B）、PR #130/#132（场景/LETE 定义）。本审计源外。
- `rear_mode_code_map_v1.m` 等运行时依赖不在仓库树中（来自本地运行时依赖目录），编码只能由调用处反推。

## 6. 证据表（逐条）

说明：`lines` 为该提交下文件行号；SOT 行号均对应 `8599e98d…` 版本。"经 SOT/PR 正文转引"的条目未逐行复核原文件。
| 键 | 状态 | 提交（40 位） | 路径 | 行 | 业务日期 | 结论 / 适用边界 |
|---|---|---|---|---|---|---|
| E01 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 13-24 | 2026-12-04 | 2026-12-04 Owner 决策：RECOVERY 独立直接接管 Engine/P2/Main/Aux/8AT/后桥模式，不经 QP/MCQP-C；NORMAL 继续 MCQP-C；实现在独立仓库 offroad-self-recovery-lab（本审计源外） |
| E02 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 28-47 | 2026-11-16 | v26.1：PR65 V2-D1 部件级 Scope C 收口；六方向真实 ACK；连续等级 LG×1.417/TC×1.444/TV+×1.500；s30 跨降额 FAIL；高速 TC 跳闸；READY_FOR_VEHICLE_INTEGRATION=NO |
| E03 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 55-61 | 2026-11-16 | v26.0-A Owner 路线冻结：V2-D1 唯一后桥开发主线；V1 新增研发停止但证据保留；G1 齿轮 26/104、31/99、20/26/72、25/37/99；D1 电机 170/80/1000、90/40/1000；同步器 800、半轴 1150 |
| E04 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 63-70 | 2026-11-16 | PR59–65 原生进度；有损映射 0.9408 与原 1%/0.5% 无损门 FAIL 分列 |
| E05 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 72-77 | 2026-11-16 | S1 任务定义；PR62/64 S1 3.000 s/2.787 m 未脱困；MyRR 有符号；TV 非直线脱困默认模式 |
| E06 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 79-91 | 2026-11-16 | PR67 离线接线；常规整车原生只用 Accelerator；S2/S3/六阶段受 TMRW 转向/外倾与材料绑定制约；晋级标志全部 NO/NOT_RUN |
| E07 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 99-115 | 2026-11-13 | v25.12 Owner 修订 SQ3：有效牵引连续优先，缺口≠中断；PR52 A/B 新口径下无中断 |
| E08 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 143-153 | 2026-11-13 | PR52 TCU–MSS 最小协调：早期窗缺口 −88.13%，全窗 −5.46%；进一步调参暂停 |
| E09 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 155-169 | 2026-11-12 | PR50 TV 同参考无独立横向优势（否定性结果）；PR51 三维四短窗守恒 PASS_BOUNDED |
| E10 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 171-183 | 2026-11-12 | PR48：71/74 ms 掉线→0/0 ms；LG→HG 399 ms 恢复与 8AT 2→3 重合；7 m/s A/B/C；PR49 坡面角动量/能量 HOLD |
| E11 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 185-197 | 2026-11-12 | H21 电机速度断点与 LG 基速 10.031 m/s；禁止 1200 N·m 恒定外推；46 次评分回放；250 m 带载 LG→HG 399 ms |
| E12 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 199-226 | 2026-11-12 | PR44 四模式六笔 ACK（指定请求）；返回 HG 掉线 72/74 ms；TMRW/三维/S3 物理门表 |
| E13 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 228 | 2026-11-12 | Host 运行车 1919.2 kg/2.95 m/1.575 m；铺装半径 0.30404、TMRW 0.402 m 不可混用 |
| E14 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 230-234 | 2026-11-12 | PR47：HG 2.2857、LG 5.4857、TV 3.2；四层能力口径；LG/TV 互斥只取并集 |
| E15 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 252-258 | 2026-11-10 | v24 控制方法：A_drv∩C_tire∩D_req；MCQP-C 独占模式与转矩权；D1(轮地 NET)/D2(动力可交付) 命名 |
| E16 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 260-289 | 2026-11-10 | R2 410 m 连续；R3.1 同 Plant 130 m A/B；SC2D-TYC/软土速度域限制 |
| E17 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 315-381 | 2026-11-05 | v23：R2 为 SOT 登记研发执行版本 234dcb07；A41 HG→TV 时序；原/R1/R2 指标表；scoreFiltered 旧规则需恢复退出决策 |
| E18 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 383-394 | 2026-11-05 | SUV 参数三层口径；半径 0.3040418/0.3093840/0.37448 分用途 |
| E19 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 407-444 | 2026-11-03 | A41 正式有界工程基线：HG→TC 12/12、9/10、H4 FAIL；A39 超速/断油反例被拒 |
| E20 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 1043-1131 | 2026-09-29 | 整车架构冻结：前 Engine+P2+8AT、后 DC-TVDS HG/TC/LG/TV 互斥、前后机械解耦、TV≠第四挡 |
| E21 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 1160-1241 | 2026-09-29 | 14DOF 结构=6+4×2；旧乘用车参数作废于目标车定量结论；SUV 轮胎基线无可辩护来源 |
| E22 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 1263-1313 | 2026-09-29 | P2/P3/P4 职责与模式生命周期 candidate→requested→interlock→actual（历史资产冻结） |
| E23 | FORMAL_SOT | `8599e98df93e46f93d3b011c55c88479a13b1314` | `MASTER_PROJECT_SOT.md` | 1607-1655 | 2026-09-29 | 多源多模式分配为论文主控制问题；优先级 安全>任务/牵引/稳定>驾驶性>能耗 |
| E24 | FORMAL_MAIN_BASELINE | `8599e98df93e46f93d3b011c55c88479a13b1314` | `integration/CURRENT_MAIN_BASELINE.json` | 1-38 | 2026-11-03 | R14_A41_FRONT8AT_BOUNDED_ENGINEERING，functional 12/12、extended 9/10、H4 FAIL、scientific_acceptance=false；六 SLX SHA |
| E25 | FORMAL_MAIN_BASELINE | `8599e98df93e46f93d3b011c55c88479a13b1314` | `integration/r14_execution/dependencies/f1_front_powertrain_parameters.m` | 1-62 | 2026-11-03 | F1 参数：Engine 120 kW/280 N·m/τ0.25；P2 70 kW/200 N·m/τ0.03；8AT 比 + 主减 3.23；换挡 0.35 s/0.65；HV 310 kW；前桥 1800 N·m（与候选同 blob f37a699e） |
| E26 | FORMAL_MAIN_BASELINE | `8599e98df93e46f93d3b011c55c88479a13b1314` | `integration/r14_execution/front_v3/f1_front_powertrain_eval_v1.m` | 1-130 | 2026-11-03 | F1 一步：smoothstep 速比过渡、k_s=1-0.35sin²(πp)、A40 不除 k_s、源一阶动态、P2 电功率（与候选同 blob b07dd445） |
| E30 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/p0_unified_step.m` | 1-494 | 2026-11-24 | 统一一步：可用性门 L34-41、Recovery L81-108、准入 L119-138、能力 L144-185、截断 L200、功率 L221-225、TV 夹紧 L227-235、modeStep L299/L444-475、电机解码 L336-347 |
| E31 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/mcqp_a41_native_step.m` | 1-738 | 2026-11-24 | MCQP-C 宿主：10 ms QP/100 ms 评分；能力释放律 L97-105；权重 L142；评分 L144-300；QP L327-377；modeMap L435-458；cost L505-508 |
| E32 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/mcqp_host_qp.m` | 1-88 | 2026-11-18 | NET 坐标宿主 QP；软土 Q=(T−Jα)/r，F_net=Q−Rc；可选 TMRW 转矩带（默认关） |
| E33 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `research/terrain_adaptive_allocator/claude_v1/src/mcqp_build.m` | 1-58 | 2026-11-03 | MCQP 原型 QP：目标、G 映射、箱约束、TV 速率、非负、功率、2D 切片（源自 Draft PR #25 原型，被候选调用） |
| E34 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `research/terrain_adaptive_allocator/claude_v1/src/mcqp_weights.m` | 1-30 | 2026-11-03 | 固定/自适应权重律 |
| E35 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `research/terrain_adaptive_allocator/claude_v1/src/mcqp_params.m` | 1-69 | 2026-11-03 | 原型参数：Fn/Mn/Tn=1000/200/100、wF/wM/wU/wD=1/1/0.05/0.02、switch_cost 0.05/hyst 0.02、release 4000 N/s；旧车辆字段 1921 kg/1.636 m |
| E36 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_a41/minimal_improvement/r2/mcqp_r2_solve.m` | 1-33 | 2026-11-04 | mpcActiveSetSolver 求解同一 SPD QP，失败回退 mcqp_solve；非 MPC 控制器 |
| E37 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/d1_vehicle_mode_map.m` | 1-29 | 2026-11-16 | D1 源端模式映射：TR_max、D1_rows、运动学/持续可行；LG 继续性转速预测 |
| E37 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/d1_vehicle_qp_rows.m` | 1-7 | 2026-11-16 | 把 D1 源端/同步器/半轴/HV 行追加到 QP |
| E37 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/d1_vehicle_transition_profile.m` | 1-14 | 2026-11-16 | D1 事务时长保守上界，标签 NOT_MEASURED_DURATION |
| E38 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `research/dctvds_v2_upgrade/d1_native_review_20261114/code/d1_parameter_bundle.m` | 1-56 | 2026-11-16 | D1 参数包：g=4、l=99/31、k_m=3.6、k_a=3.96、native_gains HG 4/LG 18.4/TC 4、Kd=15.84、保护 800/1150/1120、LGPositiveTmMax 121.79、请求策略 |
| E39 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_mode_route.m` | 1-12 | 2026-11-06 | 机械可达图：经 HG 中转；CTRL 编码 LG0 HG1 TV2 TC3 |
| E39 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_transition_health.m` | 1-30 | 2026-11-06 | 失败边双向屏蔽 5 s、二次失败锁死 |
| E40 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/r14_issue21_transition_step.m` | 1-60 | 2026-11-06 | MSS 相位 0 HOLD…7 FAULT；返回 HG 分支；A38 RESTORE 修订 |
| E41 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_a41/mcqp_tv_motor_map.m` | 1-5 | 2026-11-03 | V1 TV：T_R=(80/35)T_m，ΔT=-3.2T_a |
| E42 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_bind_suv.m` | 1-45 | 2026-11-05 | CarSim E-Class SUV 参数写入原生模型；K&C 不等价；轮胎兼容另项 |
| E42 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/suv_source/01_parameter_set/target_vehicle_suv_v2_parameters.m` | 6-24 | 2026-11-05 | 1919.2 kg、2.950 m、1.575 m、Izz 3572.85、265/75R16 R0 0.402、MF 系数来源 NONE |
| E43 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_bind_split_mass.m` | 1-40 | 2026-11-07 | native08 = 6DOF + 后整体桥；后轮胎垂向积分器 + 独立桥体垂向；前 MacPherson 无独立载体 |
| E43 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_bind_split_dynamics.m` | 1-25 | 2026-11-08 | 簧下垂向与桥侧倾状态在原块；横摆无独立簧下坐标 |
| E43 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/m1_patch_model.m` | 1-22 | 2026-11-07 | 模型补丁入口；M1_MASS_MODEL 可选拆分 |
| E44 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mass_closure/RESULT.md` | 1-20 | 2026-11-07 | 329.2 kg 水平惯性重复计入；低频等效 2248.4 kg；候选拆分质量表 |
| E45 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/p0_mf_domain.m` | 1-25 | 2026-11-05 | MF 能力切片：同一接触包 Fz/Fy 下的 Fx_max |
| E45 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/mcqp_wheel_torque_caps.m` | 1-13 | 2026-11-08 | 能力→轮端转矩，仅接受 NET 基 |
| E45 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/m1_mixed_controller_domain.m` | 1-20 | 2026-11-24 | 混合路面逐轮已施加接触的能力；SC2D-TYC 仅 shadow |
| E46 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/README.md` | 1-60 | 2026-11-24 | V2-D1 整车集成说明；M1 九公里连续候选全段原生执行 HOLD |
| E46 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/v2d1_vehicle/Run-V2D1.ps1` | 150-172 | 2026-11-30 | 运行开关：MCQP_REVISION=R3.1、ACCELERATOR、TMRW 接触后端；未设置 M1_MASS_MODEL |
| E47 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/scenario/six_phase_short/mission.json` | 1-60 | 2026-11-24 | 850 m 短路线：P1 0、P2 100、P3a 230、P3b 285、P4 340、P5 440、P6 510 m；加速 2、减速 2.5 m/s² |
| E48 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/r3_parameters.m` | 1-23 | 2026-11-07 | R3 候选开关；车轮 Iyy 0.74063；physToCtrl=[1 0 3 2] |
| E48 | ENGINEERING_CANDIDATE_NO_PR | `9d509a9aeb4413a70df6168d5012a4cee5952e30` | `integration/mcqp_m1/control/r31_parameters.m` | 1-33 | 2026-11-07 | R3.1 已交付预瞄、转向协调、横摆损失、恢复斜坡开关 |
| E50 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/REPORT.md` | 1-51 | 2026-12-02 | 850 m 联合回归：三段原生 0–440–510–850 m；P2 19/19、P5 11/11、P6 14/14；接缝 5/5、9/9；P5 MAE 0.0238 m/s；TV 请求 9999 ms→接合 11299 ms |
| E50 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/README.md` | 1-9 | 2026-12-02 | 850 m 联合回归目录说明：后两段由上游实测重建，整车状态/能量/角动量连续仍待验证；正式晋级与 9 km 原路验证待业主决策 |
| E51 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/FINAL_RECEIPT.json` | 1-95 | 2026-12-02 | failed=[]；full_vehicle_continuity_proven=false；formal_promotion=false |
| E52 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/NATIVE_OPERATING_ACCEPTANCE.json` | 1-66 | 2026-12-02 | 原运行器：A/B/C 各段 M1_ROUTE_ENDPOINT_NOT_REACHED/MISSION_CLOCK_INCOMPLETE；PHYSICS_PASS=false；MAIN_PROMOTION=NO |
| E53 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/FREEZE.json` | 1-62 | 2026-11-30 | 冻结执行提交 9d509a9；scope=850 m engineering route only；驾驶员 135 ms 前馈+软土积分；compiled_source_changes=[] |
| E53 | ENGINEERING_CANDIDATE_NO_PR | `1cfa530423fbe4c0c6253a535380362dce145d9f` | `research/m1_joint850_20261201/METHOD.md` | 1-21 | 2026-12-02 | 分段原生+实测接缝重建方法；不主张整车连续 |
| E60 | DRAFT_PR_CANDIDATE | `8f8999fe26a012f8845771801fd2ef91b1009208` | `integration/s3_rescue/evidence/vehicle_series/series_20261122_135147_101_A_D1TV_after_20261122_160610_974_B/S3_RESULTS.md` | – | 2026-11-23 | PR #77（OPEN/Draft）：S3 三组出辙；TV 九次未选/固定 B 未获 ACK；TV 差矩交付 0；经 PR 正文读取，文件未逐行复核 |
| E61 | DRAFT_PR_CANDIDATE | `a70196894904c0f9a717af0c2f69926237a32f33` | `integration/claude_s1_physics/s1c2/README.md` | – | 2026-11-20 | PR #72（OPEN/Draft）：S1-C2 自主选 LG、ACK 2.332 s；5.955 s 倒退保护；经 PR 正文读取 |
| E62 | DRAFT_PR_CANDIDATE_SUPERSEDED_BY_E01 | `59bd4f3621ab5be1915dc12d2735c37c398d6de2` | `research/recovery_20261123/closeout/README.md` | – | 2026-11-24 | PR #79（OPEN/Draft）：Recovery 经 MCQP-C 分配；RA/RB 到终点、RC 中止；TV 交付 0；方法被 12-04 Owner 决策取代 |
| E63 | CLOSED_NOT_FORMAL | `064faf3f0ef572d9a79ef4ef836e3d3de5592074` | `(PR 头提交)` | – | 2026-11-19 | PR #73 orca/prestudy-20261119-handoff 已关闭；工作区名 prestudy 不作正式版本 |
| E63 | CLOSED_NOT_FORMAL | `bb67f5ed89093fa2925d244212b1ebdbd74b58ee` | `research/orca_stage2_20261120/c_energy/README.md` | – | 2026-11-20 | PR #75（CLOSED）9 km 能量接口与 SOC 再平衡离线研究；不是 9 km 整车完成证据 |
| E64 | HISTORICAL | `aa1e5f12cf9d1346c08a2d8291856432df11fa0f` | `models/final_14dof/evidence/MATURE_MODEL_PROVENANCE.md` | 11-20 | 2026-09-13 | 历史 PassVeh14DOF：Vehicle Body 6DOF + 4×(垂向+转动)=14；vdynPassCar MF 非目标车标定 |
| E64 | HISTORICAL | `aa1e5f12cf9d1346c08a2d8291856432df11fa0f` | `models/final_14dof/evidence/14DOF_COORDINATE_SIGN_CONTRACT.csv` | 1-22 | 2026-09-13 | 项目/MathWorks 坐标与符号合同；T_FL=T_FR=T_F/2；ΔT=T_RR-T_RL |
| E65 | DRAFT_PR_CANDIDATE | `234dcb070789f6e13c09a89454859f21ca0fc9b6` | `integration/mcqp_a41/minimal_improvement/R2_FINAL_RESULT.md` | – | 2026-11-05 | PR #26（CLOSED/Draft，SOT v23 登记的 R2 执行版本）；经 SOT 转引，未逐文件复核 |
| E66 | DRAFT_PR_CANDIDATE | `8a8d6ce504abbe1faadc9494e2070d46beafdb92` | `integration/mcqp_r31/RESULT.md` | – | 2026-11-08 | PR #31（CLOSED/Draft）R3.1 同 Plant 130 m A/B；经 SOT 转引 |
| E67 | DRAFT_PR_CANDIDATE | `5be56650afbdde7a5e19863b9058d0c7489d5408` | `research/dctvds_v2_upgrade/d1_native_review_20261114/claude_closeout/CLOSEOUT_FINAL_REPORT_20261116.md` | – | 2026-11-16 | PR #65（OPEN/Draft）V2-D1 收口报告；经 SOT 转引 |
| E68 | DRAFT_PR_CANDIDATE | `ea56671b279984b53ed877b6ed45ad58ca6512f1` | `integration/paved_mechanical/owner_continuity/MAIN_REVIEW.md` | – | 2026-11-13 | PR #54（CLOSED/Draft）Owner 连续性口径只读复评；经 SOT 转引 |
