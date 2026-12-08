# 固定来源索引

每条记录对应一份本地文件。业务日期来自批准清单。

## master/A41/f1\_front\_powertrain\_eval\_v1.m

- [库内完整文件](files/master/A41/f1_front_powertrain_eval_v1.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/8599e98df93e46f93d3b011c55c88479a13b1314/integration/r14_execution/front_v3/f1_front_powertrain_eval_v1.m#L1-L130)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 8599e98df93e46f93d3b011c55c88479a13b1314
- 源路径 integration/r14\_execution/front\_v3/f1\_front\_powertrain\_eval\_v1.m
- SHA256 c68c6ddc07f653109fd5fd9d7e3f6ab2f16e262ec9b75f99778a42d48cb82a3c
- 业务日期 2026-11-03
- 证据状态 冻结
- 结论 F1 一步：smoothstep 速比过渡、k\_s=1-0.35sin²(πp)、A40 不除 k\_s、源一阶动态、P2 电功率（与候选同 blob b07dd445）
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 01、11
- 相关源行 1–130

## master/A41/f1\_front\_powertrain\_parameters.m

- [库内完整文件](files/master/A41/f1_front_powertrain_parameters.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/8599e98df93e46f93d3b011c55c88479a13b1314/integration/r14_execution/dependencies/f1_front_powertrain_parameters.m#L1-L62)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 8599e98df93e46f93d3b011c55c88479a13b1314
- 源路径 integration/r14\_execution/dependencies/f1\_front\_powertrain\_parameters.m
- SHA256 913bc474b19da3c6ab79f7b6da3b7023b1bfae7c909aafa295e63fd932b76c55
- 业务日期 2026-11-03
- 证据状态 冻结
- 结论 F1 参数：Engine 120 kW/280 N·m/τ0.25；P2 70 kW/200 N·m/τ0.03；8AT 比 + 主减 3.23；换挡 0.35 s/0.65；HV 310 kW；前桥 1800 N·m（与候选同 blob f37a699e）
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 01、11
- 相关源行 1–62

## master/d1\_parameter\_bundle.m

- [库内完整文件](files/master/d1_parameter_bundle.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/research/dctvds_v2_upgrade/d1_native_review_20261114/code/d1_parameter_bundle.m#L1-L56)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_parameter\_bundle.m
- SHA256 b43179b469cf20104e6b80a4612a66aaf9f95329d4a59c27f24863cc183b85ee
- 业务日期 2026-11-16
- 证据状态 工程候选
- 结论 D1 参数包：g=4、l=99/31、k\_m=3.6、k\_a=3.96、native\_gains HG 4/LG 18.4/TC 4、Kd=15.84、保护 800/1150/1120、LGPositiveTmMax 121.79、请求策略
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 01、11
- 相关源行 1–56

## master/d1\_vehicle\_mode\_map.m

- [库内完整文件](files/master/d1_vehicle_mode_map.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/v2d1_vehicle/d1_vehicle_mode_map.m#L1-L29)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/v2d1\_vehicle/d1\_vehicle\_mode\_map.m
- SHA256 4095ef15553b208697b4815ceeedf85c56ed02bf1e8f99ea2371462eaadd3939
- 业务日期 2026-11-16
- 证据状态 工程候选
- 结论 D1 源端模式映射：TR\_max、D1\_rows、运动学/持续可行；LG 继续性转速预测
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 01、06、07、11
- 相关源行 1–29

## master/d1\_vehicle\_qp\_rows.m

- [库内完整文件](files/master/d1_vehicle_qp_rows.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/v2d1_vehicle/d1_vehicle_qp_rows.m#L1-L7)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/v2d1\_vehicle/d1\_vehicle\_qp\_rows.m
- SHA256 2e7fcb12a785a3d0b7a743489ef5733049a89e86b0a446340d53a783c1ff73fe
- 业务日期 2026-11-16
- 证据状态 工程候选
- 结论 把 D1 源端/同步器/半轴/HV 行追加到 QP
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–7

## master/d1\_vehicle\_transition\_profile.m

- [库内完整文件](files/master/d1_vehicle_transition_profile.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/v2d1_vehicle/d1_vehicle_transition_profile.m#L1-L14)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/v2d1\_vehicle/d1\_vehicle\_transition\_profile.m
- SHA256 4901be7e2a2fa59b3b22e61f368e737de5d9c9e2ea8d8dabd23130275d3aa046
- 业务日期 2026-11-16
- 证据状态 工程候选
- 结论 D1 事务时长保守上界，标签 NOT\_MEASURED\_DURATION
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 07、11
- 相关源行 1–14

## master/m1\_bind\_suv.m

- [库内完整文件](files/master/m1_bind_suv.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/m1_bind_suv.m#L1-L45)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/m1\_bind\_suv.m
- SHA256 ac8d67d5bd5f856554156ff313220eee32d7351ecd108b085699ed49e1b49730
- 业务日期 2026-11-05
- 证据状态 工程候选
- 结论 CarSim E-Class SUV 参数写入原生模型；K&C 不等价；轮胎兼容另项
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 02、11
- 相关源行 1–45

## master/m1\_mixed\_controller\_domain.m

- [库内完整文件](files/master/m1_mixed_controller_domain.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/v2d1_vehicle/m1_mixed_controller_domain.m#L1-L20)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/v2d1\_vehicle/m1\_mixed\_controller\_domain.m
- SHA256 37a73f69745e95fc02e1b761c3126485403da40e414caa730be82bbed8ffb6ae
- 业务日期 2026-11-24
- 证据状态 工程候选
- 结论 混合路面逐轮已施加接触的能力；SC2D-TYC 仅 shadow
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 02、06、11
- 相关源行 1–20

## master/m1\_mode\_route.m

- [库内完整文件](files/master/m1_mode_route.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/m1_mode_route.m#L1-L12)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/m1\_mode\_route.m
- SHA256 8d93e1265cec576452626624b701b4a2660f6c8840af845b8492f3048887e95b
- 业务日期 2026-11-06
- 证据状态 工程候选
- 结论 机械可达图：经 HG 中转；CTRL 编码 LG0 HG1 TV2 TC3
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 07、11
- 相关源行 1–12

## master/m1\_transition\_health.m

- [库内完整文件](files/master/m1_transition_health.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/m1_transition_health.m#L1-L30)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/m1\_transition\_health.m
- SHA256 780c5bd5b6bba089fc004d91c5582431f91c15c0d02d73e91ce50220475c495b
- 业务日期 2026-11-06
- 证据状态 工程候选
- 结论 失败边双向屏蔽 5 s、二次失败锁死
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 07、11
- 相关源行 1–30

## master/mcqp\_a41\_native\_step.m

- [库内完整文件](files/master/mcqp_a41_native_step.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/mcqp_a41_native_step.m#L1-L738)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/mcqp\_a41\_native\_step.m
- SHA256 85a8576a698299e57798ef6d8682c90e1bc0cf5c35d679128abfce307e948df6
- 业务日期 2026-11-24
- 证据状态 工程候选
- 结论 MCQP-C 宿主：10 ms QP/100 ms 评分；能力释放律 L97-105；权重 L142；评分 L144-300；QP L327-377；modeMap L435-458；cost L505-508
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、07、11
- 相关源行 1–738

## master/mcqp\_build.m

- [库内完整文件](files/master/mcqp_build.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/research/terrain_adaptive_allocator/claude_v1/src/mcqp_build.m#L1-L58)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 research/terrain\_adaptive\_allocator/claude\_v1/src/mcqp\_build.m
- SHA256 2854f076176124c959ed8e6b03207daa9b92f576a157ad94e09b052aefe5767e
- 业务日期 2026-11-03
- 证据状态 工程候选
- 结论 MCQP 原型 QP：目标、G 映射、箱约束、TV 速率、非负、功率、2D 切片（源自 Draft PR #25 原型，被候选调用）
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–58

## master/mcqp\_host\_qp.m

- [库内完整文件](files/master/mcqp_host_qp.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/mcqp_host_qp.m#L1-L88)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/mcqp\_host\_qp.m
- SHA256 e584bd60846f1bd10574d386510e4c6c0498068fef4e3688c062db31cc8fb9f5
- 业务日期 2026-11-18
- 证据状态 工程候选
- 结论 NET 坐标宿主 QP；软土 Q=(T−Jα)/r，F\_net=Q−Rc；可选 TMRW 转矩带（默认关）
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–88

## master/mcqp\_params.m

- [库内完整文件](files/master/mcqp_params.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/research/terrain_adaptive_allocator/claude_v1/src/mcqp_params.m#L1-L69)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 research/terrain\_adaptive\_allocator/claude\_v1/src/mcqp\_params.m
- SHA256 a1992189deb534b7576a50e3376bb1e6718d898efe16185738a4f5e7d0296c0c
- 业务日期 2026-11-03
- 证据状态 工程候选
- 结论 原型参数：Fn/Mn/Tn=1000/200/100、wF/wM/wU/wD=1/1/0.05/0.02、switch\_cost 0.05/hyst 0.02、release 4000 N/s；旧车辆字段 1921 kg/1.636 m
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、07、11
- 相关源行 1–69

## master/mcqp\_r2\_solve.m

- [库内完整文件](files/master/mcqp_r2_solve.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_a41/minimal_improvement/r2/mcqp_r2_solve.m#L1-L33)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_a41/minimal\_improvement/r2/mcqp\_r2\_solve.m
- SHA256 26c0a28b141dddffc75494eadd557bfcbd146275fcb3751ca24d13f37f2ed2a1
- 业务日期 2026-11-04
- 证据状态 工程候选
- 结论 mpcActiveSetSolver 求解同一 SPD QP，失败回退 mcqp\_solve；非 MPC 控制器
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–33

## master/mcqp\_tv\_motor\_map.m

- [库内完整文件](files/master/mcqp_tv_motor_map.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_a41/mcqp_tv_motor_map.m#L1-L5)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_a41/mcqp\_tv\_motor\_map.m
- SHA256 53f02061af45aaf22a0726b4007ade8e8f930aa38b05e5e1db71f3b5e2bd3c35
- 业务日期 2026-11-03
- 证据状态 工程候选
- 结论 V1 TV：T\_R=(80/35)T\_m，ΔT=-3.2T\_a
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 01、11
- 相关源行 1–5

## master/mcqp\_weights.m

- [库内完整文件](files/master/mcqp_weights.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/research/terrain_adaptive_allocator/claude_v1/src/mcqp_weights.m#L1-L30)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 research/terrain\_adaptive\_allocator/claude\_v1/src/mcqp\_weights.m
- SHA256 08cf5a316f4a5edf07d03d871e5e1be0d556b9afe595ce41fbb6bf6e125f82e7
- 业务日期 2026-11-03
- 证据状态 工程候选
- 结论 固定/自适应权重律
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–30

## master/mcqp\_wheel\_torque\_caps.m

- [库内完整文件](files/master/mcqp_wheel_torque_caps.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/mcqp_wheel_torque_caps.m#L1-L13)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/mcqp\_wheel\_torque\_caps.m
- SHA256 4fab8a890a3c94739cf99ce4370cf9163e7265b3a2645bbaebc2a2d9f26b21bd
- 业务日期 2026-11-08
- 证据状态 工程候选
- 结论 能力→轮端转矩，仅接受 NET 基
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 06、11
- 相关源行 1–13

## master/p0\_mf\_domain.m

- [库内完整文件](files/master/p0_mf_domain.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/p0_mf_domain.m#L1-L25)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/p0\_mf\_domain.m
- SHA256 a4a0a8ce1ebae5996dfc22ac8bdea151b7327b0ccf366be86a40784df1c5e7e2
- 业务日期 2026-11-05
- 证据状态 工程候选
- 结论 MF 能力切片：同一接触包 Fz/Fy 下的 Fx\_max
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 02、06、11
- 相关源行 1–25

## master/p0\_unified\_step.m.md

- [库内完整文件](files/master/p0_unified_step.m.md)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/p0_unified_step.m)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/p0\_unified\_step.m
- SHA256 cbc4d0a0586c375e7da101294535834f6b6c5d0b4575db66ca4785ea0163482b
- 业务日期 2026-11-30
- 证据状态 工程候选
- 结论 850 m 执行车型 MCQP-C 的学习摘录。
- 适用边界 机器相关行已省略。保留原始行号，学习副本仅用于阅读。
- 对应章节 06、07、11
- 原件 SHA256 6bfb16aa7d30880a4fda8abd16c99566fdbeb97ca9ddbb654d4a499f3dad53c8
- 脱敏处理：省略原始行 61，其余行加原行号。

## master/r14\_issue21\_transition\_step.m

- [库内完整文件](files/master/r14_issue21_transition_step.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/r14_issue21_transition_step.m#L1-L60)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/r14\_issue21\_transition\_step.m
- SHA256 6a3c52bf25599df8ac3ce20520ad82b6260555d0cd561583815416f60f8a3189
- 业务日期 2026-11-06
- 证据状态 工程候选
- 结论 MSS 相位 0 HOLD…7 FAULT；返回 HG 分支；A38 RESTORE 修订
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 07、11
- 相关源行 1–60

## master/r31\_parameters.m.md

- [库内完整文件](files/master/r31_parameters.m.md)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/control/r31_parameters.m)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/control/r31\_parameters.m
- SHA256 1983d1dd420c2f5146373459f8e234c1c3e5275dc2f13b3fa9af77b575c3876b
- 业务日期 2026-11-30
- 证据状态 工程候选
- 结论 850 m 执行车型 MCQP-C 的学习摘录。
- 适用边界 机器相关行已省略。保留原始行号，学习副本仅用于阅读。
- 对应章节 06、07、11
- 原件 SHA256 fc9cf7d77db14edcd5027e0a55b1d9d9583d2acae81685e0cc39a5a910a8fa66
- 脱敏处理：省略原始行 18，其余行加原行号。

## master/target\_vehicle\_suv\_v2\_parameters.m

- [库内完整文件](files/master/target_vehicle_suv_v2_parameters.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/master-thesis-dctvds/blob/9d509a9aeb4413a70df6168d5012a4cee5952e30/integration/mcqp_m1/suv_source/01_parameter_set/target_vehicle_suv_v2_parameters.m#L6-L24)
- 源仓库 yinghanyang44-yyh/master-thesis-dctvds
- 提交 9d509a9aeb4413a70df6168d5012a4cee5952e30
- 源路径 integration/mcqp\_m1/suv\_source/01\_parameter\_set/target\_vehicle\_suv\_v2\_parameters.m
- SHA256 b3f82e074a00ed04595d4323d4e8a723a179a64cd2631fc4b0c94b85aceb8d43
- 业务日期 2026-11-05
- 证据状态 工程候选
- 结论 1919.2 kg、2.950 m、1.575 m、Izz 3572.85、265/75R16 R0 0.402、MF 系数来源 NONE
- 适用边界 850 m 候选的固定实现或可选路径。是否实际启用以第 01、02、06、07 章所列运行证据为准。
- 对应章节 02、11
- 相关源行 6–24

## recovery/receipts/RECOMPUTED\_COMPONENT.json

- [库内完整文件](files/recovery/receipts/RECOMPUTED_COMPONENT.json)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/c944253408d21674f95e2cd38e2f1dd6c26b3fb9/integration/dctg/evidence/S3_a2_rr20_sw1/RECOMPUTED_COMPONENT.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 c944253408d21674f95e2cd38e2f1dd6c26b3fb9
- 源路径 integration/dctg/evidence/S3\_a2\_rr20\_sw1/RECOMPUTED\_COMPONENT.json
- SHA256 e6bc2c835000d5ebebc91b971533c0a7760c9dddaec79a37c847a2fb96bdea20
- 业务日期 2026-12-08
- 证据状态 历史失败
- 结论 固定复算：前缀 1621 帧相同，实际侧坡增量力方向未过门。
- 适用边界 原生组件复算，侧向增量方向未过门，整车积分 0。
- 对应章节 08、09
- 补充出处 [PR #37](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/37)

## recovery/S1/authority\_frame.m

- [库内完整文件](../snapshots/recovery/S1/authority_frame.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/authority\_frame.m
- SHA256 bcf5d15cf8df50a7978d1131d437f50155c3232e474018dc4d08ef3aaea56a74
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/authority\_frame.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 bcf5d15cf8df50a7978d1131d437f50155c3232e474018dc4d08ef3aaea56a74
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/authority\_outputs.m

- [库内完整文件](../snapshots/recovery/S1/authority_outputs.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/authority\_outputs.m
- SHA256 e93a6b299f346cac45f39d3efddc9bf9ced61cda48421418c99f8a54ccb4b9cc
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/authority\_outputs.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 e93a6b299f346cac45f39d3efddc9bf9ced61cda48421418c99f8a54ccb4b9cc
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/authority\_tick.m

- [库内完整文件](../snapshots/recovery/S1/authority_tick.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/authority\_tick.m
- SHA256 ebce0034140ec0ad4d6142492e55220fded73be47cc4bd61e21cb3312c16d702
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 构造执行观测并调用 MATLAB DCTG。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/authority\_tick.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 ebce0034140ec0ad4d6142492e55220fded73be47cc4bd61e21cb3312c16d702
- 副本处理 原字节保留
- 相关源行 150–179
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/d1\_live\_rear\_request.m

- [库内完整文件](../snapshots/recovery/S1/d1_live_rear_request.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_live\_rear\_request.m
- SHA256 899b39117c0c922ac53b28bf317a79391d9ebbab45d94be09e35419f05122a74
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_live\_rear\_request.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 899b39117c0c922ac53b28bf317a79391d9ebbab45d94be09e35419f05122a74
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/d1\_mss\_lifecycle\_sfun.m

- [库内完整文件](../snapshots/recovery/S1/d1_mss_lifecycle_sfun.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_mss\_lifecycle\_sfun.m
- SHA256 9a059a5f0911ec9dc8e03c9be1ce99f4e084a90623d956ca093848064d372859
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_mss\_lifecycle\_sfun.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 9a059a5f0911ec9dc8e03c9be1ce99f4e084a90623d956ca093848064d372859
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/d1\_rear\_source\_request.m

- [库内完整文件](../snapshots/recovery/S1/d1_rear_source_request.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_rear\_source\_request.m
- SHA256 fb8413fb4ca52c315242283f4243b1a78c7d59362dbb105e1bb94120c2857875
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/research/dctvds\_v2\_upgrade/d1\_native\_review\_20261114/code/d1\_rear\_source\_request.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 fb8413fb4ca52c315242283f4243b1a78c7d59362dbb105e1bb94120c2857875
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/d1\_vehicle\_motor\_request.m

- [库内完整文件](../snapshots/recovery/S1/d1_vehicle_motor_request.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/v2d1\_vehicle/d1\_vehicle\_motor\_request.m
- SHA256 594408ec936209cb76c80450252d53b22fbdddcd379bb7a3fe596604d2ae193d
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/v2d1\_vehicle/d1\_vehicle\_motor\_request.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 594408ec936209cb76c80450252d53b22fbdddcd379bb7a3fe596604d2ae193d
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_axle\_order.m

- [库内完整文件](../snapshots/recovery/S1/dctg_axle_order.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_axle\_order.m
- SHA256 29da926dc4b138be563379f7bf5a0b517ad2bac0b277378a12eb2ec985f74a16
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 等总矩对换才形成边际轴序。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_axle\_order.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 29da926dc4b138be563379f7bf5a0b517ad2bac0b277378a12eb2ec985f74a16
- 副本处理 原字节保留
- 相关源行 21–36
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_axle\_split.m

- [库内完整文件](../snapshots/recovery/S1/dctg_axle_split.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_axle\_split.m
- SHA256 830b95c1b8ef31b7f7b2b362dccce443483ab2c067d2270c3440c381c4eaff3d
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_axle\_split.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 830b95c1b8ef31b7f7b2b362dccce443483ab2c067d2270c3440c381c4eaff3d
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_control.m

- [库内完整文件](../snapshots/recovery/S1/dctg_control.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_control.m
- SHA256 ab616193705d883b9d0a6fe12b092791c9debf6e57aa3949ed573c9f82f19008
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 计算开放上界、保载轴间分配及换模冲量。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_control.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 ab616193705d883b9d0a6fe12b092791c9debf6e57aa3949ed573c9f82f19008
- 副本处理 原字节保留
- 相关源行 65–187
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_drive\_envelope.m

- [库内完整文件](../snapshots/recovery/S1/dctg_drive_envelope.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_drive\_envelope.m
- SHA256 9f83cab12221aed817f10274b5279e4c4c7978848ac24a6863c6c3f4893f73f0
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_drive\_envelope.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 9f83cab12221aed817f10274b5279e4c4c7978848ac24a6863c6c3f4893f73f0
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_evidence.m

- [库内完整文件](../snapshots/recovery/S1/dctg_evidence.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_evidence.m
- SHA256 14e28f39fa4db43abc62ed6bd7476ee9afaf6e95b01227dbc17348ab0cb56d25
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_evidence.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 14e28f39fa4db43abc62ed6bd7476ee9afaf6e95b01227dbc17348ab0cb56d25
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_gains.m

- [库内完整文件](../snapshots/recovery/S1/dctg_gains.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_gains.m
- SHA256 b0a43e2b5d45f97e74b24ebf3e766d7571c810ba4345d203aa9c4ecc598bb124
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 按功率方向选择后三模块齿轮增益。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_gains.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 b0a43e2b5d45f97e74b24ebf3e766d7571c810ba4345d203aa9c4ecc598bb124
- 副本处理 原字节保留
- 相关源行 3–15
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_ground.m

- [库内完整文件](../snapshots/recovery/S1/dctg_ground.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_ground.m
- SHA256 114ae03d2583cbc900598a6ba2e776e7ebb74d82ec1bc3918be0ca62029b4145
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_ground.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 114ae03d2583cbc900598a6ba2e776e7ebb74d82ec1bc3918be0ca62029b4145
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_observe.m

- [库内完整文件](../snapshots/recovery/S1/dctg_observe.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_observe.m
- SHA256 87f3a90ec0de4465a6a7296b17cec8c48e047cd2574142bb7d6456725fa72ad0
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_observe.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 87f3a90ec0de4465a6a7296b17cec8c48e047cd2574142bb7d6456725fa72ad0
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_parameters.m

- [库内完整文件](../snapshots/recovery/S1/dctg_parameters.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_parameters.m
- SHA256 a7c088b1abd5c63b2b47cbabd60b49076d7d0207e4d36355a89eb4a318c57ec6
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_parameters.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 a7c088b1abd5c63b2b47cbabd60b49076d7d0207e4d36355a89eb4a318c57ec6
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_tick.m

- [库内完整文件](../snapshots/recovery/S1/dctg_tick.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_tick.m
- SHA256 b5b9a8450bd4985cf33625bf980dca3f1258117e537d9a199d071fad75ec0d6f
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 接管、发布许可、换模在途与回交状态。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_tick.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 b5b9a8450bd4985cf33625bf980dca3f1258117e537d9a199d071fad75ec0d6f
- 副本处理 原字节保留
- 相关源行 20–149
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/dctg\_trade\_data.m

- [库内完整文件](../snapshots/recovery/S1/dctg_trade_data.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/dctg\_trade\_data.m
- SHA256 87cecf11b7478036d4e23d6eb70c89470a11abc152173c504aebe4b8e9148cd7
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/dctg\_trade\_data.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 87cecf11b7478036d4e23d6eb70c89470a11abc152173c504aebe4b8e9148cd7
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/p0\_unified\_controller\_sfun.m

- [库内完整文件](../snapshots/recovery/S1/p0_unified_controller_sfun.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/mcqp\_m1/control/p0\_unified\_controller\_sfun.m
- SHA256 93bdad7cfeb96e4bfca7aea0ff26e2bd603238685653375e22e3d8fcb91d88b2
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 回调读持权、发布帧并分流端口。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/mcqp\_m1/control/p0\_unified\_controller\_sfun.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 93bdad7cfeb96e4bfca7aea0ff26e2bd603238685653375e22e3d8fcb91d88b2
- 副本处理 原字节保留
- 相关源行 150–351
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/tmrw\_host\_step.m

- [库内完整文件](../snapshots/recovery/S1/tmrw_host_step.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/tmrw\_contact/tmrw\_host\_step.m
- SHA256 058c4b4e2ba2b05fcf65d0baa609a06cbbe8347d0496b0d6a11d4bda3ed9e432
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/tmrw\_contact/tmrw\_host\_step.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 058c4b4e2ba2b05fcf65d0baa609a06cbbe8347d0496b0d6a11d4bda3ed9e432
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## recovery/S1/tmrw\_sc2dtyc\_step\_4x1\_candidate.m

- [库内完整文件](../snapshots/recovery/S1/tmrw_sc2dtyc_step_4x1_candidate.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/blob/7427503804de1dd2c297ca262613c3094a0996ea/integration/dctg/evidence/S1_d59a_4x1_cold_replay/originals/INDEX.json)
- 源仓库 yinghanyang44-yyh/offroad-self-recovery-lab
- 提交 7427503804de1dd2c297ca262613c3094a0996ea
- 源路径 integration/tmrw\_contact/tmrw\_sc2dtyc\_step\_4x1\_candidate.m
- SHA256 b2204c2b58fafae625da53596651ab2e731197662d10eb658f02c143dfcfc8e3
- 业务日期 2026-12-07
- 证据状态 已验证（以引用中的适用边界为准）
- 结论 S1 MATLAB 执行链的固定源文件。
- 适用边界 执行车型用于 S1 同冷态重放的 MANUAL/ACTIVE 主链或其配套路径。特定分支是否触发见第 08、09 章。
- 对应章节 08、11
- 执行车型提交 ef8e763d5196d1263b7197f08a91fa4eb28a0c55
- 归档成员 native/executed\_source\_snapshot/integration/tmrw\_contact/tmrw\_sc2dtyc\_step\_4x1\_candidate.m
- 运行模式 S1 同冷态重放，MANUAL/ACTIVE 后 CANCEL\_DRIVER
- 原件 SHA256 b2204c2b58fafae625da53596651ab2e731197662d10eb658f02c143dfcfc8e3
- 副本处理 原字节保留
- 补充出处 [PR #33](https://github.com/yinghanyang44-yyh/offroad-self-recovery-lab/pull/33)

## terrain/alignment\_observe.m

- [库内完整文件](files/terrain/alignment_observe.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_observe.m#L1-L21)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment\_observe.m
- SHA256 d25690c3e616d06b040148462d07d9497412b7f74d9f168a52267f0a6c500ca4
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Matched-tau (0.02 s) torque/speed filter, Q=(Tf-J\*od)/r, 0.03 s filter to Q\_hat (stored in obs.Fx\_f), and explicit obs.net\_force\_observable=false.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、10、11
- 相关源行 1–21
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/alignment\_slip.m

- [库内完整文件](files/terrain/alignment_slip.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment_slip.m#L1-L11)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/OFFROAD2D-CARSIM-PHYSICS-ALIGN-001/alignment\_slip.m
- SHA256 8da52945a1556c5a3be20808ad6ad68d99373926239d9db943eeafcf888c4c88
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Transforms body velocities to wheel frame using front steer gain k\_delta and computes encoder slip kappa\_e and sideslip angle alpha.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、11
- 相关源行 1–11
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/capability\_2d.m

- [库内完整文件](files/terrain/capability_2d.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/9ac5951636a252ec3aaa4e103742117aa565aa9c/tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/capability_2d.m)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 9ac5951636a252ec3aaa4e103742117aa565aa9c
- 源路径 tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/capability\_2d.m
- SHA256 a4e32068351c0a23c63d7ed61061a2bfb4df00f4b8bffbc2b02b036ba63621ae
- 业务日期 2026-11-05
- 证据状态 冻结
- 结论 Defines workzone(sg,g,eta\_min,s\_ref,s\_valid) enforcing marginal efficiency eta\_m\>=0.5, lateral slip compatibility s\_lat, conservative Q\_cons, and permissive Q\_wz\_perm.
- 适用边界 底层或前代冻结来源。当前执行身份以第 11 章的冻结调用与核对为准。
- 对应章节 04、05、11
- 补充出处 [PR #41](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/41)

## terrain/controller/m2\_closed\_sfun.m

- [库内完整文件](files/terrain/controller/m2_closed_sfun.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/m2_closed_sfun.m#L1-L39)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/m2\_closed\_sfun.m
- SHA256 ba9583719a86e300b797daeed1783953ba45a9e1850239833ffc9fbbb127128d
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 2 kHz Simulink Level-2 S-function: 16-channel SI conversion, t\<1s zero-torque settling, 1-tick Dwork output delay, and controller.ndjson logging.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、05、11
- 相关源行 1–39
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/nn\_soft\_gate.m

- [库内完整文件](files/terrain/controller/nn_soft_gate.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/nn_soft_gate.m#L1-L36)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/nn\_soft\_gate.m
- SHA256 1f81955e58dc31a49b488472817cd75a1069307907d0a2cdee632102872b0067
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Admits full 4-wheel proposed soft-cap vector iff post-clamped scalar propulsion availability available(base) == available(proposed) (exact floating-point equality, including axle-min pairing when held).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、10、11
- 相关源行 1–36
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/nn\_sustain.m

- [库内完整文件](files/terrain/controller/nn_sustain.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/nn_sustain.m#L1-L47)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/nn\_sustain.m
- SHA256 d86e393c0b7d2b4012fa3ef3813e41bed576c6f3699f85e9d4207a12026b9e1a
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Scans contiguous supported slip component in \[0, swz\] (0.005 step) with TinyMLP mixture weights to maximize net longitudinal force under |Fy|\>=|FyReq| and guarded 11-point motor torque envelope.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 相关源行 1–47
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/sroc\_allocate.m

- [库内完整文件](files/terrain/controller/sroc_allocate.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/sroc_allocate.m#L1-L277)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/sroc\_allocate.m
- SHA256 9dcff2bf129bb3569fcf7bf26a91325ee2f063fe43ff8f3f7070b9e57f9e1ca8
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 11-point motor envelope, ±2.9776 N\*m rate box, 95% yaw-neutral propulsion floor, yaw corridor + mix release, slack elimination (delta=1 N), two-phase traction\_first equality vs R2 QP, LossQP quadratic/linear injection, and interior-point/active-set/witness/anchor fallback chain.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 05、10、11
- 相关源行 1–277
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/sroc\_budget.m

- [库内完整文件](files/terrain/controller/sroc_budget.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/sroc_budget.m#L1-L225)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/sroc\_budget.m
- SHA256 9a185b3b0a15180ce1c22e2316fee93d62ce657e94f080be5d68f850b56eac7d
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Unifies sroc\_capability, sroc\_family, capability\_2d, dev\_sustain, nn\_state/nn\_sustain, and sroc\_recovery into soft\_q, hard\_q, engaged, and d.nn.proposed.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 相关源行 1–225
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/tb\_s2\_sroc\_control.m

- [库内完整文件](files/terrain/controller/tb_s2_sroc_control.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/tb_s2_sroc_control.m#L244-L322)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/tb\_s2\_sroc\_control.m
- SHA256 132d926d4796f4f6ee8225fb4b224c3024ecefebc0c431cc43902ffecfab64ba
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Orchestrates fallback\_axis, yaw\_effectiveness, sroc\_budget, LossQP packing, nn\_soft\_gate, sroc\_allocate, and gross torque conversion Traw=(Fxc+rc\_v)\*prm.r.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 相关源行 244–322
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller/tb\_s2\_sroc\_step.m

- [库内完整文件](files/terrain/controller/tb_s2_sroc_step.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller/tb_s2_sroc_step.m#L1-L49)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller/tb\_s2\_sroc\_step.m
- SHA256 5fdf3878c3c6b6add1c8f1fa10ffacd0f67cfeb4552bdc39d2d0dc1ac362f95a
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Calls alignment\_observe and alignment\_slip, computes R2 decision window tick=round(t/dt) in \[9000,13000) (simulation \[5.5,7.5) s), and invokes tb\_s2\_sroc\_control.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、05、10、11
- 相关源行 1–49
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller\_paved/nn\_paved\_workpoint.m

- [库内完整文件](files/terrain/controller_paved/nn_paved_workpoint.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller_paved/nn_paved_workpoint.m#L1-L81)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller\_paved/nn\_paved\_workpoint.m
- SHA256 72825a485fd3f60b74c57af66d24aea62924a635e3f0f73c3521baaabea98d3b
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Paved 4D table-tyre interpolant with bounded camber nuisance angles, assigns TinyMLP weights to friction scales 0.5/1.0, and maximizes net force under motor ceiling and lateral demand.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 相关源行 1–81
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/controller\_paved/sroc\_budget.m

- [库内完整文件](files/terrain/controller_paved/sroc_budget.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/controller_paved/sroc_budget.m#L1-L247)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/controller\_paved/sroc\_budget.m
- SHA256 b5a41d78681d74a01c4dd7e60eb649c4aba0d4d3d098ee8cc2f6c482fe14a2cc
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Paved budget variant invoking builtin\_workpoint and nn\_paved\_workpoint when paved\_mode is active, with WheelFix reaction-isolation logic.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 相关源行 1–247
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/dev\_sustain.m

- [库内完整文件](files/terrain/dev_sustain.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/c54e735962c77ddf734eb3286db24c64b71377d5/tests/SC2D-R11-NATIVE-MATRIX-001/candidate/dev_sustain.m)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 c54e735962c77ddf734eb3286db24c64b71377d5
- 源路径 tests/SC2D-R11-NATIVE-MATRIX-001/candidate/dev\_sustain.m
- SHA256 350a8b11f7454023872f8ac5c71d95ed36a0d5a9d8128dae606ac431d8d120bd
- 业务日期 2026-11-24
- 证据状态 冻结
- 结论 Default 4-soil PCHIP bank residual-memory blending and contiguous slip-branch max net-force workpoint search.
- 适用边界 底层或前代冻结来源。当前执行身份以第 11 章的冻结调用与核对为准。
- 对应章节 04、05、11
- 补充出处 [PR #67](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/67)

## terrain/full\_scores.csv

- [库内完整文件](files/terrain/full_scores.csv)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/scores/full_scores.csv#L1-L34)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/scores/full\_scores.csv
- SHA256 a47c572b11bf816f79502aa7b16a4284cd58e33e1ba3cbd05b399a9353197877
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Full-precision 11-scene x 3-controller (33-arm) closed-loop scores matching frozen Table 2 and verify.py --recompute (10/11 yaw wins, 4/11 traction wins, 3 technically qualified joint wins S2/M2/U1, J AB-2 exception).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 05、09
- 相关源行 1–34
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/lossqp/lossqp\_r2\_budget.m

- [库内完整文件](files/terrain/lossqp/lossqp_r2_budget.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/a9e30af88439c8ce22e5e69d566d6e9051135076/tests/SC2D-TYC-LOSSQP/lossqp_r2_budget.m#L1-L24)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 a9e30af88439c8ce22e5e69d566d6e9051135076
- 源路径 tests/SC2D-TYC-LOSSQP/lossqp\_r2\_budget.m
- SHA256 1ea0614cd7792c70b931df4dfcb1e0df34df36035e81864d060b459a6504d27b
- 业务日期 2026-11-25
- 证据状态 冻结
- 结论 LossQP 固定论文实现辅助函数，逐字节吻合 INPUT\_LOCK。
- 适用边界 来源为独立历史提交。对应土壤或共用计算，铺装完整调用仍需三件外部函数。
- 对应章节 05、10、11
- 相关源行 1–24

## terrain/lossqp/lossqp\_r2\_objective.m

- [库内完整文件](files/terrain/lossqp/lossqp_r2_objective.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/a9e30af88439c8ce22e5e69d566d6e9051135076/tests/SC2D-TYC-LOSSQP/lossqp_r2_objective.m#L1-L14)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 a9e30af88439c8ce22e5e69d566d6e9051135076
- 源路径 tests/SC2D-TYC-LOSSQP/lossqp\_r2\_objective.m
- SHA256 4104c285e5a304b58e9c78d7c4e3b9f6f35a75c1d557f60a151b868ea5831806
- 业务日期 2026-11-25
- 证据状态 冻结
- 结论 LossQP 固定论文实现辅助函数，逐字节吻合 INPUT\_LOCK。
- 适用边界 来源为独立历史提交。对应土壤或共用计算，铺装完整调用仍需三件外部函数。
- 对应章节 05、10、11
- 相关源行 1–14

## terrain/lossqp/lossqp\_response.m

- [库内完整文件](files/terrain/lossqp/lossqp_response.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/a9e30af88439c8ce22e5e69d566d6e9051135076/tests/SC2D-TYC-LOSSQP/lossqp_response.m#L1-L37)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 a9e30af88439c8ce22e5e69d566d6e9051135076
- 源路径 tests/SC2D-TYC-LOSSQP/lossqp\_response.m
- SHA256 f2e1b231a8b8248f0a6cf00772cf484e1b1dbbf4e440c53b433c0f34198444c9
- 业务日期 2026-11-25
- 证据状态 冻结
- 结论 LossQP 固定论文实现辅助函数，逐字节吻合 INPUT\_LOCK。
- 适用边界 来源为独立历史提交。对应土壤或共用计算，铺装完整调用仍需三件外部函数。
- 对应章节 05、10、11
- 相关源行 1–37

## terrain/lossqp/lossqp\_setup.m

- [库内完整文件](files/terrain/lossqp/lossqp_setup.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/a9e30af88439c8ce22e5e69d566d6e9051135076/tests/SC2D-TYC-LOSSQP/lossqp_setup.m#L1-L19)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 a9e30af88439c8ce22e5e69d566d6e9051135076
- 源路径 tests/SC2D-TYC-LOSSQP/lossqp\_setup.m
- SHA256 7e819da48ed5900d01c068db3b58b1995b5aea52cd1ce4db45c8c93976a5651d
- 业务日期 2026-11-25
- 证据状态 冻结
- 结论 LossQP 固定论文实现辅助函数，逐字节吻合 INPUT\_LOCK。
- 适用边界 来源为独立历史提交。对应土壤或共用计算，铺装完整调用仍需三件外部函数。
- 对应章节 05、10、11
- 相关源行 1–19

## terrain/lossqp/lossqp\_terms.m

- [库内完整文件](files/terrain/lossqp/lossqp_terms.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/a9e30af88439c8ce22e5e69d566d6e9051135076/tests/SC2D-TYC-LOSSQP/lossqp_terms.m#L1-L35)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 a9e30af88439c8ce22e5e69d566d6e9051135076
- 源路径 tests/SC2D-TYC-LOSSQP/lossqp\_terms.m
- SHA256 5989344c90437527d753fb64a6beea08603810325b84041acb220ac5f0de4f8a
- 业务日期 2026-11-25
- 证据状态 冻结
- 结论 LossQP 固定论文实现辅助函数，逐字节吻合 INPUT\_LOCK。
- 适用边界 来源为独立历史提交。对应土壤或共用计算，铺装完整调用仍需三件外部函数。
- 对应章节 05、10、11
- 相关源行 1–35

## terrain/nn\_predict.m

- [库内完整文件](files/terrain/nn_predict.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/nn_predict.m#L1-L13)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/nn\_predict.m
- SHA256 301846079a525b6e1395eae806319e5c96bccba262b6ebecb23ab061810f77fc
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Packs 140-D input (40 sample-major state features + 20 candidate residuals + 80 zeros), runs tanh(x\*A1+b1) -\> tanh(h1\*A2+b2) -\> softmax(h2\*A3+b3), and decodes \[Fx,Fy,R\]=w\*basis(end,:,:).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、10、11
- 相关源行 1–13
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/nn\_query.m

- [库内完整文件](files/terrain/nn_query.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/nn_query.m#L1-L38)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/nn\_query.m
- SHA256 ea8dc48e48976ddcde0b2930606bdde7ab2c8f586b999f4e9d4849dfe158e926
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 No-extrapolation trilinear interpolation on S-LIB/P-LIB (returning NaN if any corner is unscanned); for layer=1 converts s-\>s/(1-s), restores Fy sign from alpha, and adds speed rolling correction 0.00003\*3.6\*W\*(v-4\*cos(alpha)).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、04、11
- 相关源行 1–38
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/nn\_setup.m

- [库内完整文件](files/terrain/nn_setup.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/nn_setup.m#L1-L31)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/nn\_setup.m
- SHA256 85551edca41a0320f65eca1ad782b2cd3ae21d56f7aed23810b2ec55f31464d6
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Selects controller/ vs controller\_paved/ by test configuration, handles reference/off/nn/ls modes, loads network.mat layer\_0/layer\_1, and asserts active MATLAB provider paths.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、11
- 相关源行 1–31
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/nn\_state.m

- [库内完整文件](files/terrain/nn_state.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D_MULTI_MATERIAL_20261201/vehicle_preflight/control_first_review/neural_weight_closedloop/nn_state.m#L1-L39)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/SC2D-TINYMLP-FROZEN-20261204/sources/SC2D\_MULTI\_MATERIAL\_20261201/vehicle\_preflight/control\_first\_review/neural\_weight\_closedloop/nn\_state.m
- SHA256 a1836b7180d7906d4c36d4d9382a6a218bd1acdee6c786c68520d77801d61159
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Maintains 10-sample 50 Hz (mod(tick,40)==0, 180 ms span) causal buffer with no gap interpolation; enforces passive brake abs(brake+0.5)\<=1e-9, W\>=300 N, v\>2 m/s (paved \[3,22\] m/s), age\<40 ticks, and contains closed-form simplex LS branch (L27-32).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 03、04、10、11
- 相关源行 1–39
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/sroc\_capability.m

- [库内完整文件](files/terrain/sroc_capability.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_capability.m)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc\_capability.m
- SHA256 b9f7d13e13b7a0a775b45105da6b0b9ffbf7fe53f6547aaac3f84a129e458819
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Two-stage slip filter (s1/s2), bounded-slope set-membership interval \[lo,hi\] with drift inflation and right-censoring, anti-windup c integral, inertia feed-forward ff, and Routh stability comment (k\<k\_p/tau\_m=20).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、05、11
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/sroc\_family.m

- [库内完整文件](files/terrain/sroc_family.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_family.m#L1-L21)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc\_family.m
- SHA256 c865fac8c8f4b45664dd5f70b50328a64c729f547ef9eb6692cc582bc7d5677a
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Maps set-membership reaction interval \[lo,hi\] against calibrated H/S reference curves and linear rolling priors to family interval \[lam\_lo, lam\_hi\], forcing lam\_hi=1 when right-censored.
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 04、11
- 相关源行 1–21
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)

## terrain/sroc\_recovery.m

- [库内完整文件](files/terrain/sroc_recovery.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/9ac5951636a252ec3aaa4e103742117aa565aa9c/tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc_recovery.m)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 9ac5951636a252ec3aaa4e103742117aa565aa9c
- 源路径 tests/OFFROAD2D-CLAUDE-BREAKTHROUGH-001/sroc\_recovery.m
- SHA256 c2973e0d4ee8b3aedeff3eb3497560fbcca2b64c68e2fa419e7ad78c8d23ddd6
- 业务日期 2026-11-05
- 证据状态 冻结
- 结论 R3 hard slip-recovery PI state machine: triggers at s1\>=s\_wz+0.03, conditional withdrawal (k\_contract=10), 0.1 s dwell re-authorization (k\_authorize=2), non-negative drive only (B\>=0).
- 适用边界 底层或前代冻结来源。当前执行身份以第 11 章的冻结调用与核对为准。
- 对应章节 05、10、11
- 补充出处 [PR #41](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/41)

## terrain/yaw\_effectiveness.m

- [库内完整文件](files/terrain/yaw_effectiveness.m)
- [GitHub 固定出处](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/blob/67ea7bc22a5810970c6afb166565faa7cd5b4a3c/tests/OFFROAD2D-CARSIM-FINAL-YAW-CLOSURE-001/yaw_effectiveness.m#L1-L28)
- 源仓库 yinghanyang44-yyh/offroad-2d-capability-lab
- 提交 67ea7bc22a5810970c6afb166565faa7cd5b4a3c
- 源路径 tests/OFFROAD2D-CARSIM-FINAL-YAW-CLOSURE-001/yaw\_effectiveness.m
- SHA256 9d913b87e67d59aa53f557aa0c354da104274db11f348ae11627c867cb53fedd
- 业务日期 2026-12-04
- 证据状态 冻结
- 结论 Filter-aligned online ridge regression of yaw acceleration on front/rear axle torque differences with PE gate; outputs row=\[-g1;g1;-g2;g2\]/2 in (rad/s^2)/(N\*m).
- 适用边界 固定文件按第 11 章的入口与适用边界阅读，保留文件字节。
- 对应章节 05、11
- 相关源行 1–28
- 补充出处 [PR #71](https://github.com/yinghanyang44-yyh/offroad-2d-capability-lab/pull/71)
