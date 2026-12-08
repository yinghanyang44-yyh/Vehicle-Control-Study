# 7 个外部 MATLAB Helper 可得性与 SHA-256 补核报告（`EXTERNAL_HELPERS_AUDIT.md`）

> **补核日期**：2026-12-08 · **核验范围**：只读核查 PR #71 (`67ea7bc22a5810970c6afb166565faa7cd5b4a3c`) 提交树外、但在 `traction_window/INPUT_LOCK.json`、`traction_window_matrix/INPUT_LOCK.json` 及 PR #72 (`2d13334ef2571fd5d8a9643199af91c8ffeaa3ea`) `interface/REPORT.md` & `LOSSQP_ADDENDUM.md` 中锁定的 7 个外部 MATLAB helper（另附检查铺装伴随辅助 `paved_loss_response.m`）。  
> **本地导航**：[证据与冻结总账](TERRAIN_EVIDENCE.md) · [11 代码入口出处](11_CODE_ENTRYPOINTS_MATERIAL.md) · [机器溯源清单](sources.json)

---

## 1. 核验结论摘要（5/7 精确匹配并安全收录，2/7 铺装 R2 版保持真实缺口）

1. **5 个 LossQP helper（`lossqp_terms.m`, `lossqp_r2_objective.m`, `lossqp_r2_budget.m`, `lossqp_response.m`, `lossqp_setup.m`）全部在 GitHub 源仓库中取得 100% 字节相符原件**：
   - **唯一上游固定出处**：`yinghanyang44-yyh/offroad-2d-capability-lab` 提交 `a9e30af88439c8ce22e5e69d566d6e9051135076`（分支 `research/sc2d-tyc-lossqp-r2`，业务日期 `2026-11-25`，作者 `yinghanyang44-yyh`，提交标题 `feat(sc2d): add traction-first LossQP R2 candidate`；`traction_window/INPUT_LOCK.json:3` 亦显式登记 `"original_r2_commit": "a9e30af88439c8ce22e5e69d566d6e9051135076"`；同库 `r3`/`r4` 分支该 5 文件同字节）。
   - **哈希核对**：5 个文件的 SHA-256 与 `traction_window/INPUT_LOCK.json`、`traction_window_matrix/INPUT_LOCK.json` 及 PR #72 `LOSSQP_ADDENDUM.md` §1 **逐字节完全一致**（其中 `lossqp_terms.m`、`lossqp_r2_objective.m`、`lossqp_r2_budget.m` 亦与铺装宿主锁哈希完全相同）。
   - **作者归属与合规性**：均为本人原创 MATLAB 控制算法脚本（合计 6,822 字节），**不含**商业软件/DLL、第三方许可证、密钥、大原始数据或个人绝对路径（`lossqp_setup.m` 仅使用相对路径 `fileparts(mfilename('fullpath'))` 与 `which('capability_2d')`）。
   - **收录动作**：已将 5 份字节一致原件收录于本目录 [helpers/lossqp_r2/](helpers/lossqp_r2/lossqp_terms.m)，供第 10/11 章整合岗直接核对数学公式与调用接口。

2. **2 个铺装 R2 实跑 helper（`builtin_setup.m` 与 `builtin_workpoint.m`，及伴随 `paved_loss_response.m`）在 GitHub 与本机直接关联目录均未取得实跑哈希原件，严格保留为缺口**：
   - `traction_window/INPUT_LOCK.json` 与 `traction_window_matrix/INPUT_LOCK.json` 为 PR #71 铺装实跑锁定的真实哈希为：
     - `builtin_setup.m`（R2 铺装宿主版）：`2ed5d4a2398f4b9b3167db1d46b30071e74f01fd70f56fc34bdef45348bce228`
     - `builtin_workpoint.m`（R2 铺装宿主 `revision02` 版）：`80b98c70139390fc4ee024616df702ea22d5a522ab12e3fc158d50a708f7c6de`
     - 伴随调用的 `paved_loss_response.m`：`a3da3a977a5dda85448e7b38b58f5cc88d2527f48d5b09e13e148be894b5e5f7`
   - **检索结果**：(a) 遍历 `yinghanyang44-yyh/offroad-2d-capability-lab` 全部远端分支/历史均**不存在**上述三个哈希的字节；(b) 只读核对 `INPUT_LOCK.json` 指向的直接工位共享原件精确路径，当前机位该共享目录不存在（未泛扫磁盘）。
   - **严防版本混充（PR #69 前代参考 vs PR #71 R2 实跑版）**：GitHub PR #69（`91e0f278d68b0b19e758c1088918547944ff7c71`，2026-11-28）中仅归档了**早于 LossQP R2 的 WheelFix 前代铺装文件**：
     - `tests/SC2D-FROZEN-20261128/item12-paved-wheelfix/builtin_setup.m`（1,409 字节，SHA-256 `77478f0cf9b5c6c03dbe52bcafc2da02b2e3bd4a2c647c5de2550d8d1713a67a`，不含 R2 `yaw_weight=0.75`/`force_scale_N=1000` 写入，**不等于**实跑版 `2ed5d4a2...`）；
     - `tests/SC2D-FROZEN-20261128/item12-paved-wheelfix/trace_only/builtin_workpoint_reference.m`（3,017 字节，SHA-256 `42b48b5c254a2e281ca16fc29176ca4ad5895141fbc20b194dc9bf0903f71cae`，仅两返回值 `[r, memory]`，无第 3 返回值 `loss` 与 `paved_loss_response` 调用，**不等于**实跑版 `80b98c70...` 及 PR #69 生产版 `14670cd3...`）。
   - **处理原则**：本分支**不将 PR #69 前代脚本冒充为 PR #71 实跑文件收录**，保留 `2ed5d4a2...`、`80b98c70...`、`a3da3a97...` 为明确未归档缺口并立即停止外扩查找。

3. **独立运行边界声明（不得夸大）**：
   - 收录 5 份 LossQP 精确源码仅补齐了 **LossQP 功率展开、R2 车体推进增益、R2 预算信用及响应割线的公式与逻辑原件证据**；
   - **不代表**仅凭本分支或 PR #71 提交树即可一键独立重跑 MATLAB 闭环或铺装影子回放（铺装链缺失 `2ed5d4a2...`/`80b98c70...`/`a3da3a97...` 及 `capability.mat`；土壤链离线重放亦还依赖跨分支装配的 `setup_m2_closed.m`/`sroc_setup.m`/`closure_setup.m`/`alignment_setup.m`、`dev_bank.m`/`dev_query.m` 与脱敏路径胶水）。离线数值复算仍以 PR #71 `verify.py --recompute` 为唯一已证独立入口。

---

## 2. 逐文件核查明细表

| # | 文件名 | `INPUT_LOCK.json` 实跑锁定 SHA-256 | 核验状态 | 源仓库固定出处（40 位 SHA + 路径） | 字节数 | 本分支交付位置 |
|---|---|---|---|---|---:|---|
| 1 | `lossqp_terms.m` | `5989344c90437527d753fb64a6beea08603810325b84041acb220ac5f0de4f8a` | **已核实·字节完全相符·已收录** | `a9e30af88439c8ce22e5e69d566d6e9051135076` · `tests/SC2D-TYC-LOSSQP/lossqp_terms.m` | 2,139 | [helpers/lossqp_r2/lossqp_terms.m](helpers/lossqp_r2/lossqp_terms.m) |
| 2 | `lossqp_r2_objective.m` | `4104c285e5a304b58e9c78d7c4e3b9f6f35a75c1d557f60a151b868ea5831806` | **已核实·字节完全相符·已收录** | `a9e30af88439c8ce22e5e69d566d6e9051135076` · `tests/SC2D-TYC-LOSSQP/lossqp_r2_objective.m` | 708 | [helpers/lossqp_r2/lossqp_r2_objective.m](helpers/lossqp_r2/lossqp_r2_objective.m) |
| 3 | `lossqp_r2_budget.m` | `1ea0614cd7792c70b931df4dfcb1e0df34df36035e81864d060b459a6504d27b` | **已核实·字节完全相符·已收录** | `a9e30af88439c8ce22e5e69d566d6e9051135076` · `tests/SC2D-TYC-LOSSQP/lossqp_r2_budget.m` | 1,068 | [helpers/lossqp_r2/lossqp_r2_budget.m](helpers/lossqp_r2/lossqp_r2_budget.m) |
| 4 | `lossqp_response.m` | `f2e1b231a8b8248f0a6cf00772cf484e1b1dbbf4e440c53b433c0f34198444c9` | **已核实·字节完全相符·已收录** | `a9e30af88439c8ce22e5e69d566d6e9051135076` · `tests/SC2D-TYC-LOSSQP/lossqp_response.m` | 1,974 | [helpers/lossqp_r2/lossqp_response.m](helpers/lossqp_r2/lossqp_response.m) |
| 5 | `lossqp_setup.m` | `7e819da48ed5900d01c068db3b58b1995b5aea52cd1ce4db45c8c93976a5651d` | **已核实·字节完全相符·已收录** | `a9e30af88439c8ce22e5e69d566d6e9051135076` · `tests/SC2D-TYC-LOSSQP/lossqp_setup.m` | 933 | [helpers/lossqp_r2/lossqp_setup.m](helpers/lossqp_r2/lossqp_setup.m) |
| 6 | `builtin_setup.m` | `2ed5d4a2398f4b9b3167db1d46b30071e74f01fd70f56fc34bdef45348bce228` | **实跑版缺失（留缺）**；GitHub 仅存前代 PR #69 版 `77478f0c...` | 实跑版未入 GitHub 且本机直接关联目录不存在；前代参考见 `91e0f278...` · `tests/SC2D-FROZEN-20261128/item12-paved-wheelfix/builtin_setup.m` | —（前代 1,409） | 不收录（留缺，不冒充） |
| 7 | `builtin_workpoint.m` | `80b98c70139390fc4ee024616df702ea22d5a522ab12e3fc158d50a708f7c6de` | **实跑版缺失（留缺）**；GitHub 仅存前代 PR #69 两输出参考 `42b48b5c...` | 实跑版未入 GitHub 且本机直接关联目录不存在；前代参考见 `91e0f278...` · `tests/SC2D-FROZEN-20261128/item12-paved-wheelfix/trace_only/builtin_workpoint_reference.m` | —（前代 3,017） | 不收录（留缺，不冒充） |
| 7b（伴随） | `paved_loss_response.m` | `a3da3a977a5dda85448e7b38b58f5cc88d2527f48d5b09e13e148be894b5e5f7` | **实跑版缺失（留缺）** | 未入 GitHub 且本机直接关联目录不存在（由 `nn_paved_workpoint.m:186` 与铺装 `builtin_workpoint.m` 调用） | — | 不收录（留缺） |
