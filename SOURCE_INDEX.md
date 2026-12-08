# 来源登记、更新与验收

[批准清单](approved_sources.json) 是可复制文件的逐项 allowlist。[生成索引](11/generated/SOURCE_INDEX.md) 保存出处与结论边界，[文件导航](11/generated/README.md) 按学习章节组织同一份快照。[章目录状态](study.json) 保存前置章节与审阅状态。固定文件与受控执行副本均需逐项登记。

## 源范围

| 清单代号 | GitHub 仓库 |
| --- | --- |
| `master` | `yinghanyang44-yyh/master-thesis-dctvds` |
| `recovery` | `yinghanyang44-yyh/offroad-self-recovery-lab` |
| `terrain` | `yinghanyang44-yyh/offroad-2d-capability-lab` |

## 批准清单

清单顶层包含 `schema`（当前为整数 1）以及 `pins` 数组。源审计和具备权限的研究审阅完成后，逐项登记下列字段，保留可追溯的审查提交。提交和 SHA256 应从相应的固定源文件核对。

| 字段 | 内容 |
| --- | --- |
| `source` | 上表代号 |
| `commit` | GitHub 源仓库完整的 40 位小写 Git 提交 |
| `path`、`target` | 原始仓库内文件路径及批准的相对目标路径。工具在固定文件目录下按目标路径放置，后缀保持一致 |
| `sha256` | 对原始文件字节计算的 64 位小写 SHA256 |
| `chapters` | 涉及的章节编号数组，可让多个章节共用同一份源码 |
| `status` | `validated`、`engineering_candidate`、`frozen`、`historical_stopped` 或 `historical_failed` |
| `business_date` | YYYY-MM-DD 格式的业务日期 |
| `claim`、`scope` | 单行结论和适用边界，历史停止或失败逐项说明 |
| `lines` | 可选的 1 基起止行号数组，包含首尾行。摘用具体结论、公式或代码时填写相应行号 |
| `pr` | 可选的正整数 PR 编号，补充固定提交出处 |
| `archive` | 受控副本登记。原始仓库、归档提交、原车型路径和 `index`、`member`、`vehicle_commit`、`run_mode`、`original_sha256`、`changes` 一起锁定出处。副本放在 `11/snapshots` 下，更新器验证固定归档成员说明与已收副本哈希。 |
| `excerpt` | GitHub 原件只在内存读回。`original_sha256` 锁定字节，`omit_lines` 明确需屏蔽的原始行。更新器生成带原行号的 Markdown 脱敏摘录。 |

同一内容只保存一次。章节叙述用相对链接引用固定文件。原文件内的相对链接也要在学习树中可解析。需要专门编写或去敏的讲义应由审阅人写入相应章节，引用固定源位置并说明处理方式。保留原字节的固定文件由工具生成。对拟淘汰的做法记录比较证据、具体差异和适用条件。

## 候选检测与更新

1. 运行 `update.cmd --candidate master=refs/heads/BRANCH` 查看明确指定的上游分支。可重复传入候选参数。工具报告候选完整提交，只比较 GitHub 树中的已批准路径及其对象和模式。受控副本照固定归档更新。时间、主分支位置、PR 与 Draft 标记均不参与批准。
2. 复核候选的固定提交、准确文件范围、内容和敏感项，批准后编辑清单。工具以 `gh api` 对三个源仓库进行只读访问，逐级查精确路径，验证常规 Git 对象和批准 SHA256。归档副本也按固定提交复核成员哈希，仅远端读取成员索引，无需下载原始分卷。凭据由 GitHub CLI 管理。
3. 运行 `update.cmd`。生成区在全部校验完成后由成套目录替换，作者维护的章节写在各自目录。再次运行 `update.cmd --check`，确认复读与已有文件逐字节一致。需要联网的行为限于明确的固定源读取和候选查询。更新产生本地明细，提交和推送由操作者完成。
4. 运行 `py -3 -B tools/verify_study.py` 校验骨架和本地文件。各章审阅完成后，把章目录状态设为 `ready`，章首状态改为 `学习状态 **已审阅**`，再用 `py -3 -B tools/verify_study.py --profile import` 验收。导入配置要求 12 章已审阅并至少有一项批准材料。完成推送和分支头核对后，在 Gemini 重新导入验收快照。

更新器先在同卷暂存完整目录，再用目录重命名切换。Windows 上替换现有非空目录需要两次重命名，期间读取者可能短暂看不到生成目录。切换失败会尝试恢复上一份；若进程被强制终止，确认更新进程已退出后运行 `update.cmd --recover`，再运行只读检查。提交前应核对 Git 差异。相同清单与源字节产生相同输出。

本地检查以常规相对 Markdown 链接、图片链接、引用式链接及 Markdown 标题锚点为目标。学习库接收允许格式中的 UTF-8 文本，校验目录逃逸、链接、文件大小与数量、源码去重、禁入项及高置信敏感指纹。人工批准时仍需逐文件检查许可证、商业软件内容、原始数据、环境配置和个人信息。不要将仓库历史、模型二进制或原始仿真归档加入学习库。

## 本候选的审计输入

| 领域 | 新学习私库审计提交 | 正式课程出处 |
| --- | --- | --- |
| 硕士主线 | `46af2824a80050a2d0bd5eeb4a457f8141f37a38` | [主线证据](10/master-evidence.md) |
| 二维轮地 | `aef36cb6e0493f4c0fc504f9cd307a36439ac8f0` | [轮地证据](10/terrain-evidence.md) |
| 脱困 | `ec2e0cf9712875a5bc260075dae05c602703c3d0` | [脱困证据](10/recovery-evidence.md)，[S1 及 SW1 补证](09/README.md) |

[查看工具自检和远端读回记录](tools/README.md)。
