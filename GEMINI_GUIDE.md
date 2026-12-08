# Gemini 学习使用指南

先从 [课程目录](README.md) 选一章，在 [来源索引](SOURCE_INDEX.md) 对照固定提交与证据状态。章节中的定义、推导、参数、算例和调用关系应足够在仓库快照内讲解。遇到缺失项，请要求 Gemini 列出需要的路径或证据。

## 导入前

1. 在同一份待导入快照运行 `update.cmd --check` 和 `py -3 -B tools/verify_study.py --profile import`。记录验收分支的 40 位提交，并确认 GitHub 上的分支头与之相同。当前集成分支处于 **HOLD**。
2. 在电脑浏览器登录 Gemini 网页版。官方要求年满 18 岁，并启用 Keep Activity。工作或学校账号还需要符合条件的 Workspace 版本及管理员启用应用访问。[Gemini 官方导入说明](https://support.google.com/gemini/answer/16176929)
3. 在 Gemini 输入框的添加文件菜单进入更多上传，再选择导入代码。粘贴已验收的 GitHub 分支 URL，按页面提示选择导入。私库需要将有读取权限的 GitHub 账号与 Google 账号关联。实际授权和上传由账号持有人操作。[Gemini 官方导入说明](https://support.google.com/gemini/answer/16176929)

官方列出每个聊天最多附加一个库，上限 5,000 个文件和 100 MB。本库验收限额为 4,000 个文件和 80,000,000 字节。Gemini 保留导入时的仓库状态。库更新并复核后，可在新聊天重新导入，并在首条消息记下分支和验收提交。[Gemini 官方导入说明](https://support.google.com/gemini/answer/16176929)

## 建议提问

- 请先在仓库中找到第 04 章的前置知识，再按输入、输出、建模假设和适用边界讲解二维轮地能力估计。
- 请沿第 11 章给出的入口和调用顺序走一遍，逐步列出函数路径、输入输出、状态更新及降级条件，并引用固定文件中的相关行。
- 请为第 09 章的案例写一题复算练习。列出所需变量、单位和可检查的中间量，说明哪些结果来自已验证证据，哪些来自工程候选。
- 请逐项说明证据日期和适用边界。遇到待源审计、冻结、历史停止或历史失败条目，保留原状态并说明仍缺少哪类材料。

Gemini 的 GitHub 导入功能无法读取提交历史、PR 或其他仓库元数据。问答引用以库内的 [固定来源索引](11/generated/SOURCE_INDEX.md) 和各章明示的证据为准。[Gemini 官方导入说明](https://support.google.com/gemini/answer/16176929)
