# 工具自检

在学习库根目录执行下列命令。测试用的临时目录放在当前学习库工作树内，并由测试清理。

- `py -3 -B tools/test_study.py` 运行 15 项离线检查。覆盖固定文件读取和重建、空清单、错误哈希、超限、禁入文件与敏感指纹、路径与链接、常规 Git 对象校验、拒绝符号链接、目录回滚与恢复、候选只读查询，受控成员复验、脱敏行复算，以及合成已审阅样例的导入验收。
- `update.cmd --check` 对当前已批准的源文件进行远端复读，并核对本地生成区。受控文件复读固定归档索引并验证副本，直接固定文件复读 GitHub blob。
- `py -3 -B tools/verify_study.py` 验证学习工作树。
- `py -3 -B tools/verify_study.py --profile import` 验证待发布快照的课程、批准材料与导入额度。

2026-12-08 的远端读取实测使用 `yinghanyang44-yyh/master-thesis-dctvds` 的提交 `8599e98df93e46f93d3b011c55c88479a13b1314` 下的 `README.md`。从 Git 树逐级定位并读回常规 blob，2,609 字节的 SHA256 为 `480e772d904f96fdaf9d9006acda234eaedfb8a8c8eec0558f1d45fa157493d3`，与 GitHub Contents API 的独立读回一致。实测仅验证工具取件和哈希校验，源文件未写入学习树。
