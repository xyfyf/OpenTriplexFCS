# 发布前本地预检

[English](README.md) · [贡献条款](../../CONTRIBUTING.md) · [私密报告](../../SECURITY.md)

在仓库根目录使用 Git 和 Python 3.10 以上版本。提交前运行 `--staged`，推送前或在 CI 中运行 `--tree HEAD`。最后一条命令在临时 Git 仓库中使用合成样本自测。

```sh
python3 -B tools/publication/check.py --staged
python3 -B tools/publication/check.py --tree HEAD
python3 -B tools/publication/test_check.py
```

检查器只读本地 Git 对象，不上传数据，不修改文件。暂存模式检查新增、修改或改名条目的**完整暂存内容**，工作区的后续改动不影响结果。已删除条目跳过。`--tree REV` 检查指定版本的整棵树。两种模式都不检查提交说明、作者字段、早期历史和未跟踪文件。

报告仅含条目序号、行号和规则名。第 0 行表示路径或 Git 条目。需要私下定位时，分别用 `git diff --cached --name-only --no-renames --diff-filter=d` 或 `git ls-tree -r --name-only HEAD`，从 1 开始计数。路径清单只在本地查看，切勿放入 CI 或公开报告。退出码 0 表示未命中，1 表示需复核，2 表示检查未完成。

规则覆盖常见个人目录、邮箱、疑似密钥、含凭据的网址、受限文件名及 `trace.csv`、`trace.jsonl`、`receipt.json`、`stderr.txt` 等原始仿真输出。三份封存的合成日志按路径和哈希识别，两份需求登记表按路径和列名前缀识别，仍扫描正文。复核时保留 [GPL 声明与原始署名](../../NOTICE.md)，无需更改贡献者身份。

文件改名后，仍可根据内容识别本地结果。检查范围包括分布式摘要、时序、可观测性和敏感性对照表的表头、分布式 JSONL 首条记录、仿真、ARM 接收端、失站诊断、垂速备份和中断回读回执、静力储备和偏航证书、离线反馈诊断、失站下降与恢复指标表、已渲染的回放、时序、下降、恢复和同步对照页面，以及带专用标记的本地实验索引。普通文件可使用 `summary.csv` 或 `comparison.csv` 这两个名称。请将原始运行产物保存在仓库外。重新排版、截断或嵌入其他文件可能导致漏检。

这是基础筛查。授权、附件、历史版本和元数据需另行复核。支持 UTF-8 及带 BOM 的 UTF-16/32 文本。二进制正文跳过并计数，文件名仍接受检查。子模块和 Git LFS 指针会提示复核。编码、拆分或格式未知的敏感信息可能漏检。通过检查不能保证隐私安全。
