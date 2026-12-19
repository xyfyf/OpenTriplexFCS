# Contributing to OpenTriplexFCS / 参与共建

English and Chinese issues and pull requests are welcome. Use one language if that makes the report clearer. A reproducible failure is a useful contribution. No aircraft, board or commercial operating system is needed to start.

欢迎用中文或英文提交问题、代码、文档和反例。首次贡献可以只使用一种语言。先用合成输入复现问题，保留失败记录。无需飞机、实板或商业操作系统。

## Flight software first / 先从飞控源码入手

Use the [two C++20 entry points](docs/Flight-Control.md) to submit a fixed-input regression with a flight control change. Keep units in field names, preserve the public C calling convention where present and state the rejection behavior. The [format file](.clang-format) applies to new flight code. Review the resulting diff before formatting older code.

可从[两个 C++20 入口](docs/Flight-Control.zh-CN.md)开始，为飞控改动补一条固定输入的回归用例。字段名应标明单位，已有 C 接口应保留调用约定，并说明拒绝时如何处理状态。新飞控代码遵循[格式配置](.clang-format)。调整旧文件的格式时请复查差异。

```sh
cmake -S . -B ../triplex-flight -G Ninja -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build ../triplex-flight --parallel 4
ctest --test-dir ../triplex-flight -L controller --output-on-failure
```

Pushes to main compile the software and run fixed-input, API and record checks. Pull requests and manual runs also run the larger hardware and simulation jobs. A manual run includes the extended campaigns. A green push alone does not establish any dynamic performance result.

主分支推送会编译代码并执行固定输入、接口和记录检查。拉取请求和手动运行还会进入硬件与仿真任务。手动运行另含扩展工况。常规推送通过不代表已验证飞机的动态表现。

## Good first changes / 从哪里开始

- **Simulation / 仿真** — Add a [public scenario](simulation/README.md) with a fault timeline and frame-level checkpoints. / 增加[公共场景](simulation/README.zh-CN.md)，说明故障发生帧、预期和检查点。
- **Local decisions / 局部表决** — Start from [station-split](simulation/distributed/cases/station-split.json). Change just one destination. Distinguish different winners, a different delivered vector and a different moment. / 只改一个接收端，分别检查选源变化、指令向量变化和机体力矩变化。
- **Common causes / 共同原因** — Pair [a shared bias](simulation/distributed/cases/common-bias.json) with a bad or unavailable reference. / 复现三通道共同偏差，再加入参考故障，记录首次漏检或误隔离。
- **Navigation / 导航** — Add a delayed GNSS observation or another corrupted frame in [sensor tests](runtime/tests/test_observe10.cpp). Record timestamps and the expected recovery condition.
- **Voting / 余度** — Extend [integrated tests](runtime/tests/test_triplex10.cpp) with one healthy lane diverging during re-entry. Check which source was selected and why.
- **Safety review / 安全评审** — Pick one [open requirement](runtime/trace.csv) and identify a missing verification method, measurable boundary or independent observation. Preserve status until evidence has been independently reviewed.
- **Bilingual docs / 双语资料** — Compare the two homepages, improve a technical translation or verify a public source. Include revision, date and applicable jurisdiction.

## v0.12 review tasks / v0.12 协作入口

- Reproduce [lane re-entry](docs/v012/Guide.md) and test a second fault during the 20-frame check. / 按[逐帧指南](docs/v012/Guide.zh-CN.md)复现重入，检查连续 20 帧复核期间再次发生故障的情形。
- Audit a [queue schedule](hardware/analysis/delivery.csv) against the receiver masks and [timing assumptions](hardware/README.md). / 核对各接收端的掩码与[传输时序假设](hardware/README.zh-CN.md)。
- Review the [lab drawings](hardware/kicad) with independent datasheet references. / 用独立核对的器件手册复审台架图纸。

## Continuing review / 持续评审

- Compare [two time bases](tools/windows11.py) and contribute an independently derived rejection case. / 为双时钟检查增加一组独立推导的边界用例。
- Extend [tilt trials](tools/tilt11.py) with a reproducible command and observed failure. Include a counterexample and its closest passing neighbor. / 用可复现命令提交倾转异常及其相邻通过条件。
- Review a row in the [evidence table](docs/v011/trace.csv). Keep measured outages separate from dependency projections. / 核查一条追溯，区分逻辑失联注入与共因推断。
- Follow the [new study guide](docs/v011/Reproduce.md) or [中文指南](docs/v011/Reproduce.zh-CN.md). Report the arithmetic option, compiler and exact case ID. / 请说明数学库配置、编译器及场景编号。

## Development loop / 开发流程

1. Fork the project, create a topic branch and follow [the build guide](runtime/CMAKE.md). Keep all generated files outside the checkout. / 建立主题分支，使用仓库外构建目录。
2. Reproduce the baseline. Add a failing test before fixing a defect. Keep unrelated formatting changes separate. / 先复现原问题，再添加回归测试和实现。
3. Run CTest, [the CLI scenarios](tools/scenarios.py), [API linkage](tools/check_api.py) and the checks below. Include the platform, compiler, exact commands, expected behavior and actual output. / 提交编译器、系统、命令、期望和实际结果。
4. Open a pull request against `main`. Identify affected requirements, units, frames, timing assumptions and adverse outcomes. Request review from another contributor for changes to selection, failure response or safety assumptions. / 在合并请求中说明需求、单位、坐标系、时序假设和反例。

```sh
python3 -B verify.py
python3 -B assurance/verify.py
python3 -B bench/test_check.py
python3 -B tools/evidence11.py
python3 -B tools/trace11.py
python3 -B tools/view11.py --check
python3 -B tools/check_portability11.py
python3 -B tools/records12.py
python3 -B tools/publication/check.py --staged
```

For a new distributed case, copy a [small input](simulation/distributed/cases/isolated-view.json), change the ID and add a checkpoint on each side of the event. Keep the expected outcome explicit, including `GROUND` or `NUMERIC` if applicable. The short [lab](simulation/README.md) checks the original cases as well. Use a new output directory for each run.

提交分布式场景时，复制[一个短例](simulation/distributed/cases/isolated-view.json)，修改编号并在事件前后都设检查点。保留 `GROUND`、`NUMERIC` 等不利结果。先在[实验室](simulation/README.zh-CN.md)验证基线，每次选择新的输出目录。

```sh
python3 -B simulation/lab.py --out ../ot-contribution
python3 -B simulation/distributed/run.py --build ../ot-contribution/build --case simulation/distributed/cases/isolated-view.json --out ../ot-isolated
python3 -B simulation/distributed/run.py --build ../ot-contribution/build --case simulation/distributed/cases/isolated-view.json --verify ../ot-isolated
```

The [review catalog](assurance/simulation/distributed.csv) covers a specified subset. The generic runner also accepts new cases. Add a case to the catalog only when its hazard link, numerical assumptions and adverse outcomes have been reviewed. Keep both earlier and current observations when a policy changes.

[评审表](assurance/simulation/distributed.csv)只覆盖指定案例。新案例可先通过通用运行器验证，待危险关联、数值假设和反例经复核后再纳入。策略改变时要保留前后两种观测。

For changes to historical baseline code, run [the isolated reproduction helper](tools/reproduce.py) with Zig 0.13.0 and the pinned Python dependencies. Never refresh `EVIDENCE.sha256` just to make a test pass. Preserve earlier versions and explain changes. / 修改历史基线后，用独立副本复算，解释任何散列或结果变化。

## Contribution terms and data / 许可与资料

Submit only material you have the right to contribute under [GPL-3.0-or-later](LICENSE). Identify external sources and their licenses. Use synthetic examples only. Keep proprietary SDKs, customer and supplier data, real flight logs, personal information, pricing, private keys and aircraft configuration records out of issues, commits and CI. Follow [private reporting guidance](SECURITY.md) for security or sensitive safety concerns.

只提交你有权依项目许可贡献的材料。注明外部来源及授权。严禁公开未经许可的机厂或供应商资料、实飞日志、专有 SDK、个人信息、价格、密钥和受控机型数据。

Use the [local preflight](tools/publication/README.md) to check Git objects before pushing. Review author metadata and attachments separately. Submit minimal synthetic inputs and reproduction commands. Keep local HTML reports and full traces out of version control.

推送前用[本地预检](tools/publication/README.zh-CN.md)检查 Git 对象，另行核对署名元数据和附件。公开最小合成输入与复现命令，完整轨迹和本机网页留在仓库外。
