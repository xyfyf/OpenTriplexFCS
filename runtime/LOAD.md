# L10 dual-slot parameter loader · L10 双槽参数装载

**Scope.** This C++20 host model stores two parameter records in 128 bytes of caller-owned RAM. It never executes, installs or flashes an image. It contains no bootloader, device driver, network access or physical storage operation. The image ID is a label. CRC-32 detects some accidental corruption and provides **no authentication**. There is no cryptographic verification, trusted counter or protection against deliberate modification.

**范围。** 这是一个 C++20 主机配置加载模拟器。两份参数记录占用调用方提供的 128 字节内存。程序不执行、安装或刷写镜像，没有引导程序、设备驱动、网络访问或物理存储操作。镜像编号只是标签。CRC-32 可检出部分意外破坏，**没有认证能力**。本模块未提供密码学验证、可信计数器或防恶意篡改能力。

[API / 接口](include/load10.h) · [Implementation / 实现](src/load10.cpp) · [Tests / 试验](tests/test_load10.cpp) · [Three-lane restart](../assurance/simulation/Interfaces.md) · [三路重启](../assurance/simulation/Interfaces.zh-CN.md)

## Startup contract · 启动约定

`l10_startup()` creates three fresh RAM stores with factory revision 1 confirmed in slot 0. It calls `l10_review()` with plan 1. For a restart, retain one `L10Store` per lane, complete maintenance with at most one live `L10Boot` per store, then give the three snapshots to `t10_init_from_stores()`. This cold initialization clears the previous hover run, including its counters. An unavailable selection, outstanding trial or revision mismatch leaves the simulator stopped at `T10_BOOT` with no output frame.

`l10_startup()` 每次创建三份独立的空白内存，在各自的 0 槽写入已确认的出厂修订 1，随后调用 `l10_review()` 核对计划 1。模拟重启时，每路保留一份 `L10Store`，维护时每份只允许一个有效的 `L10Boot` 上下文。维护结束后，将三路快照交给 `t10_init_from_stores()`。这次冷启动会清空上一次悬停运行及其计数。任何一路无可用记录、选中待试用记录或与计划修订不符，仿真停在 `T10_BOOT`，不产生输出帧。

`l10_review()` calls `l10_boot()` on private copies. Reading the report never consumes a trial. Each mask uses bits 0–2 for P1–P3. A missing selection has revision 0 and sets only `unavailable`. A trial may also set `mismatch`. A nonzero plan comes from the caller and has no authentication or freshness check. A previously attempted, unconfirmed update can fall back to the old revision and match an explicit plan for that revision.

`l10_review()` 只对副本调用 `l10_boot()`，读取报告不会消耗试用机会。各掩码的第 0 至 2 位依次表示 P1 至 P3。没有可选记录时修订号记为 0，该路只置 `unavailable`。试用状态和修订不符可以同时出现。计划由调用方提供，必须非零，未验证其来源或时效。试用过但未确认时可回退到旧修订，若计划明确要求该旧修订，检查可以通过。

| Parameter / 参数 | Required value / 要求 |
|---|---|
| Image label / 镜像编号 | `0x54363130` |
| Aircraft profile / 机型配置 | 810 |
| Software compatibility ID / 软件兼容编号 | 10 |
| Mass / 质量 | 2400 kg |
| Frame interval / 帧间隔 | 5000 µs |
| Per-propulsor cap / 单台推力上限 | 10000 N |
| Parameter revision / 参数修订号 | Nonzero, factory 1, subsequent staging must increase beyond both valid records. 非零，出厂为 1，后续必须高于两个有效记录的修订号。 |

## Simulated lifecycle · 模拟生命周期

1. **Factory initialization.** Zero both objects and call `l10_factory`. It requires a stopped context and an entirely blank store. It cannot erase populated slots.
2. **Staging.** While stopped, pass a compatible higher revision and a write budget to `l10_stage`. A confirmed fallback must exist. The function refuses to replace a pending trial. Only the inactive slot changes. A zero budget leaves the store untouched. Budgets of 1–63 invalidate the destination marker, write a prefix of the programmed sequence and return false. A budget of 64 writes a complete candidate and commits it last. Other budgets are rejected.
3. **Selection.** `l10_boot` validates both records and requires an unambiguous confirmed fallback. It rejects equal generations or conflicting revision order. The newest pending revision may run once. A trial marker is set before exposing that revision. Further startup, staging and factory writes are refused while the context runs.
4. **Acceptance or rollback.** Only `l10_accept` may confirm a running trial after the caller has evaluated it. This operation changes only the acceptance marker and volatile trial flag. A simulated restart clears the volatile context and retains the store. An attempted but unconfirmed candidate is skipped on restart. A confirmed update becomes the next default. If neither slot supplies a valid confirmed record, startup fails. Never reuse an old selection after a failed call.

1. **出厂初始化。** 两个对象先清零，再调用 `l10_factory`。要求处于停止态且存储区全空，不能擦除已写入的槽。
2. **暂存。** 停止态下向 `l10_stage` 提供兼容的新修订版和写入预算。必须存在已确认的后备记录，且不能覆盖待试运行记录。只修改非活动槽。预算 0 保持存储区不变，1–63 先使目标提交标记失效，再写入部分记录并返回 false。预算 64 完整写入，最后写提交标记。超出范围则拒绝。
3. **选择。** `l10_boot` 校核两份记录，要求有明确的已确认后备。代次相同、修订次序冲突均拒绝。较新的待试运行修订版只能尝试一次，在交付给调用方前先写试运行标记。运行中禁止再次启动、暂存更新和出厂写入。
4. **确认或回滚。** 调用方完成试运行评估后，用 `l10_accept` 确认。此操作仅更新确认标记和易失试运行标志。模拟重启时仅清空易失上下文，保留双槽内容。重启跳过已尝试但未确认的记录，已确认更新成为默认记录。两槽均无有效已确认记录则启动失败。失败后不得沿用旧选择。

## Serialized format · 序列化格式

All words are little-endian unsigned 32-bit values. Persistent records contain no native pointers, structure padding or Boolean object representations. Each slot is exactly 64 bytes.

每槽固定 64 字节，以小端 32 位无符号整数逐字段编码。持久记录不包含本机指针、结构体填充或布尔对象表示。

| Byte offset / 字节偏移 | Field / 字段 |
|---|---|
| 0, 4, 8 | ASCII `L10C`, schema 1, generation / 魔数、格式版本、代次 |
| 12, 16, 20 | Image label, profile, software ID / 镜像、机型、软件编号 |
| 24, 28, 32 | Mass, interval, per-propulsor cap / 质量、周期、单台上限 |
| 36, 40 | Revision, bitwise complement of generation / 修订号、代次逐位取反 |
| 44 | CRC-32/ISO-HDLC over bytes 0–43 / 对前 44 字节计算 CRC |
| 48 | Commit marker `0x456e4431` / 提交标记 |
| 52, 56 | Trial `0x54525931` and acceptance `0x4f4b2131`, initially zero for a candidate / 试运行及确认标记，候选初值均为零 |
| 60 | Bitwise complement of CRC / CRC 逐位取反 |

The programming order is 0–47, 52–63, 48–51. The three mutable marker words lie outside the payload CRC and are checked against explicit allowed states. Neither a CRC nor redundant words make these bytes tamper-resistant. A valid factory record has CRC `0x682d0c9b`.

写入顺序为 0–47、52–63、48–51。三个标记字位于载荷 CRC 范围外，按允许的状态组合逐项检查。CRC 和冗余字均不具备防篡改能力。出厂有效记录的 CRC 为 `0x682d0c9b`。

## Reproduction and limits · 复现与边界

From the repository root, use a C++20 compiler or replace `c++` with `zig c++` on Windows and run the .exe. 从仓库根目录使用 C++20 编译器，Windows 可将 `c++` 换为 `zig c++` 并运行生成的 .exe。

```sh
c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Werror -Wconversion -I runtime/include runtime/src/load10.cpp runtime/tests/test_load10.cpp -o test_load10
./test_load10
```

The host tests cover 128 incomplete programming budgets across two slot directions, 12 partial trial or confirmation markers and 512 individual bit flips in a confirmed record. They also check compatibility rejection, blank initialization, update inhibition while running, duplicate generations, trial rollback, successful acceptance and loss of both records.

主机试验覆盖两个写入方向共 128 个不完整写入预算、12 个部分试运行或确认标记、已确认记录内 512 个单比特翻转。另检查不兼容拒绝、空白初始化、运行期更新禁止、重复代次、试运行回滚、确认成功和双槽同时损坏。

The model assumes serialized calls, one trusted volatile context, valid RAM and a completed invalidation before partial programming. It has no actual power-cut, wear, flash erase, cache ordering, multiwriter or brownout evidence. The application must supply its own acceptance criteria. This model alone cannot establish airworthiness, safe software loading or protection against a malicious downgrade.

模型假设串行调用、唯一且可信的易失上下文、正常内存，以及部分写入前提交标记已失效。没有实际断电、磨损、闪存擦除、缓存顺序、多写入方或欠压证据。试运行确认准则由上层定义。本模型无法单独证明适航性、软件装载安全性或抗恶意降级能力。
