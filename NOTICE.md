# Licensing and provenance / 许可与来源

OpenTriplexFCS is free software. You may redistribute it and modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version. See [LICENSE](LICENSE). SPDX identifier `GPL-3.0-or-later`. This notice applies to the project's original source, examples and documentation. The software is distributed without warranty, including any implied warranty of merchantability or fitness for a particular purpose.

本项目原创代码、示例与文档采用 GNU 通用公共许可证第 3 版或由接收者选择的任何后续版本。分发时须遵守许可证。软件不提供担保，许可也不构成设备合格、适航或装机批准。

- The project follows the licensing choice documented by [ArduPilot](https://github.com/ArduPilot/ardupilot#license). This is an independent project with no upstream affiliation. The primary control law and host interface implementations here are project-specific.
- The offline CMake host targets rely on a C++20 compiler and the platform C and math libraries. CMake, Ninja, Zig and Clang are separate build tools. No third-party toolchain, OS kernel, SDK or BSP is shipped.
- [Historical regression dependencies](engineering/requirements.txt) are installed separately. Consult the upstream [NumPy](https://github.com/numpy/numpy), [SciPy](https://github.com/scipy/scipy), [Unicorn](https://github.com/unicorn-engine/unicorn) and [pyelftools](https://github.com/eliben/pyelftools) licenses before packaging dependencies or binaries.
- The APEX host model is a test double. Vendor bindings, partition schedules and certification artifacts must be provided and reviewed separately. No proprietary SDK material is included.
- Device identifiers and public protocol references identify the interfaces studied. The BMP280 compensation path cites Bosch BST-BMP280-DS001, Appendix 8.1. Aircraft names, standards and authority publications identify reference material. Their trademarks, documents and any third-party rights remain with their owners.

第三方工具、芯片资料、商业操作系统、标准与监管文件分别受原有权利条款约束。商业分发、链接专有组件和再分发二进制文件前，应按具体组合审查源码义务及相容性。

## v0.11 integration and arithmetic / v0.11 接入与计算

VxWorks 653 and INTEGRITY-178 identify candidate products from Wind River and Green Hills Software. The project contains independent, synthetic test fixtures. It includes no proprietary RTOS, licensed SDK or BSP. Product names and public aircraft references imply no affiliation or endorsement. ARINC documents remain subject to their publishers' terms.

The optional numerical and processor checks use locally installed NumPy, SciPy, HiGHS through SciPy, mpmath, Unicorn and pyelftools under their respective licenses. Their code is not bundled. The bounded arithmetic in `runtime/src/replay_math11.h` uses elementary identities and power series for a host comparison.

两套候选产品名称仅用于区分接入研究。本项目不含专有内核、SDK、BSP 或出版标准原文。机型与产品名称不表示授权、隶属或背书。数值复核和指令仿真依赖单独安装并保留原许可。发布任何专有组合前须核实双方的分发与源码义务。
