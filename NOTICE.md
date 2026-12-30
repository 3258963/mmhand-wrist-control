# 代码来源与许可范围

本项目由 CAIERGOU 维护。`OPEN_V1` 从 [mmhand-wrist-control 的 c9a8ee1](https://github.com/3258963/mmhand-wrist-control/commit/c9a8ee16c25aaa610e0f3f88fc1a7216a00b692e) 整理而来，独立保存发布记录。项目自有代码、示例、离线实验台、原创图示与说明使用 [MIT 许可](LICENSE)。下列上游文件及第三方材料各自遵循原许可。

## MM-Hand 上游

> MM-Hand — © 2026 The University of Hong Kong and Shenzhen Loop Area Institute (SLAI)
>
> Hardware design files and documentation: CC BY-NC-SA 4.0; software: Apache-2.0.
>
> Source: https://github.com/mm-hand

[上游软件仓库](https://github.com/mm-hand/mmhand-core-software) · [上游许可说明](https://github.com/mm-hand/mmhand-core-software/blob/4af2f56c9189940e0b46bdd7a4edade48a3da23f/LICENSING.md) · [Apache License 2.0 全文](LICENSES/Apache-2.0.txt)

本项目沿用并修改了部分 MM-Hand 上位机软件。下列文件按照 Apache-2.0 分发。对应文件带有来源和修改说明。分发本项目时请同时保留适用的许可、署名及修改说明。

| 文件 | 本项目的改动 |
| --- | --- |
| [协议定义](config/upper_protocol_schema.json)及[生成器](tools/generate_upper_protocol.py) | 调整文件布局和生成路径，加入腕部使用的寄存器查询定义与校验 |
| [C++ 头文件](config/UpperProtocol.generated.h)和 [Python 常量](wrist/hardware/p4/generated_upper_protocol.py) | 从本版协议定义重新生成 |
| [解帧](wrist/hardware/p4/frame_decoder.py)、[编解码](wrist/hardware/p4/protocol.py)、[通信线程](wrist/hardware/p4/transport.py) | 适配腕部反馈、活动域与多圈归零限制、发送队列和线程 |
| [会话日志](wrist/recording/session_log.py) | 适配腕部运行路径和会话管理 |

本分支不含 MM-Hand 的硬件设计文件、原版装配文档、厂商手册或第三方论文全文。使用上游的 CAD、工程图和原文档时，请另查其 [CC BY-NC-SA 4.0 许可](https://creativecommons.org/licenses/by-nc-sa/4.0/)。这里提及的项目名与机构名仅用于说明来源和兼容对象。

## 运行与构建依赖

本源码包通过依赖清单引用外部软件，未捆绑其二进制文件。以下链接用于核对项目与第三方许可范围。

| 用途 | 组件 |
| --- | --- |
| 运行环境 | [Python](https://docs.python.org/3/license.html)、[NumPy](https://numpy.org/doc/stable/license.html)、[pySerial](https://github.com/pyserial/pyserial/blob/v3.5/LICENSE.txt) |
| 界面 | [Qt for Python / PySide6 与 shiboken6](https://doc.qt.io/qtforpython-6/licenses.html)、[pyqtgraph](https://github.com/pyqtgraph/pyqtgraph) |
| 测试与构建 | [pytest](https://docs.pytest.org/en/stable/license.html)、[Ruff](https://github.com/astral-sh/ruff)、[PyInstaller](https://pyinstaller.org/en/stable/license.html) |
| 可选绘图与驱动 | [Matplotlib](https://matplotlib.org/stable/project/license.html)、FTDI D2XX（可选系统驱动，受厂商许可约束） |

`tools/build_windows.py` 只构建本机可运行目录。对外分发二进制前，需要根据实际包含的动态库、插件和运行时补齐相应的许可文本和告知材料。
