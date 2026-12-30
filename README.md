# MMHand · 三绳腕部控制

用三根绳控制手腕的横滚和俯仰。J16、J17 测量姿态，M27–M29 驱动三根绳。这个项目提供 V4 绳路模型、六种控制模式、桌面上位机和离线算例。

[下载 v1.0.0](https://github.com/3258963/mmhand-wrist-control/releases/tag/v1.0.0) · [控制原理与算法详解](docs/手腕控制原理与算法详解.md) · [代码导读](docs/代码导读.md) · [六种模式](docs/腕部控制模式与逻辑.md) · [硬件与固件](docs/硬件清单与固件复现.md) · [全部文档](docs/README.md)

## 不接设备，先试一试

[下载离线实验台](https://github.com/3258963/mmhand-wrist-control/releases/download/v1.0.0/MMHand-Wrist-Lab-v1.0.0.html) 后用浏览器打开，或将源码包解压并双击 `docs/lab/index.html`。拖动横滚、俯仰滑杆，点击绳号高亮绳路。切到“力矩”并选择“饱和 2.0”，观察两轴请求如何变成三绳目标。

[![三绳实验台中的力矩分配示例，点击查看操作方法](docs/images/wrist-lab.webp)](docs/离线实验台.md)

[看 36 秒静音演示](https://github.com/3258963/mmhand-wrist-control/releases/download/v1.0.0/MMHand-Wrist-Demo-v1.0.0.mp4) · [算例、限制与单绳仿真曲线](docs/离线实验台.md) · [V4 运动学](docs/腕部运动学原理.md)

页面与视频展示模型计算和控制器单步示例。真实设备尚未完成本版本的台架验收。

## 一分钟复算三绳张力

下面的命令只下载 `OPEN_V1`，跳过旧分支的历史。已有源码时，在源码根目录执行最后一行即可。算例只用 Python 3.12 标准库，无需连接设备。

```bash
git clone --single-branch --branch OPEN_V1 --depth 1 https://github.com/3258963/mmhand-wrist-control.git
cd mmhand-wrist-control
python -m examples.preload_demo
```

模型零位给定 5 N 预紧时，C1、C2、C3 分别分到 **4.762、1.019、1.132 N**。这里的 5 N 是沿零空间单位向量的预紧分量。程序还会算出每条绳的长度、力臂、可行预紧区间和两轴回算力矩。

试试 `python -m examples.preload_demo --roll 10 --pitch 15 --torque 2 0`。在这个纯数学例子里，ROLL 请求为 2 N·m，分配器只能满足约 18%。[查看计算过程](examples/preload_demo.py)

![三根绳从电机经导向点连到掌部，右侧比较张紧和力矩模式的目标张力](docs/images/wrist-model.svg)

## 选择控制目标

| 模式 | 给控制器什么 | 本拍计算什么 |
| --- | --- | --- |
| 位置 | 横滚、俯仰目标角 | 角度误差对应的电机位置增量 |
| 张力 | 每根绳的目标张力 | 各绳收放量 |
| 张紧 | 整体预紧目标 | 当前姿态下零合力矩的三绳目标 |
| 力矩 | 两轴力矩、预紧下限 | 约束内可实现的力矩比例和三绳目标 |
| 阻抗 | 目标角、刚度、阻尼、重力项 | 回正力矩，再做张力分配 |
| 混合 | 一根复位绳的张力、两轴目标角 | 复位绳张力闭环与另两根绳的位置控制 |

六种模式最终都向 P4 下发电机绝对位置。点动、回零、紧绳和松绳另有操作条件，详见[控制逻辑](docs/腕部控制模式与逻辑.md)。

## 离线打开上位机

已验证环境为 Windows x64 和 Python 3.12。在 PowerShell 中执行。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe wrist_scope.py --self-check
.\start_wrist_scope.cmd
```

无参数启动只打开窗口。指定 `--port` 会尝试连接 P4，配合 `--no-auto-connect` 只预选端口。张力变送器在“张力·R”窗口单独选择。初次运行不会加载其他项目的标定。

![未连接设备时的实际界面，右侧为阻抗模式](docs/images/wrist.png)

> **上电前请先支撑腕部，准备独立急停并核对通道、方向、零位、行程与量程。** Go、回到零位和启动闭环都可能尝试使能电机。位置模式缺少三路张力时可告警降级，部分直控动作没有同等的持续张力保护。急停请求撤销输出后，手腕可能下落。本版经过离线测试，尚未完成实机验收。

## 代码和硬件边界

从 [wrist_scope.py](wrist_scope.py) 进入[主窗口](wrist/ui/window.py)，沿[闭环调度](wrist/runtime/loop.py)找到[控制算法](wrist/control/)和[运动输出](wrist/runtime/output.py)。第一次读可以从[一次阻抗控制](docs/代码导读.md)开始。

- 实物控制需要兼容 [P4 协议](docs/通信与工程范围.md)的固件和相应反馈设备。请核对[硬件清单与固件编译](docs/硬件清单与固件复现.md)、[接线与保护](docs/接线标定与保护.md)并记录[台架验收](docs/台架验收记录.md)。本分支不含可烧录的完整固件、CAD 或旧全手工程。
- 数据写到本机 `run_data/`。公开示例只依赖模型，可以[复核张力峰值与停止时序](docs/实验记录与排查.md)或分析自己的数据。
- [离线测试和构建](docs/验证记录.md)包含验证范围、已知限制和复现命令。

## 许可

本项目自有代码使用 [MIT](LICENSE)。沿用和修改的 MM-Hand 软件部分使用 [Apache-2.0](LICENSES/Apache-2.0.txt)，对应文件、上游署名和第三方依赖见 [NOTICE.md](NOTICE.md)。
