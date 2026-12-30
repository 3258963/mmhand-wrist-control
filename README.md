# MMHand 三绳腕部控制

`NEW_1.0` 面向双轴绳驱手腕。J16 测 ROLL，J17 测 PITCH，三根绳 C1、C2、C3 分别由 M27、M28、M29 驱动。上位机读取 P4 反馈和 ZNSV 张力，最后下发电机绝对位置目标。

**[代码导读](docs/代码导读.md) · [六种模式与控制逻辑](docs/腕部控制模式与逻辑.md) · [接线、标定与保护](docs/接线标定与保护.md) · [实验记录](docs/实验记录与排查.md) · [全部文档](docs/README.md)**

![未连接设备的腕部上位机，右侧显示阻抗控制参数](docs/images/wrist.png)

## 先离线打开

- 已有 Windows 免安装包时，完整解压到可写目录，保留 `_internal`，双击 `MMHand-Wrist.exe`。
- 使用源码时，在项目根目录执行下列 PowerShell 命令。验证环境为 Windows x64 和 Python 3.12。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe wrist_scope.py --self-check
.\start_wrist_scope.cmd
```

无参数启动只打开窗口。`--port COM13 --no-auto-connect` 只预选端口，`--port COM13` 会尝试连接 P4，端口名需按现场修改。连接和使能分开操作。旧启动命令 `python mmhand_scope.py` 仍可使用。

> **通电前先核对保护条件。** “启动闭环”和“回到零位”都可能先自动使能。位置模式缺少完整张力时可以告警降级运行。普通停环尝试保持位置，急停请求撤销输出，腕部可能下落。软件自检无法确认接线、方向、承载能力或实际停机效果。

## 选哪一种模式

| 你要控制什么 | 界面模式 | 下发前做什么 |
| --- | --- | --- |
| 两轴角度 | 位置 | 按角度误差与可选绳长补偿求电机增量 |
| 每根绳的张力 | 张力 | 分别比较 C1、C2、C3 的目标和实测值 |
| 整体预紧程度 | 张紧 | 按当前姿态把预紧量 t 分成三路张力 |
| 两轴力矩 | 力矩 | 在张力约束内求可实现的目标比例和预紧量 |
| 偏离目标时的回正效果 | 阻抗 | 用角度误差、实测角速度和重力项求力矩 |
| 一根绳控张力、另两根控角度 | 混合 | 选择复位绳，检查静力可行性，合并三路输出 |

点动、回零、紧绳和松绳是独立操作。扫掠、正弦跟随和自动调参会改变目标或增益，详见[模式说明](docs/腕部控制模式与逻辑.md)。

## 工程边界

[主入口](wrist_scope.py) → [界面](wrist/ui/window.py) → [闭环调度](wrist/runtime/loop.py) → [算法](wrist/control/) → [输出](wrist/runtime/output.py)。运行数据只写入本机的 `run_data/`。本分支保留腕部上位机与通信协议，旧全手程序、手指控制及完整固件可从[整理前版本](https://github.com/3258963/mmhand-wrist-control/tree/231ac8b12702eedb8fd873fbdcfd96750bc5dfb7)找回。

开发者可继续看[范围与迁移](docs/腕部项目范围清单.md)、[代码规范](docs/代码规范.md)和[离线验证与构建](docs/验证记录.md)。
