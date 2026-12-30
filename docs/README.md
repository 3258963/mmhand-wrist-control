# 阅读路线

| 想解决的问题 | 从这里开始 |
| --- | --- |
| 没接硬件，可以先算什么 | [一分钟算例与启动](../README.md) · [示例源码](../examples/preload_demo.py) |
| 三根绳如何产生两轴力矩 | [V4 绳路、坐标与张力分配](腕部运动学原理.md) |
| 想系统理解手腕控制算法 | [三绳驱动手腕控制原理与算法详解](手腕控制原理与算法详解.md) |
| 哪个模式适合当前任务 | [位置、张力、张紧、力矩、阻抗和混合](腕部控制模式与逻辑.md) |
| 一拍控制经过哪些函数 | [代码导读](代码导读.md) |
| 接入 P4 和张力变送器需要什么 | [接口与工程范围](通信与工程范围.md) · [接线、标定与保护](接线标定与保护.md) |
| 如何复盘记录或使用自有数据 | [实验记录与排查](实验记录与排查.md) |
| 怎样修改和验证代码 | [代码规范](代码规范.md) · [验证与构建](验证记录.md) |
| 哪些文件沿用了上游代码 | [许可与署名](../NOTICE.md) |

新用户可以先跑离线算例，再看张紧与力矩两节，最后沿代码导读追踪一次阻抗闭环。连接设备前请先读保护边界。

## 延伸阅读

- Zhuoheng Li 等，[MM-Hand: A 21-DOF Multi-modal Modular Dexterous Robotic Hand with Remote Actuation](https://arxiv.org/abs/2604.17245)。了解远程腱驱机构和整手传感系统。
- Xinqi Lucas Liu 等，[Ruka-v2: Tendon Driven Open-Source Dexterous Hand with Wrist and Abduction for Robot Learning](https://arxiv.org/abs/2603.26660)。比较不同腕部机构与绳路设计。

两篇论文用于补充结构背景。此处的 V4 模型、参数和软件验证范围以本仓库实现为准。
