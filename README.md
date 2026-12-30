# MMHand 腕部控制

这个分支专门整理三绳腕部控制代码和配套资料。当前分支名为 `NEW_1.0`，
来自 GitHub 仓库的 `main` 分支。

## 快速入口

```powershell
python wrist_scope.py --port COM13
```

Windows 用户也可以运行 `start_wrist_scope.cmd`。

## 先读这些文档

- [代码导读](docs/代码导读.md)
- [腕部控制模式与逻辑](docs/腕部控制模式与逻辑.md)
- [腕部项目范围清单](docs/腕部项目范围清单.md)
- [代码规范](docs/代码规范.md)
- [原有文档索引](docs/README.md)

## 当前保留的腕部主链路

- `mmhand_scope.py` 提供实时示波器、直控和闭环控制窗口
- `wrist_control_law.py` 提供角度位置环
- `wrist_force_law.py` 提供张力环公共执行器
- `wrist_tda.py` 提供力矩到三缆张力的分配
- `wrist_impedance.py` 提供阻抗外环
- `wrist_hybrid_control.py` 提供 C1 张力加双轴位置的混合控制
- `wrist_model.py` 和 `models/wrist_r_v4.py` 提供腕部几何模型
- `znsv_app` 提供张力采集链路

## 整理状态

本分支已经加入腕部专用启动入口和导读文档。全手上位机、手指控制、触觉、
Manus 及其固件资料暂时保留在分支中，范围清单会标出它们与腕部的关系。
确认依赖后再做删除或归档，避免误删腕部仍在使用的通信代码。
