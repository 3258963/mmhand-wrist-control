"""兼容原启动命令。新项目入口和参数说明见 wrist_scope.py。"""

from wrist_scope import main

if __name__ == "__main__":
    raise SystemExit(main())
