"""腕部上位机入口。

实际窗口实现仍位于 :mod:`mmhand_scope`。这个文件提供一个语义明确的入口，
方便在腕部专用分支中启动程序，也避免把全手项目名称带入新的脚本。
"""

from mmhand_scope import main


if __name__ == "__main__":
    raise SystemExit(main())
