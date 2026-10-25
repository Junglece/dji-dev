"""
paths.py — frozen-aware paths.

源码运行 : host_app/data/paths.py 向上三层定位 host_tool 根目录
单文件打包: PyInstaller --onefile    （可写数据必须放在 exe 旁边）

PyInstaller 会把代码解到临时目录（sys._MEIPASS），退出即清空，
因此 app_dir() 解析到"运行中可执行文件所在目录"，配置与日志随程序走。
"""

import os
import sys


def app_dir() -> str:
    """应该拥有可写数据（配置 / 日志）的目录。"""
    if getattr(sys, "frozen", False):
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def config_path() -> str:
    return os.path.join(app_dir(), "state", "gui_config.json")


def project_dir(name: str) -> str:
    if name not in ("a_board", "c_board", "generic"):
        raise ValueError("未知项目：" + str(name))
    return os.path.join(app_dir(), "projects", name)


def project_config_path(name: str) -> str:
    return os.path.join(project_dir(name), "config", "connection.json")


def export_path(name: str, filename: str) -> str:
    if not filename or os.path.basename(filename) != filename or filename in (".", ".."):
        raise ValueError("参数文件名不得包含目录")
    folder = os.path.join(project_dir(name), "parameters", "exports")
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, filename)


def recording_path(name: str, filename: str) -> str:
    if not filename or os.path.basename(filename) != filename or filename in (".", ".."):
        raise ValueError("记录文件名不得包含目录")
    folder = os.path.join(project_dir(name), "recordings")
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, filename)


def log_path() -> str:
    folder = os.path.join(app_dir(), "logs")
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, "ota_log.txt")


def selfcheck_log_path() -> str:
    """--selfcheck 的结果文件（文件名与 .gitignore 里已有的 selfcheck.txt 一致）。

    打包成 --windowed 后可能没有控制台：sys.stdout 为 None 时 print 直接抛异常，
    PyInstaller 窗口版会把未捕获异常弹成对话框。结果落盘之后，
    "自检通过没有"这件事就不再依赖有没有控制台。
    """
    folder = os.path.join(app_dir(), "logs")
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, "selfcheck.txt")
