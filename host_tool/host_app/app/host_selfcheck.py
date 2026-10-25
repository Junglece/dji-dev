"""源码/窗口版 exe 共用的无界面自检；不连接设备。"""

import sys
import traceback
from host_app.data import paths
import projects
from host_app.core import protocol
from host_app.core import debug_protocol
from host_app.core.serial_transport import list_ports


def run_headless_selfcheck():
    problems = []
    try:
        problems = protocol.selfcheck() + debug_protocol.selfcheck()
        lines = ["FAIL: " + problem for problem in problems] if problems else [
            "PASS: protocol selfcheck（公共帧/CRC/系统会话/OTA 固定向量）"]
        for name, module in projects.registry():
            results = module.contract_checks()
            fails = [text for state, text in results if state == projects.FAIL]
            skips = [text for state, text in results if state == projects.SKIP]
            problems += fails
            lines.append("project %s: %d OK, %d SKIP, %d FAIL" %
                         (name, len(results) - len(fails) - len(skips), len(skips), len(fails)))
            lines += ["  FAIL: " + text for text in fails]
            lines += ["  SKIP: " + text for text in skips]
        lines += ["config: " + paths.config_path(), "ports: " + (", ".join(list_ports()) or "none")]
    except Exception:
        problems = ["selfcheck 抛异常"]
        lines = ["FAIL: selfcheck 抛异常", traceback.format_exc()]
    text = "\n".join(lines)
    try:
        with open(paths.selfcheck_log_path(), "w", encoding="utf-8") as stream:
            stream.write(text + "\n")
    except OSError as exc:
        text += "\n（自检日志写入失败：%s）" % exc
    if sys.stdout is not None:
        try:
            print(text)
        except (OSError, UnicodeError):
            pass
    return 1 if problems else 0
