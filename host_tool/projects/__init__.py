"""项目业务模块注册表（显式选择 c_board / a_board 之后才加载）。

分层（见 docs/多项目与构建指南.md）：

  公共层：protocol.py（16 字节帧信封 / CRC / 系统会话 0x01,0x02,0x03,0x05 / OTA 0x10..0x13）、
          ota_host.py（会话与 OTA 状态机）、serial_transport.py（串口与 TCP 两种传输）、
          device_finder.py、paths.py、gui_config.py
  项目层：projects/<名字>/ —— 该项目的代码、配置和参数结果独立归属；
          config/project.json 描述固定参数；parameters/exports 保存电脑参数快照。
          模块提供默认串口参数、链路说明、固件仓库位置、
          业务号（0x40..0x7F）含义与固定向量，以及"本工具声明 ↔ 该固件仓库头文件"的对账。

为什么必须显式选项目：业务号按项目解释，同一个 0x51 在 C 板是执行器遥测、在 A 板是
（提案中的）电调；同一个 0x50 的快照长度 C 板 96 B、A 板 80 B。只凭消息号解码会在两块板
之间串味。公共层不认识"哪块板"，它只认帧。

新增项目：复制一个项目目录（声明 NAME/LABEL/DEFAULT_BAUD/HOST_LINK/FIRMWARE_REPO/MESSAGES
与 contract_checks），不要复制 OTA 核心。
"""

import importlib
import json
import os
import re
import sys

from host_app.data import paths

PROJECT_NAMES = ("c_board", "a_board")
DEFAULT_PROJECT = "c_board"

OK = "OK"
FAIL = "FAIL"
SKIP = "SKIP"


def workspace_dir():
    """两个固件仓库所在的工作区目录（本文件在 host_tool/projects/ 下）。

    源码运行：paths.app_dir() = host_tool           -> ..      = 工作区
    打包 exe：paths.app_dir() = exe 自己所在目录    -> ../..   = 工作区（exe 通常在 host_tool\dist）
    打包后不能用 __file__：PyInstaller 会把代码解到临时目录，那样永远读不到固件头文件。
    """
    base = paths.app_dir()
    if getattr(sys, "frozen", False):
        return os.path.normpath(os.path.join(base, "..", ".."))
    return os.path.normpath(os.path.join(base, ".."))


def load(name):
    """按名字加载项目模块；未知名字直接报错，不猜。"""
    if name not in PROJECT_NAMES:
        raise KeyError("未知项目 %r；可用：%s" % (name, ", ".join(PROJECT_NAMES)))
    return importlib.import_module("projects." + name)


def registry():
    return [(name, load(name)) for name in PROJECT_NAMES]


def read_definition(name):
    path = os.path.join(paths.project_dir(name), "config", "project.json")
    with open(path, "r", encoding="utf-8") as stream:
        data = json.load(stream)
    if (data.get("format_version") != 1 or data.get("project") != name or
            data.get("parameter_source") not in ("device_catalog", "legacy_config")):
        raise ValueError("项目定义不匹配或版本不支持：" + path)
    params = data.get("parameters")
    if not isinstance(params, list) or not 1 <= len(params) <= 255:
        raise ValueError("参数表不能为空或超过 255 项")
    names = set()
    for index, entry in enumerate(params):
        if (entry["slot"] != index or entry["name"] in names or entry["type"] != "uint32" or
                not 0 <= entry["minimum"] <= entry["default"] <= entry["maximum"] <= 0xFFFFFFFF):
            raise ValueError("参数槽位、名称、类型或范围非法：" + path)
        names.add(entry["name"])
    return data


def check_parameters(repo, parameters):
    rel = "shared/protocol/tuning_messages.h"
    path, text = _read_header(repo, rel)
    if text is None:
        return [(SKIP, "读不到参数头文件：" + path)]
    results = []
    expected = [(p["id_macro"], p["slot"]) for p in parameters] + [("PROTO_PARAM_COUNT", len(parameters))]
    for symbol, value in expected:
        found = re.search(r"\b" + re.escape(symbol) + r"\s*=\s*(\d+)\b", text)
        results.append((OK if found and int(found.group(1)) == value else FAIL,
                        "%s 参数槽位/数量应为 %d" % (symbol, value)))
    for entry in parameters:
        for key in ("default", "minimum", "maximum"):
            results.append(check_macro(repo, rel, entry[key + "_macro"], entry[key], entry["name"]))
    return results


def _read_header(repo, rel_path):
    path = os.path.join(repo, rel_path)
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as stream:
            return path, stream.read()
    except OSError:
        return path, None


def _macro(text, macro):
    pattern = (r"(?m)^\s*#define\s+" + re.escape(macro)
               + r"\s+(0[xX][0-9A-Fa-f]+|\d+)[uUlL]*\s*(?:/\*.*|//.*)?$")
    found = re.search(pattern, text)
    return None if found is None else int(found.group(1), 0)


def check_macro(repo, rel_path, macro, expected, note=""):
    """固件头文件里的 #define 必须存在且等于本工具声明的值。"""
    path, text = _read_header(repo, rel_path)
    if text is None:
        return (SKIP, "%s：读不到固件头文件 %s（工具与固件仓库不同级）" % (macro, path))
    value = _macro(text, macro)
    if value is None:
        return (FAIL, "%s：%s 里没有 #define %s，而本工具已按它解码" % (macro, rel_path, macro))
    if value != expected:
        return (FAIL, "%s：固件 %s = 0x%X/%d，本工具声明 %d —— 线格式不一致"
                % (macro, rel_path, value, value, expected))
    shown = "%d" % value if macro.endswith("_BYTES") else "0x%X" % value
    return (OK, "%s = %s%s，与 %s 一致" % (macro, shown, ("（" + note + "）") if note else "", rel_path))


def check_macro_absent(repo, rel_path, macro, note=""):
    """本项目的固件里不该出现的消息号：出现了就说明线格式变了，工具必须同步。"""
    path, text = _read_header(repo, rel_path)
    if text is None:
        return (SKIP, "%s：读不到固件头文件 %s（工具与固件仓库不同级）" % (macro, path))
    value = _macro(text, macro)
    if value is not None:
        return (FAIL, "%s：本项目固件 %s 定义了 %s = 0x%X，本工具还没有对应解码%s"
                % (macro, rel_path, macro, value, ("（" + note + "）") if note else ""))
    return (OK, "%s 未定义（%s），与本工具一致" % (macro, note or "这是另一个项目的业务号"))
