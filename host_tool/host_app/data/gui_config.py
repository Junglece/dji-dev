"""轻量 GUI 的本地配置；损坏或字段非法时回退安全默认值。"""

import copy
import json
import os

import projects
from host_app.data import paths


# 历史上写错过的默认地址；读到就替换成 DEFAULTS["host"]
LEGACY_HOSTS = ("stm-esp.local",)


DEFAULTS = {
    "project": projects.DEFAULT_PROJECT,
    "transport": "serial",
    "port": "",
    "host": "rm-f407-bridge.local",
    "tcp_port": 3333,
    "bin_path": "",
    "frame_retries": 5,
    "block_bytes": 256,
    "serial_timeout": 3.0,
    "tcp_timeout": 5.0,
    "baud": 921600,
}


def _deep_merge(base, override):
    out = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(out.get(key), dict) and isinstance(value, dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def _validated(data):
    cfg = _deep_merge(DEFAULTS, data if isinstance(data, dict) else {})
    if cfg["project"] not in projects.PROJECT_NAMES + ("generic",):
        cfg["project"] = projects.DEFAULT_PROJECT
    if cfg["transport"] not in ("serial", "tcp", "espnow_usb"):
        cfg["transport"] = DEFAULTS["transport"]
    if not isinstance(cfg["port"], str):
        cfg["port"] = ""
    if not isinstance(cfg["host"], str) or not cfg["host"].strip():
        cfg["host"] = DEFAULTS["host"]
    # 旧配置里存的是错的 mDNS 名（ESP32 实际广播 rm-f407-bridge.local），迁移掉
    if cfg["host"].strip().lower() in LEGACY_HOSTS:
        cfg["host"] = DEFAULTS["host"]
    for key, low, high in (("tcp_port", 1, 65535),
                           ("baud", 300, 3000000),
                           ("frame_retries", 0, 20),
                           ("block_bytes", 4, 512)):
        try:
            value = int(cfg[key])
        except (TypeError, ValueError):
            value = DEFAULTS[key]
        cfg[key] = value if low <= value <= high else DEFAULTS[key]
    if cfg["block_bytes"] & 3:
        cfg["block_bytes"] = DEFAULTS["block_bytes"]
    for key in ("serial_timeout", "tcp_timeout"):
        try:
            value = float(cfg[key])
        except (TypeError, ValueError):
            value = DEFAULTS[key]
        cfg[key] = value if 0.2 <= value <= 30.0 else DEFAULTS[key]
    if not isinstance(cfg["bin_path"], str) or not os.path.isfile(cfg["bin_path"]):
        cfg["bin_path"] = ""
    return cfg


def load_config(path):
    try:
        with open(path, "r", encoding="utf-8") as stream:
            return _validated(json.load(stream))
    except (OSError, ValueError, TypeError):
        return copy.deepcopy(DEFAULTS)


def save_config(config, path):
    data = _validated(config)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    temp_path = path + ".tmp"
    with open(temp_path, "w", encoding="utf-8", newline="\n") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    os.replace(temp_path, path)


def load_workspace(path):
    """公共文件仅记住上次项目；连接和镜像设置从对应项目读取。"""
    selector = load_config(path)
    name = selector["project"]
    cfg = load_config(paths.project_config_path(name))
    cfg["project"] = name
    return cfg


def save_workspace(config, path):
    from host_app.data import paths
    save_config(config, paths.project_config_path(config["project"]))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    temp = path + ".tmp"
    with open(temp, "w", encoding="utf-8") as stream:
        json.dump({"project": config["project"]}, stream, indent=2)
        stream.write("\n")
    os.replace(temp, path)
