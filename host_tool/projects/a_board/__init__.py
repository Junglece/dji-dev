"""A 板项目模块（RoboMaster A 型板 / STM32F427IIH6，仓库 ../rm_board_A）。

只放 A 板自己的东西；公共帧、系统会话和 OTA 状态机在 protocol.py / ota_host.py，本模块不复制。
A 板固定 RAM 参数有六项；C 板旧布局只有两项。各自从 config/project.json 加载。
"""

import os

from .. import check_macro, check_macro_absent, workspace_dir, read_definition, check_parameters

NAME = "a_board"
LABEL = "A 板（RM A 型 / STM32F427）"

# 主机/OTA 口是 UART7（PE7=RX / PE8=TX，J42 “USER串口”）。
# APP、Bootloader、上位机和 ESP32 桥的 UART 速率固定为 921600。
DEFAULT_BAUD = 921600
HOST_LINK = "UART7 PE7=RX / PE8=TX（J42 “USER串口”；无线经 ESP32 桥，桥需同为 921600）"

FIRMWARE_REPO = os.path.normpath(os.path.join(workspace_dir(), "board_a"))
if not os.path.isdir(os.path.join(FIRMWARE_REPO, "firmware")):
    FIRMWARE_REPO = os.path.normpath(os.path.join(workspace_dir(), "rm_board_A"))

APPS = {
    "APP": os.path.join(FIRMWARE_REPO, "firmware", "app", "MDK-ARM",
                        "RM_BoardA_App", "RM_BoardA_App.bin"),
    "Bootloader": os.path.join(FIRMWARE_REPO, "firmware", "bootloader", "MDK-ARM",
                               "RM_BoardA_Bootloader", "RM_BoardA_Bootloader.bin"),
}

# 本项目的 0x50 快照长度：A 板 80 B（C 板 96 B）。
SNAPSHOT_0X50_BYTES = 80

DEFINITION = read_definition(NAME)
PARAM_SLOTS = tuple(p["name"] for p in DEFINITION["parameters"])
PARAM_INFO = {p["name"]: (p["label"], p["minimum"], p["maximum"]) for p in DEFINITION["parameters"]}
PARAM_DEFAULT_MACROS = {p["name"]: p["default_macro"] for p in DEFINITION["parameters"]}
PARAMETERS = tuple(DEFINITION["parameters"])
PARAMETER_SOURCE = DEFINITION["parameter_source"]

MESSAGES = {
    0x40: "状态快照（payload 84 B）",
    0x41: "RAM 参数读取",
    0x42: "RAM 参数写入",
    0x43: "RAM 参数恢复默认",
    0x44: "IMU 快照 / 资源监视 / 重标定（MPU6600）",
    0x45: "姿态快照 / 估计器自检",
    0x50: "电机台架（快照 payload %d B）" % SNAPSHOT_0X50_BYTES,
}

# A 板固件里没有、但方案里出现过的号：一是别当已实现，二是固件真加了就得同步本工具。
NOT_IMPLEMENTED = {
    0x51: "八路 PWM 电调（提案：0x51 直设 / 0x52 回读 / 0x53 参数），固件尚未实现",
    0x52: "八路 PWM 电调回读（提案，固件尚未实现）",
    0x53: "八路 PWM 电调参数（提案，固件尚未实现）",
}


def contract_checks():
    """本工具的声明 vs A 板固件头文件；读不到仓库时如实返回 SKIP，不假装通过。"""
    ids = "shared/protocol/protocol_ids.h"
    return check_parameters(FIRMWARE_REPO, PARAMETERS) + [
        check_macro(FIRMWARE_REPO, ids, "PROTO_FRAME_MAGIC", 0x5AA5, "帧同步字"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_MOTOR_BENCH_QUERY", 0x50, "台架消息号"),
        check_macro(FIRMWARE_REPO, "shared/protocol/motor_messages.h",
                    "PROTO_MOTOR_SNAPSHOT_BYTES", SNAPSHOT_0X50_BYTES, "0x50 快照长度"),
        # 0x51 在 C 板是遥测；A 板一旦出现这个宏，就说明 A 的电调号定了，本工具要跟着改。
        check_macro_absent(FIRMWARE_REPO, ids, "PROTO_MSG_ACTUATOR_TELEMETRY",
                           "0x51 在 A 板仍未定/未实现，C 板的遥测号不要漂过来"),
    ]
