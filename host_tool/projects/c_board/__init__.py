"""C 板项目模块：支持仓库内host_tool布局和同级独立固件目录。

只放 C 板自己的东西；公共帧、系统会话和 OTA 状态机在 protocol.py / ota_host.py，本模块不复制。
业务号 0x40..0x7F 按项目解释，所以这份声明只在"已选 C 板"时有效。
"""

import os

from .. import check_macro, workspace_dir, read_definition, check_parameters

NAME = "c_board"
LABEL = "C 板（RM C 型 / STM32F407）"

# 主机/OTA 口与速率：与当前 C 板 APP、Bootloader 的 USART1 配置一致。
DEFAULT_BAUD = 921600
HOST_LINK = "USART1（有线 USB-TTL 直连；无线经 ESP32 桥，透传 UART 为 921600）"

FIRMWARE_REPO = workspace_dir()
if not os.path.isfile(os.path.join(FIRMWARE_REPO, "shared", "protocol", "protocol_ids.h")):
    FIRMWARE_REPO = os.path.normpath(os.path.join(FIRMWARE_REPO, "rm_2027_control"))

# 升级文件（GUI 的"选择 .bin"从这里开始找；不存在的路径只当提示，不是运行依赖）
APPS = {
    "APP": os.path.join(FIRMWARE_REPO, "firmware", "generic_omni_infantry_gimbal", "MDK-ARM",
                        "RM_F407_Generic_Omni_Infantry_Gimbal", "RM_F407_Generic_Omni_Infantry_Gimbal.bin"),
    "Bootloader": os.path.join(FIRMWARE_REPO, "firmware", "bootloader", "MDK-ARM",
                               "RM_F407_Bootloader", "RM_F407_Bootloader.bin"),
}

# C板旧快照布局固定为96B；当前变量遥测使用板端目录协议。
SNAPSHOT_0X50_BYTES = 96

# 参数名/范围是本项目固件 shared/protocol/tuning_messages.h 的镜像。
DEFINITION = read_definition(NAME)
PARAM_SLOTS = tuple(p["name"] for p in DEFINITION["parameters"])
PARAM_INFO = {p["name"]: (p["label"], p["minimum"], p["maximum"]) for p in DEFINITION["parameters"]}
PARAM_DEFAULT_MACROS = {p["name"]: p["default_macro"] for p in DEFINITION["parameters"]}
PARAMETERS = tuple(DEFINITION["parameters"])
PARAMETER_SOURCE = DEFINITION["parameter_source"]

# 本工具已知的业务号（真源永远是固件 shared/protocol/*.h；这里只做镜像与对账）
MESSAGES = {
    0x40: "状态快照（payload 84 B）",
    0x41: "RAM 参数读取",
    0x42: "RAM 参数写入",
    0x43: "RAM 参数恢复默认",
    0x44: "IMU 快照 / 资源监视 / 重标定",
    0x45: "姿态快照 / 估计器自检",
    0x48: "板端静态变量目录",
    0x49: "按 ID 读取调试变量",
    0x4A: "按 ID 经所有者修改 RAM 参数",
    0x4B: "选择变量遥测（最高 1kHz，按字节预算校验）",
}

# 本项目固件还没实现的号：写在这里，避免"提案当已实现"。
NOT_IMPLEMENTED = {
    0x47: "已退役的双 CAN 台架命令（ID 保留）",
    0x50: "已退役的电机台架命令（ID 保留）",
    0x51: "已退役的固定电机遥测（当前使用 0x4B）",
}


def contract_checks():
    """本工具的声明 vs C 板固件头文件；读不到仓库时如实返回 SKIP，不假装通过。"""
    ids = "shared/protocol/protocol_ids.h"
    return check_parameters(FIRMWARE_REPO, PARAMETERS) + [
        check_macro(FIRMWARE_REPO, ids, "PROTO_FRAME_MAGIC", 0x5AA5, "帧同步字"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_MOTOR_BENCH_QUERY", 0x50, "台架消息号"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_ACTUATOR_TELEMETRY", 0x51, "遥测消息号"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_CAN_TEST_QUERY", 0x47, "临时双 CAN 测试"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_DEBUG_CATALOG", 0x48, "变量目录号"),
        check_macro(FIRMWARE_REPO, ids, "PROTO_MSG_DEBUG_STREAM", 0x4B, "变量遥测号"),
        check_macro(FIRMWARE_REPO, "shared/protocol/debug_messages.h", "PROTO_DEBUG_DESCRIPTOR_BYTES", 68, "变量目录长度"),
        check_macro(FIRMWARE_REPO, "shared/protocol/debug_messages.h", "PROTO_DEBUG_BYTE_BUDGET", 60000, "变量遥测预算"),
        check_macro(FIRMWARE_REPO, "shared/protocol/motor_messages.h",
                    "PROTO_MOTOR_SNAPSHOT_BYTES", SNAPSHOT_0X50_BYTES, "0x50 快照长度"),
        check_macro(FIRMWARE_REPO, "shared/protocol/telemetry_messages.h",
                    "PROTO_TELEMETRY_REQUEST_BYTES", 8, "0x51 请求长度"),
        check_macro(FIRMWARE_REPO, "shared/protocol/telemetry_messages.h",
                    "PROTO_TELEMETRY_SAMPLE_BYTES", 14, "0xD1 样本长度"),
        check_macro(FIRMWARE_REPO, "shared/protocol/tuning_messages.h",
                    "PROTO_UART_TX_WAIT_MAX_MS", PARAM_INFO["uart_tx_submit_wait_ms"][2],
                    "RAM 参数上限"),
        check_macro(FIRMWARE_REPO, "shared/protocol/tuning_messages.h",
                    "PROTO_UART_TX_WAIT_MIN_MS", PARAM_INFO["uart_tx_submit_wait_ms"][1]),
        check_macro(FIRMWARE_REPO, "shared/protocol/tuning_messages.h",
                    "PROTO_HOST_FRAME_TIMEOUT_MIN_MS", PARAM_INFO["host_frame_timeout_ms"][1]),
        check_macro(FIRMWARE_REPO, "shared/protocol/tuning_messages.h",
                    "PROTO_HOST_FRAME_TIMEOUT_MAX_MS", PARAM_INFO["host_frame_timeout_ms"][2]),
    ]
