"""GUI 通用字节模式；不注册为固件项目，也不装入任何业务协议。"""

NAME = "generic"
LABEL = "通用串口（原始字节）"
DEFAULT_BAUD = 115200
HOST_LINK = "任意串口设备 / 无线字节桥"
APPS = {"APP": ""}
MESSAGES = {}


def contract_checks():
    return []
