# 串口调试上位机

以Python源码运行，建议Python 3.10+。安装GUI依赖：`python -m venv .venv-gui`，然后用该环境执行`python -m pip install -r requirements-gui.txt`。运行`.venv-gui/Scripts/python.exe -B qt_gui.py`或Windows双击run_gui.cmd。仅用CLI时安装requirements.txt，执行`python -B cli.py --help`。

C板选择c_board、有线串口和实际COM口，921600 8N1。先连接／探测，再在OTA页选择正确APP BIN；连接恢复后加载板端变量。

C板APP共用同一上位机入口，通过实际变量目录调参。默认路径指向 Generic Omni Infantry Gimbal 的 BIN，请按实际目标选择镜像。通用云台 APP 提供状态查询和单次变量读写。支持变量流的 APP 可以叠加曲线、缩放坐标，并持续采样至显式停止或升级。

“开始CSV记录”将当前流接收到的完整合法样本保存在projects/<项目>/recordings，不受显示历史容量影响。参数导出位于对应项目parameters/exports；连接配置和日志均为本机运行状态，不提交Git。修改RAM不写MCU Flash，需确认后人工写回固件源码。

停止遥测不停止电机；遥控和机构动作由固件业务决定。Bootloader没有变量目录。串口不允许多个进程同时占用。无线界面保留兼容入口，但本源码交付不包含ESP32固件；有线UART即可使用基本功能。

完整首次下载、地址和J-Link/SWD步骤见[根说明](../README.md)，消息格式见[通信说明](../docs/protocol/README.md)。
