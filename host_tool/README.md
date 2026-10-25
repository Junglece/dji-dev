# 串口调试上位机

以Python源码运行，建议Python 3.10+。安装GUI依赖：`python -m venv .venv-gui`，然后用该环境执行`python -m pip install -r requirements-gui.txt`。运行`.venv-gui/Scripts/python.exe -B qt_gui.py`或Windows双击run_gui.cmd。仅用CLI时安装requirements.txt，执行`python -B cli.py --help`。

C板选择c_board、有线串口和实际COM口，921600 8N1。先连接／探测，再在OTA页选择正确APP BIN；连接恢复后加载板端变量。A板选择a_board，备用固件位于../board_a；两种项目独立定义参数和业务协议。

三个C板APP共用同一上位机入口，通过实际变量目录调参。种子、云台、底盘的BIN必须手动选对。曲线叠加显示，刻度处滚轮缩放X／Y，恢复跟随保留手动范围；分隔条调整高度／宽度。采集连续运行直到显式停止或升级。

“开始CSV记录”将当前流接收到的完整合法样本保存在projects/<项目>/recordings，不受显示历史容量影响。参数导出位于对应项目parameters/exports；连接配置和日志均为本机运行状态，不提交Git。修改RAM不写MCU Flash，需确认后人工写回固件源码。

停止遥测不停止电机；遥控和机构动作由固件业务决定。Bootloader没有变量目录。串口不允许多个进程同时占用。无线界面保留兼容入口，但本源码交付不包含ESP32固件；有线UART即可使用基本功能。

完整首次下载、地址和J-Link/SWD步骤见[根说明](../README.md)，消息格式见[通信说明](../docs/protocol/README.md)。
