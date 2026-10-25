"""串口调试工具：共享连接 + 终端 / OTA / 波形。所有控件只在 Qt 主线程更新。"""

import codecs
import json
import os
import queue
import sys
import threading
import time
from PySide6 import QtCore, QtWidgets
from host_app.data import gui_config
from host_app.data import paths
import projects
from host_app.core import protocol
from host_app.core import debug_protocol as debug
from projects import generic
from host_app.core.connection import Connection
from host_app.core.device_finder import locate_bridge
from host_app.app.gui_session import GuiSession
from host_app.core.ota_host import OtaHost, OtaCancelled
from host_app.core.serial_transport import SerialTransport, TcpTransport
from host_app.data.waveform_data import Channel, SampleHistory
from host_app.ui.waveform_view import WaveformView
from host_app.ui.qt_runtime import create_application
from host_app.data.telemetry_recorder import TelemetryCsvRecorder


CHANNELS = (Channel("加载变量并选择观测项", "", "#69baff"),)


class DebugWindow(QtWidgets.QMainWindow):
    def __init__(self, config_path=None, transport_factory=None, host_factory=OtaHost):
        super().__init__()
        self.workspace_settings = config_path is None
        self.config_path = config_path if config_path is not None else paths.config_path()
        self.cfg = ((gui_config.load_workspace(self.config_path) if self.workspace_settings else
                     gui_config.load_config(self.config_path)) if self.config_path else dict(gui_config.DEFAULTS))
        self.settings_project = self.cfg["project"]
        self.transport_factory, self.host_factory = transport_factory, host_factory
        self.link = self.session = None
        self.worker = None
        self.operation_label = ""
        self.stop_pending = False
        self.events = queue.Queue()
        self.cancel_event = threading.Event()
        self.disconnect_pending = self.closing = False
        self.collecting = False
        self.next_poll = 0.0
        self.clock = debug.SampleClock()
        self.decoders = {d: codecs.getincrementaldecoder("utf-8")("replace") for d in ("RX", "TX")}
        self.display_dropped = 0
        self.history = SampleHistory(CHANNELS)
        self.catalog = ()
        self.watched = ()
        self.debug_values = {}
        self.debug_streaming = False
        self.recorder = None
        self.setWindowTitle("串口调试工具 · 源码")
        self.resize(1280, 800)
        self._build_ui()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(17)
        self._sync()

    def _row(self, layout, *items):
        row = QtWidgets.QHBoxLayout()
        layout.addLayout(row)
        for item in items:
            row.addWidget(QtWidgets.QLabel(item) if isinstance(item, str) else item)
        row.addStretch()
        return row

    def _button(self, text, action):
        button = QtWidgets.QPushButton(text)
        button.clicked.connect(action)
        return button

    def _build_ui(self):
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        layout = QtWidgets.QVBoxLayout(root)
        self.project = QtWidgets.QComboBox()
        for name, module in projects.registry() + [("generic", generic)]:
            self.project.addItem(module.LABEL, name)
        self.project.setCurrentIndex(self.project.findData(self.cfg["project"]))
        self.transport = QtWidgets.QComboBox()
        self.transport.addItem("有线串口", "serial")
        self.transport.addItem("Wi-Fi 无线桥", "tcp")
        self.transport.addItem("ESP-NOW USB", "espnow_usb")
        self.transport.setCurrentIndex(self.transport.findData(self.cfg["transport"]))
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.port.setCurrentText(self.cfg["port"])
        self.refresh = self._button("刷新串口", self.refresh_ports)
        self.baud = QtWidgets.QSpinBox()
        self.baud.setRange(300, 3000000)
        self.baud.setValue(self.cfg["baud"])
        self.address = QtWidgets.QLineEdit(self.cfg["host"])
        self.tcp_port = QtWidgets.QSpinBox()
        self.tcp_port.setRange(1, 65535)
        self.tcp_port.setValue(self.cfg["tcp_port"])
        self.find = self._button("查找无线桥", self.find_bridge)
        self.connect_button = self._button("连接", self.toggle_connection)
        self.monitor = QtWidgets.QCheckBox("每秒 PING")
        self._row(layout, "项目", self.project, "连接", self.transport, self.connect_button, self.monitor)
        self._row(layout, "串口", self.port, self.refresh, "波特率", self.baud,
                  "桥地址", self.address, "端口", self.tcp_port, self.find)
        self.link_hint = QtWidgets.QLabel()
        layout.addWidget(self.link_hint)
        self.tabs = QtWidgets.QTabWidget()
        layout.addWidget(self.tabs, 1)

        terminal_page = QtWidgets.QWidget()
        term = QtWidgets.QVBoxLayout(terminal_page)
        self.display = QtWidgets.QComboBox()
        self.display.addItems(["文本", "HEX", "协议摘要"])
        self.display.setCurrentIndex(2 if self.project.currentData() != "generic" else 0)
        self._row(term, "接收显示", self.display, self._button("清空", self.clear_terminal))
        self.terminal = QtWidgets.QPlainTextEdit()
        self.terminal.setReadOnly(True)
        self.terminal.setMaximumBlockCount(1000)
        term.addWidget(self.terminal, 1)
        self.input_mode = QtWidgets.QComboBox()
        self.input_mode.addItems(["文本", "HEX", "只读命令"])
        self.input_text = QtWidgets.QLineEdit()
        self.input_text.setPlaceholderText("只读命令：ping / status / imu / config")
        self.newline = QtWidgets.QCheckBox("文本追加 LF")
        self.send = self._button("发送", self.send_input)
        self._row(term, self.input_mode, self.input_text, self.newline, self.send)
        self.tabs.addTab(terminal_page, "终端")

        ota_page = QtWidgets.QWidget()
        ota = QtWidgets.QVBoxLayout(ota_page)
        self.bin_path = QtWidgets.QLineEdit(self.cfg["bin_path"])
        self.browse = self._button("选择 APP .bin", self.choose_image)
        self._row(ota, self.bin_path, self.browse)
        self.probe = self._button("探测设备", self.probe_device)
        self.upgrade = self._button("升级 APP", self.start_upgrade)
        self.cancel_button = self._button("取消操作", self.cancel_event.set)
        self.check = self._button("协议自检", self.selfcheck)
        self._row(ota, self.probe, self.upgrade, self.cancel_button, self.check)
        self.progress = QtWidgets.QProgressBar()
        ota.addWidget(self.progress)
        self.ota_info = QtWidgets.QLabel("仅覆盖 APP 区。请人工核对所选板型与镜像来源。\n"
                                        "升级前停止遥测；升级后只探测，不恢复输出或遥测。")
        ota.addWidget(self.ota_info)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1000)
        ota.addWidget(self.log, 1)
        self.tabs.addTab(ota_page, "OTA")

        wave_page = QtWidgets.QWidget()
        wave = QtWidgets.QVBoxLayout(wave_page)
        self.hz = QtWidgets.QComboBox()
        self.hz.addItems(["100", "200", "500", "1000"])
        self.hz.setCurrentText("1000")
        self.hz.setToolTip("仅改变遥测发送频率，不改变 1kHz 控制频率；停止后可重新选择。")
        self.start_stream = self._button("开始遥测", self.begin_stream)
        self.stop_stream = self._button("停止遥测", self.end_stream)
        self._row(wave, "遥测频率 Hz", self.hz, self.start_stream, self.stop_stream)
        self.stream_info = QtWidgets.QLabel("加载板端变量后勾选观测项；手动开始，持续至停止或 OTA。不授权电机。")
        wave.addWidget(self.stream_info)
        self.start_csv_button = self._button("开始 CSV 记录", self.start_csv_recording)
        self.stop_csv_button = self._button("停止 CSV 记录", self.stop_csv_recording)
        self.csv_info = QtWidgets.QLabel("未记录；保存收到的原始样本，不受曲线历史容量限制")
        self._row(wave, self.start_csv_button, self.stop_csv_button, self.csv_info)
        self.load_vars = self._button("加载板端变量", self.load_variables)
        self.read_var = self._button("读取所选", self.read_variable)
        self.write_var = self._button("修改 RAM", self.write_variable)
        self.export_vars = self._button("导出电脑参数 JSON", self.export_variables)
        self.new_value = QtWidgets.QLineEdit()
        self.new_value.setPlaceholderText("选中可写变量，输入新值；不保存 MCU Flash")
        self._row(wave, self.load_vars, self.read_var, self.new_value, self.write_var, self.export_vars)
        self.variables = QtWidgets.QTableWidget(0, 7)
        self.variables.setHorizontalHeaderLabels(["观测", "变量 / ID", "类型", "单位", "权限", "最近读值", "源码默认 / 范围"])
        self.variables.setMinimumHeight(60)
        self.variables.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.variables.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.variables.horizontalHeader().setStretchLastSection(True)
        self.variables.itemSelectionChanged.connect(self._sync)
        self.wave_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        self.wave_splitter.setChildrenCollapsible(False)
        self.wave_splitter.setHandleWidth(7)
        self.wave_splitter.addWidget(self.variables)
        plot_area = QtWidgets.QWidget()
        plot_area.setMinimumHeight(220)
        self.wave_layout = QtWidgets.QVBoxLayout(plot_area)
        self.wave_layout.setContentsMargins(0, 0, 0, 0)
        self.wave = WaveformView(self.history)
        self.wave_layout.addWidget(self.wave, 1)
        self.wave_splitter.addWidget(plot_area)
        self.wave_splitter.setStretchFactor(0, 0)
        self.wave_splitter.setStretchFactor(1, 1)
        self.wave_splitter.setSizes([150, 500])
        self.wave_splitter.handle(1).setToolTip("上下拖动：调整变量表与曲线区域高度")
        wave.addWidget(self.wave_splitter, 1)
        self.tabs.addTab(wave_page, "波形 / 变量")
        self.state = QtWidgets.QLabel("未连接")
        layout.addWidget(self.state)
        self.counters = QtWidgets.QLabel("RX 0B ｜ TX 0B")
        layout.addWidget(self.counters)
        self.project.currentIndexChanged.connect(self.project_changed)
        self.transport.currentIndexChanged.connect(self._sync)
        self.display.currentIndexChanged.connect(self.reset_decoders)

    def module(self):
        name = self.project.currentData()
        return generic if name == "generic" else projects.load(name)

    def project_changed(self):
        module = self.module()
        if self.workspace_settings:
            self.save_settings(project_name=self.settings_project)
            self.cfg = gui_config.load_config(paths.project_config_path(module.NAME))
            self.cfg["project"] = self.settings_project = module.NAME
            self.transport.setCurrentIndex(self.transport.findData(self.cfg["transport"]))
            self.port.setCurrentText(self.cfg["port"])
            self.address.setText(self.cfg["host"])
            self.tcp_port.setValue(self.cfg["tcp_port"])
            self.baud.setValue(self.cfg["baud"])
            self.bin_path.setText(self.cfg["bin_path"] or module.APPS["APP"])
        else:
            self.baud.setValue(module.DEFAULT_BAUD)
            self.bin_path.setText(module.APPS["APP"])
        if module is generic:
            self.display.setCurrentIndex(0)
        self.history.clear()
        self.clear_variables()
        self.wave.pause_button.setChecked(False)
        self._sync()

    def _sync(self):
        opened, busy = self.link is not None, self.worker is not None
        serial, specific = self.transport.currentData() != "tcp", self.module() is not generic
        idle = not busy and not self.closing and not self.disconnect_pending
        for widget in (self.project, self.transport):
            widget.setEnabled(not opened and idle)
        for widget in (self.port, self.refresh, self.baud):
            widget.setEnabled(not opened and idle and serial)
        for widget in (self.address, self.tcp_port, self.find):
            widget.setEnabled(not opened and idle and not serial)
        self.connect_button.setText("断开" if opened else "连接")
        self.connect_button.setEnabled(idle)
        connected = opened and self.link.connected
        self.send.setEnabled(bool(connected and idle))
        for widget in (self.probe, self.upgrade):
            widget.setEnabled(bool(connected and idle and specific))
        for widget in (self.bin_path, self.browse):
            widget.setEnabled(idle and specific)
        self.monitor.setEnabled(bool(connected and specific and idle))
        self.cancel_button.setEnabled(busy)
        can_stream = bool(connected and idle and self.session.debug is not None)
        self.start_stream.setEnabled(can_stream and not self.collecting)
        self.stop_stream.setEnabled(bool(connected and self.session.debug is not None and
                                        not self.closing and not self.disconnect_pending and
                                        self.operation_label != "OTA" and not self.stop_pending))
        self.hz.setEnabled(can_stream and not self.collecting)
        self.check.setEnabled(idle)
        can_parameters = bool(connected and idle and specific)
        self.load_vars.setText("加载板端变量" if specific and self.module().PARAMETER_SOURCE == "device_catalog" else "读取 RAM 参数")
        self.load_vars.setEnabled(can_parameters and not self.collecting)
        self.variables.setEnabled(can_parameters)
        selected = self.selected_variable()
        self.read_var.setEnabled(can_parameters and selected is not None)
        self.write_var.setEnabled(can_parameters and selected is not None and selected.writable)
        self.new_value.setEnabled(self.write_var.isEnabled())
        self.export_vars.setEnabled(can_parameters and bool(self.catalog))
        self.start_csv_button.setEnabled(bool(can_stream and self.collecting and self.debug_streaming and self.recorder is None))
        self.stop_csv_button.setEnabled(bool(self.recorder is not None and idle))
        hint = self.module().HOST_LINK
        if self.transport.currentData() == "espnow_usb":
            hint += " | ESP-NOW USB：整帧发送、OTA 512B；选择电脑端ESP串口，桥端UART速率固定"
        self.link_hint.setText(hint)

    def note(self, text):
        self.log.appendPlainText("[%s] %s" % (time.strftime("%H:%M:%S"), text))
        self.state.setText(text)

    def run_job(self, label, action, success=None):
        if self.worker is not None:
            self.note(label + "未执行：当前正在" + self.operation_label)
            return False
        self.cancel_event.clear()
        self.operation_label = label
        self.note(label + "…")
        def work():
            try:
                self.events.put(("done", label, True, action(), success))
            except Exception as exc:
                self.events.put(("done", label, False, str(exc), None))
        self.worker = threading.Thread(target=work, name="host-operation", daemon=True)
        self.worker.start()
        self._sync()
        return True

    def refresh_ports(self):
        from serial.tools import list_ports
        selected = self.port.currentText()
        self.port.clear()
        self.port.addItems([p.device for p in list_ports.comports()])
        self.port.setCurrentText(selected)

    def save_settings(self, project_name=None):
        if not self.config_path:
            return
        self.cfg.update(project=project_name or self.project.currentData(), transport=self.transport.currentData(),
                        port=self.port.currentText(), host=self.address.text().strip(),
                        tcp_port=self.tcp_port.value(), baud=self.baud.value(), bin_path=self.bin_path.text())
        try:
            if self.workspace_settings:
                gui_config.save_workspace(self.cfg, self.config_path)
            else:
                gui_config.save_config(self.cfg, self.config_path)
        except OSError as exc:
            self.note("电脑配置未保存：" + str(exc))

    def toggle_connection(self):
        if self.link is not None:
            self.request_disconnect()
            return
        module, kind = self.module(), self.transport.currentData()
        spec = dict(kind=kind, port=self.port.currentText().strip(), baud=self.baud.value(),
                    host=self.address.text().strip(), tcp_port=self.tcp_port.value())
        timeout = float(self.cfg["tcp_timeout" if kind == "tcp" else "serial_timeout"])
        def connect():
            if self.transport_factory:
                transport = self.transport_factory(spec)
            elif kind in ("serial", "espnow_usb"):
                transport = SerialTransport(spec["port"], baud=spec["baud"], timeout=0.2,
                                            write_chunk=0 if kind == "espnow_usb" or module is generic else None,
                                            write_gap=0 if kind == "espnow_usb" else None)
            else:
                transport = TcpTransport(spec["host"], spec["tcp_port"], timeout=0.2)
            link = Connection(transport, protocol_enabled=module is not generic)
            try:
                link.open()
                # 原生USB打开可能复位本地C3；只等待启动，不主动复位设备。
                if kind == "espnow_usb" and self.cancel_event.wait(2.0):
                    raise OtaCancelled("连接已取消")
                host = self.host_factory(
                    transport, connection=link, host_timeout=timeout,
                    frame_retries=self.cfg["frame_retries"],
                    block_bytes=protocol.OTA_BLOCK_BYTES if kind == "espnow_usb" else self.cfg["block_bytes"],
                    cancel_check=self.cancel_event.is_set,
                    log=lambda text: self.events.put(("log", text)),
                    progress=lambda done, total: self.events.put(("progress", done, total)))
                if module is not generic:
                    host.param_slots = module.PARAM_SLOTS
                return GuiSession(link, module.NAME, host, timeout)
            except Exception:
                link.close()
                raise
        def attached(session):
            self.session, self.link = session, session.link
            self.history.clear()
            self.wave.pause_button.setChecked(False)
            self.reset_decoders()
            self.clear_variables()
            self.save_settings()
        self.run_job("连接", connect, attached)

    def find_bridge(self):
        address, port = self.address.text().strip(), self.tcp_port.value()
        def find():
            result = locate_bridge(tcp_port=port, host=address, cancel_check=self.cancel_event.is_set,
                                   log=lambda text: self.events.put(("log", text)))
            if result is None:
                raise ValueError("未发现无线桥")
            return result
        def found(result):
            self.address.setText(result[0])
            self.tcp_port.setValue(result[1])
            self.save_settings()
        self.run_job("查找无线桥（不识别板型）", find, found)

    def probe_device(self):
        session = self.session
        def probe():
            caps = session.host.ping()
            if caps is None:
                raise ValueError("设备没有回应 PING")
            return "协议 v%d，块上限 %dB，%s" % (*caps, session.host.probe_state())
        self.run_job("探测", probe, lambda result: self.ota_info.setText(result))

    def selfcheck(self):
        errors = protocol.selfcheck() + debug.selfcheck()
        results = self.module().contract_checks()
        errors += [text for status, text in results if status == projects.FAIL]
        self.note("自检失败：" + "; ".join(errors) if errors else
                  "协议自检通过；项目对账 %d 项，跳过 %d 项" %
                  (len(results), sum(status == projects.SKIP for status, _ in results)))

    def send_input(self):
        session, mode, text = self.session, self.input_mode.currentText(), self.input_text.text()
        if session is None:
            return
        if mode == "只读命令":
            actions = {"ping": session.host.ping, "status": session.host.status,
                       "imu": session.host.imu_read, "config": session.host.config_read}
            if self.module() is generic or text.strip().lower() not in actions:
                self.note("只读命令仅支持已选项目的 ping / status / imu / config")
                return
            def command():
                result = actions[text.strip().lower()]()
                if result is None:
                    raise ValueError("命令无有效响应")
                return result
            self.run_job("只读命令", command, lambda result: self.note(str(result)))
        else:
            try:
                data = bytes.fromhex(text) if mode == "HEX" else (text + ("\n" if self.newline.isChecked() else "")).encode("utf-8")
            except ValueError as exc:
                self.note("HEX 输入错误：" + str(exc))
                return
            self.run_job("手动发送", lambda: session.link.send_raw(data))

    def choose_image(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "选择 APP 镜像", self.bin_path.text(), "APP (*.bin)")
        if path:
            self.bin_path.setText(path)
            self.save_settings()

    def start_upgrade(self):
        if self.session is None or self.module() is generic:
            return
        try:
            with open(self.bin_path.text(), "rb") as stream:
                raw = stream.read()
            prepared = protocol.prepare_image(raw)
        except (OSError, ValueError) as exc:
            self.note(str(exc))
            return
        prompt = "即将覆盖所选 %s 的 APP 区。\n镜像：%s\n%dB，CRC32 0x%08X\n确认板型、镜像和接线后开始？" % (
            self.module().LABEL, self.bin_path.text(), prepared[1], prepared[2])
        if QtWidgets.QMessageBox.question(self, "确认 APP 升级", prompt) != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.execute_upgrade(raw, prepared)

    def execute_upgrade(self, raw, prepared=None):
        session = self.session
        self.monitor.setChecked(False)
        self.collecting = False
        self.progress.setValue(0)
        def finished(state):
            self.clear_variables()
            self.ota_info.setText("镜像已确认；升级后设备：" + state)
            if state != "app":
                self.note("镜像已确认，APP 就绪尚未确认，请稍后重新探测")
        def upgrade():
            self._finish_csv_recording(session, "ota")
            return session.upgrade(raw, prepared)
        return self.run_job("OTA", upgrade, finished)

    def begin_stream(self):
        if not self.catalog:
            self.note("请先点击“加载板端变量”，勾选需要观测的变量")
            return
        self.begin_debug_stream()

    def end_stream(self):
        session = self.session
        if session is None or not session.link.connected:
            self.note("停止遥测未发送：设备未连接")
            return False
        if self.closing or self.disconnect_pending or self.operation_label == "OTA":
            self.note("停止遥测未单独发送：正在断开或升级")
            return False
        if self.worker is not None:
            self.stop_pending = True
            self.note("停止遥测已排队，等待" + self.operation_label + "结束")
            self._sync()
            return True
        self.stop_pending = False
        def stopped(_):
            self.collecting = False
        def stop():
            session.stop_telemetry()
            self._finish_csv_recording(session, "telemetry_stop")
        return self.run_job("停止遥测", stop, stopped)

    def start_csv_recording(self, path=None):
        """GUI/API：记录当前选定流，从挂接时刻开始；不补导出旧历史。"""
        if (self.worker is not None or self.session is None or self.recorder is not None or
                not self.collecting or not self.debug_streaming):
            self.note("先开始选定变量遥测，并等待当前操作完成，再开始 CSV 记录")
            return False
        if path is None or isinstance(path, bool):
            # QPushButton.clicked 的 bool 不是文件名。
            filename = "telemetry_%s_%d.csv" % (time.strftime("%Y%m%d_%H%M%S"), time.time_ns()%1000000000)
            path = paths.recording_path(self.project.currentData(), filename)
        if not path:
            return False
        path = os.fspath(path)
        session, watched = self.session, tuple(self.watched)
        catalog, hz = tuple(self.catalog), int(self.hz.currentText())
        token = session.debug.token
        def prepare():
            # 开始前回读活动参数，不能把 GUI 的旧缓存冒充这次实际配置。
            parameters = [dict(id=d.id, name=d.name, value=session.parameters.read(d)) for d in catalog if d.writable]
            if any(item["value"] is None for item in parameters):
                raise ValueError("活动参数未就绪，未开始记录")
            context = dict(parameter_values=parameters, catalog=[dict(id=d.id, name=d.name, unit=d.unit, kind=d.kind)
                          for d in catalog], connection_start=session.link.snapshot())
            recorder = TelemetryCsvRecorder(path, watched, token, session.project_name, hz, context)
            try:
                session.link.set_frame_recorder(recorder)
            except Exception:
                recorder.close("attach_failed")
                raise
            return recorder
        def attached(recorder):
            self.recorder = recorder
            self.csv_info.setText("正在记录："+recorder.path)
        return self.run_job("开始 CSV 记录", prepare, attached)

    def _finish_csv_recording(self, session, reason):
        """后台调用；先摘下投递，再排空写盘，完成由主线程处理事件。"""
        recorder = self.recorder
        if recorder is None:
            return None
        session.link.set_frame_recorder(None)
        try:
            result = recorder.close(reason, session.link.snapshot())
        except Exception as exc:
            result = dict(recorder.snapshot(), error=str(exc), status="failed")
        self.events.put(("csv_closed", recorder, result))
        return result

    def stop_csv_recording(self):
        """只停止文件记录，不停止遥测、绘图或板端控制。"""
        if self.recorder is None or self.worker is not None:
            return False
        return self.run_job("停止 CSV 记录", lambda: self._finish_csv_recording(self.session, "user_stop"))

    def clear_variables(self):
        if self.debug_streaming:
            old = self.wave
            self.wave_layout.removeWidget(old)
            old.hide()
            old.deleteLater()
            self.history = SampleHistory(CHANNELS)
            self.wave = WaveformView(self.history)
            self.wave_layout.addWidget(self.wave, 1)
            self.clock = debug.SampleClock()
        self.catalog = self.watched = ()
        self.debug_values.clear()
        self.variables.setRowCount(0)
        self.debug_streaming = False

    def selected_variable(self):
        row = self.variables.currentRow()
        return self.catalog[row] if 0 <= row < len(self.catalog) else None

    def show_variable_value(self, descriptor, value):
        self.debug_values[descriptor.id] = value
        for row, item in enumerate(self.catalog):
            if item.id == descriptor.id:
                text = "无效 / 未就绪" if value is None else item.format(value)
                if item.writable and value is not None and value != item.default:
                    text += " *"
                self.variables.item(row, 5).setText(text)
                break

    def install_catalog(self, result):
        self.catalog, values = result
        self.debug_streaming = False
        self.variables.setRowCount(len(self.catalog))
        for row, d in enumerate(self.catalog):
            watch = QtWidgets.QTableWidgetItem()
            watch.setFlags(QtCore.Qt.ItemFlag.ItemIsEnabled | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            watch.setCheckState(QtCore.Qt.CheckState.Checked if d.name.startswith(("imu.gyro", "imu.acc")) else QtCore.Qt.CheckState.Unchecked)
            if self.session and not self.session.debug:
                watch.setFlags(QtCore.Qt.ItemFlag.NoItemFlags)
            self.variables.setItem(row, 0, watch)
            default = "%s / %s..%s" % (d.format(d.default), d.minimum, d.maximum) if d.writable else "—"
            identifier = ("槽位 %d" % (d.id - 1) if self.session and not self.session.debug else "0x%04X" % d.id)
            for col, text in enumerate(("%s / %s" % (d.name, identifier), debug.TYPE_NAMES[d.kind], d.unit,
                                        "RAM 可写" if d.writable else "只读", "—", default), 1):
                self.variables.setItem(row, col, QtWidgets.QTableWidgetItem(text))
            self.show_variable_value(d, values[d.id])
        self.variables.resizeColumnsToContents()
        self.note("已加载 %d 个变量；* 表示 RAM 与源码默认不同。" % len(self.catalog))

    def load_variables(self):
        session = self.session
        def load():
            if session.debug:
                session.stop_telemetry()
            catalog = session.parameters.load_catalog()
            return catalog, {d.id: session.parameters.read(d) for d in catalog}
        self.run_job("加载板端变量", load, self.install_catalog)

    def read_variable(self):
        d, session = self.selected_variable(), self.session
        if d is not None:
            self.run_job("读取变量", lambda: session.parameters.read(d), lambda value: self.show_variable_value(d, value))

    def write_variable(self):
        d, session, text = self.selected_variable(), self.session, self.new_value.text().strip()
        if d is None:
            return
        try:
            d.parse(text)
        except (ValueError, OverflowError) as exc:
            self.note("未发送：" + str(exc))
            return
        self.run_job("修改 RAM", lambda: session.parameters.write(d, text), lambda value: self.show_variable_value(d, value))

    def export_variables(self):
        default_path = paths.export_path(self.project.currentData(), "ram_parameters.json")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "保存电脑端参数（不写 MCU Flash）", default_path, "JSON (*.json)")
        if not path:
            return
        session, descriptors = self.session, tuple(d for d in self.catalog if d.writable)
        project_name = self.project.currentData()
        parameter_source = self.module().PARAMETER_SOURCE
        def save():
            values = {d.id: session.parameters.read(d) for d in descriptors}
            if any(value is None for value in values.values()):
                raise ValueError("活动参数未就绪，未导出")
            data = dict(project=project_name, format_version=1, parameter_source=parameter_source, parameters=[
                dict(**({"id": d.id} if parameter_source == "device_catalog" else {"slot": d.id - 1}),
                     name=d.name, type=debug.TYPE_NAMES[d.kind], unit=d.unit,
                     value=values[d.id], source_default=d.default, changed=values[d.id] != d.default)
                for d in descriptors])
            with open(path, "w", encoding="utf-8") as stream:
                json.dump(data, stream, ensure_ascii=False, indent=2)
            return values
        self.run_job("导出电脑参数", save, lambda values: [self.show_variable_value(d, values[d.id]) for d in descriptors])

    def begin_debug_stream(self):
        session = self.session
        watched = tuple(d for row, d in enumerate(self.catalog)
                        if self.variables.item(row, 0).checkState() == QtCore.Qt.CheckState.Checked)
        hz, duration = int(self.hz.currentText()), 0
        try:
            if not watched:
                raise ValueError("请至少勾选一个观测变量")
            debug.stream_payload([d.id for d in watched], hz, duration, 1)
        except ValueError as exc:
            self.note(str(exc))
            return
        if not self.debug_streaming or watched != self.watched:
            colors = ("#69baff", "#52e0a3", "#ffc466", "#ee8ccc", "#a695ff", "#f47c75")
            self.history = SampleHistory([Channel(d.name, d.unit, colors[i % len(colors)], d.kind != debug.F32)
                                          for i, d in enumerate(watched)])
            old = self.wave
            self.wave_layout.removeWidget(old)
            old.hide()
            old.deleteLater()
            self.wave = WaveformView(self.history)
            self.wave_layout.addWidget(self.wave, 1)
        else:
            self.history.clear()
        self.wave.pause_button.setChecked(False)
        self.wave.resume_follow()
        self.watched = watched
        session.debug.token = 0 # 丢弃上一轮仍在传输队列里的样本。
        self.clock = debug.SampleClock()
        self.debug_streaming = True
        self.collecting = True
        def start():
            return session.debug.start(watched, hz, duration)
        self.run_job("开始遥测", start)

    def reset_decoders(self):
        for decoder in self.decoders.values():
            decoder.reset()

    def clear_terminal(self):
        self.terminal.clear()
        self.reset_decoders()

    def consume(self):
        if self.link is None:
            return
        frames, chunks = self.link.take_frames(), self.link.take_terminal()
        times, rows, validity = [], [], []
        summaries = []
        samples = 0
        for frame in frames:
            if self.debug_streaming and frame.msg_id == debug.SAMPLE_ID and frame.length:
                samples += 1
                if not self.collecting or frame.status != protocol.ST_OK or frame.op_id != self.session.debug.token:
                    continue
                try:
                    timestamp, values, valid = debug.decode_sample(frame.payload, self.watched)
                    stamp = self.clock.push(frame.seq, timestamp)
                except ValueError as exc:
                    self.note("忽略无效调试样本：" + str(exc))
                    continue
                if stamp is not None:
                    times.append(stamp[0])
                    rows.append(values)
                    validity.append([False] * len(valid) if stamp[1] else valid)
                continue
            if len(summaries) < 20:
                summaries.append("RX id=0x%02X seq=%d status=0x%02X len=%d" %
                                 (frame.msg_id, frame.seq, frame.status, frame.length))
        if times:
            self.history.append(times, rows, validity)
            if self.debug_streaming:
                for d, value, valid in zip(self.watched, rows[-1], validity[-1]):
                    self.show_variable_value(d, value if valid else None)
        mode = self.display.currentText()
        if mode == "协议摘要":
            if samples:
                summaries.append("RX 遥测 %d 帧（批量显示）" % samples)
            text = "\n".join(summaries)
        else:
            text, remaining = "", 2048
            for direction, data in chunks:
                kept = data[:remaining]
                self.display_dropped += len(data) - len(kept)
                remaining -= len(kept)
                if kept:
                    shown = kept.hex(" ").upper() if mode == "HEX" else self.decoders[direction].decode(kept)
                    text += direction + " " + shown + "\n"
                if len(kept) != len(data):
                    self.decoders[direction].reset()
        if text:
            # 单次和总历史都有限，原始协议接收不受终端显示预算影响。
            self.terminal.appendPlainText(text[:8192])

    def request_disconnect(self):
        self.stop_pending = False
        self.disconnect_pending = True
        self.monitor.setChecked(False)
        self.collecting = False
        self.cancel_event.set()
        self._sync()

    def _disconnect_now(self):
        session = self.session
        self.session = self.link = None
        self.disconnect_pending = False
        if session:
            def disconnect():
                try:
                    session.disconnect()
                finally:
                    self._finish_csv_recording(session, "disconnect")
            self.run_job("断开", disconnect)

    def poll(self):
        for _ in range(100):
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            if event[0] == "done":
                # 消息可能先于线程返回到达；只等它自然完成，不阻塞 GUI。
                if self.worker and self.worker.is_alive():
                    self.events.put(event)
                    break
                self.worker = None
                self.operation_label = ""
                _, label, ok, result, success = event
                if ok:
                    if success:
                        success(result)
                    self.note(label + "完成")
                else:
                    if label == "开始遥测":
                        self.collecting = False
                    self.note(label + "失败：" + str(result))
            elif event[0] == "log":
                self.note(event[1])
            elif event[0] == "progress":
                self.progress.setValue(int(event[1] * 100 / max(1, event[2])))
            elif event[0] == "csv_closed":
                _, recorder, result = event
                if self.recorder is recorder:
                    self.recorder = None
                if result["error"]:
                    text = "CSV 记录失败/不完整："+result["error"]
                else:
                    text = "CSV 已保存 %d 样本，遥测缺口 %d：%s" % (result["written_samples"], result["telemetry_missing"], result["path"])
                self.csv_info.setText(text)
                self.note(text)
        self.consume()
        if self.recorder is not None:
            recording = self.recorder.snapshot()
            if recording["error"]:
                self.csv_info.setText("记录不完整："+recording["error"])
                if self.worker is None:
                    self.stop_csv_recording()
            else:
                self.csv_info.setText("CSV 已写 %d / 已收 %d，待写 %d：%s" %
                                      (recording["written_samples"], recording["accepted_samples"], recording["pending"], recording["path"]))
        now = time.monotonic()
        if self.link and not self.link.connected and not self.disconnect_pending:
            self.note("连接中断：" + str(self.link.snapshot()["error"]))
            self.request_disconnect()
        if self.disconnect_pending and self.worker is None:
            self._disconnect_now()
        if self.stop_pending and self.worker is None and not self.disconnect_pending and not self.closing:
            self.end_stream()
        if self.closing and self.link is None and self.worker is None:
            self.timer.stop()
            self.close()
            return
        if self.link and self.worker is None and not self.closing and now >= self.next_poll:
            self.next_poll = now + 1.0
            session = self.session
            if self.monitor.isChecked():
                def ping():
                    caps = session.host.ping()
                    if caps is None:
                        raise ValueError("PING 无响应")
                    return caps
                self.run_job("周期 PING", ping)
        if self.tabs.currentIndex() == 2:
            self.wave.render()
        if self.link:
            stats = self.link.snapshot()
            self.counters.setText("RX %dB ｜ TX %dB ｜ PC CRC 错 %d ｜ 请求超时 %d" %
                                  (stats["rx_bytes"], stats["tx_bytes"], stats["crc_errors"], stats["request_timeouts"]))
            self.stream_info.setText("样本 %d ｜ 缺口 %d ｜ 重复 %d ｜ 换段 %d ｜ PC 帧覆盖 %d ｜ 终端显示截断 %dB" %
                                     (self.clock.samples, self.clock.missing, self.clock.duplicates,
                                      self.clock.segments, stats["frames_dropped"], self.display_dropped))
            self.stream_info.setText(self.stream_info.text() + (" ｜ 正在采集" if self.collecting else " ｜ 采集停止，保留历史"))
        self._sync()

    def closeEvent(self, event):
        if self.link is None and self.worker is None:
            self.save_settings()
            self.timer.stop()
            event.accept()
            return
        event.ignore()
        if not self.closing:
            self.closing = True
            self.request_disconnect()
            self.note("正在停止后台操作并断开连接…")


def main():
    if "--selfcheck" in sys.argv[1:]:
        from host_app.app.host_selfcheck import run_headless_selfcheck
        return run_headless_selfcheck()
    app = create_application()
    window = DebugWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
