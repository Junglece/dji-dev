"""可嵌入 Qt 主窗口的曲线/变量页。只接收 SampleHistory，不打开设备连接。"""

import numpy as np
import time
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
from host_app.data.waveform_data import peak_view


class AxisViewBox(pg.ViewBox):
    manual_x = QtCore.Signal()
    manual_y = QtCore.Signal()

    def wheelEvent(self, event, axis=None):
        # 刻度区由 AxisItem 指定方向，优先于快捷键；图内保留普通 X / Shift+Y。
        if axis in (0, 1):
            chosen = axis
        else:
            vertical = bool(event.modifiers() & QtCore.Qt.KeyboardModifier.ShiftModifier)
            chosen = 1 if vertical else 0
        super().wheelEvent(event, axis=chosen)
        if chosen == 0:
            self.manual_x.emit()
        else:
            self.manual_y.emit()


class WaveformView(QtWidgets.QWidget):
    def __init__(self, history, parent=None):
        super().__init__(parent)
        self.history = history
        self.paused = False
        self.follow = True
        self._follow_span = 5.0
        self.follow_anchor = 0.90
        self.frozen = None
        self.render_count = 0
        self._last_table = 0.0
        self._last_auto_range = 0.0
        self.curves = []
        self.table_items = []
        self.selected = [True] * len(history.channels)
        self.value_items, self.state_items = [], []
        self._table_text = [("—", "未更新")] * len(history.channels)
        layout = QtWidgets.QVBoxLayout(self)
        controls = QtWidgets.QHBoxLayout()
        layout.addLayout(controls)
        controls.addWidget(QtWidgets.QLabel("时间窗口 / 秒"))
        self.window = QtWidgets.QDoubleSpinBox()
        self.window.setRange(0.01, 3600.0)
        self.window.setDecimals(3)
        self.window.setValue(5.0)
        self.window.valueChanged.connect(self.set_time_window)
        controls.addWidget(self.window)
        self.pause_button = QtWidgets.QPushButton("暂停显示")
        self.pause_button.setCheckable(True)
        self.pause_button.toggled.connect(self.set_paused)
        controls.addWidget(self.pause_button)
        follow_button = QtWidgets.QPushButton("恢复跟随")
        follow_button.clicked.connect(self.resume_follow)
        controls.addWidget(follow_button)
        controls.addWidget(QtWidgets.QLabel("量程（原始数值）"))
        self.auto_y = QtWidgets.QCheckBox("自动量程")
        self.auto_y.setChecked(True)
        self.auto_y.toggled.connect(self.on_auto_y)
        controls.addWidget(self.auto_y)
        self.y_min, self.y_max = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for spin, value in ((self.y_min, -2), (self.y_max, 2)):
            spin.setRange(-1e9, 1e9)
            spin.setDecimals(3)
            spin.setValue(value)
            controls.addWidget(spin)
        apply_y = QtWidgets.QPushButton("应用量程")
        apply_y.clicked.connect(self.apply_y_range)
        controls.addWidget(apply_y)
        controls.addStretch()
        self.hint = QtWidgets.QLabel("刻度上滚轮：横轴缩放时间 / 纵轴缩放量程；图内滚轮：时间，Shift+滚轮：量程")
        layout.addWidget(self.hint)
        splitter = QtWidgets.QSplitter()
        layout.addWidget(splitter, 1)
        self.table = QtWidgets.QTableWidget(len(history.channels), 5)
        self.table.setHorizontalHeaderLabels(["曲线", "变量", "单位", "当前值", "状态"])
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        # 实时值变化不触发整表列宽重算；用户仍可拖动列宽。
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Interactive)
        self.table.horizontalHeader().setStretchLastSection(True)
        splitter.addWidget(self.table)
        self.graph = pg.GraphicsLayoutWidget()
        self.graph.setBackground(QtGui.QColor("#111923"))
        splitter.addWidget(self.graph)
        splitter.setSizes([360, 840])
        box = AxisViewBox()
        self.plot = self.graph.addPlot(row=0, col=0, viewBox=box)
        self.plot.setLabel("left", "原始数值（单位见变量表）")
        self.plot.setLabel("bottom", "样本时间", units="s")
        self.plot.showGrid(x=True, y=True, alpha=0.18)
        self.plot.setMouseEnabled(x=True, y=True)
        self.plot.enableAutoRange(enable=False)
        self.plot.setYRange(-1.2, 1.2, padding=0)
        self.plot.setLimits(minXRange=0.01)
        self.plot.setXRange(-4.5, 0.5, padding=0)
        self.latest_line = pg.InfiniteLine(angle=90, movable=False,
                                          pen=pg.mkPen(QtGui.QColor("#738293"), style=QtCore.Qt.PenStyle.DashLine))
        self.plot.addItem(self.latest_line, ignoreBounds=True)
        self.latest_line.hide()
        box.manual_x.connect(self.stop_follow)
        box.manual_y.connect(self.on_manual_y)
        box.sigRangeChangedManually.connect(self.on_manual_range)
        for row, channel in enumerate(history.channels):
            visible = QtWidgets.QTableWidgetItem()
            visible.setFlags(QtCore.Qt.ItemFlag.ItemIsEnabled | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            visible.setCheckState(QtCore.Qt.CheckState.Checked)
            self.table.setItem(row, 0, visible)
            for col, text in ((1, channel.name), (2, channel.unit), (3, "—"), (4, "未更新")):
                item = QtWidgets.QTableWidgetItem(text)
                self.table.setItem(row, col, item)
            self.table_items.append(visible)
            self.table.item(row, 1).setData(QtCore.Qt.ItemDataRole.DecorationRole,
                                          QtGui.QColor(channel.color))
            self.value_items.append(self.table.item(row, 3))
            self.state_items.append(self.table.item(row, 4))
            # 截取/保峰值投影统一按批次做；曲线只绘制，不重复处理各通道历史。
            curve = pg.PlotCurveItem(pen=pg.mkPen(QtGui.QColor(channel.color), width=1),
                                     connect="finite", antialias=True)
            self.plot.addItem(curve, ignoreBounds=True)
            self.curves.append(curve)
        self.table.itemChanged.connect(self.on_channel_change)
        self.table.resizeColumnsToContents()
        self.table.setColumnWidth(3, 100)
        self.status = QtWidgets.QLabel("未收到数据")
        layout.addWidget(self.status)

    def on_channel_change(self, item):
        if item.column() == 0:
            row = item.row()
            self.selected[row] = item.checkState() == QtCore.Qt.CheckState.Checked
            self.curves[row].setVisible(self.selected[row])

    def on_auto_y(self, enabled):
        self._last_auto_range = 0.0

    def on_manual_y(self):
        self.auto_y.setChecked(False)

    def on_manual_range(self, axes):
        if axes[0]:
            self.stop_follow()
        if axes[1]:
            self.on_manual_y()

    def stop_follow(self):
        self.follow = False
        self.latest_line.hide()
        self._remember_span()

    def _remember_span(self):
        low, high = self.plot.viewRange()[0]
        self._follow_span = max(0.01, high - low)
        self.window.blockSignals(True)
        self.window.setValue(self._follow_span)
        self.window.blockSignals(False)

    def set_time_window(self, seconds):
        self._follow_span = seconds
        self.follow = True

    def resume_follow(self):
        # 只恢复水平滚动：鼠标缩放后的宽度、Y 量程和 Y 平移均不重置。
        self._remember_span()
        self.follow = True

    def set_paused(self, paused):
        self.paused = paused
        self.frozen = self.history.snapshot() if paused else None
        self.pause_button.setText("恢复显示" if paused else "暂停显示")

    def apply_y_range(self):
        low, high = self.y_min.value(), self.y_max.value()
        if low >= high:
            self.hint.setText("量程未应用：下限必须小于上限")
            return False
        self.auto_y.setChecked(False)
        self.plot.setYRange(low, high, padding=0)
        self.hint.setText("刻度上滚轮：横轴缩放时间 / 纵轴缩放量程；图内滚轮：时间，Shift+滚轮：量程")
        return True

    def render(self):
        now = time.monotonic()
        refresh_table = now - self._last_table >= 0.1
        times, values = self.frozen if self.paused else self.history.snapshot()
        if not len(times):
            self.latest_line.hide()
            for col, curve in enumerate(self.curves):
                curve.setData([], [])
                self.value_items[col].setText("—")
                self.state_items[col].setText("未更新")
                self._table_text[col] = ("—", "未更新")
        if len(times):
            if self.follow:
                end = float(times[-1])
                left = end - self.follow_anchor * self._follow_span
                self.plot.setXRange(left, left + self._follow_span, padding=0)
                self.latest_line.setPos(end)
                self.latest_line.show()
            x_min, x_max = self.plot.viewRange()[0]
            first = max(0, int(np.searchsorted(times, x_min)) - 1)
            last = min(len(times), int(np.searchsorted(times, x_max, side="right")) + 1)
            visible_times, visible_values = times[first:last], values[first:last]
            # 按实际图宽投影，每约四个像素保留一组最小/最大值；缩放不改原始样本。
            buckets = max(64, min(600, int(self.plot.getViewBox().width() / 4)))
            display_times, display_values = peak_view(visible_times, visible_values, buckets)
            for col, curve in enumerate(self.curves):
                shown = self.selected[col]
                if shown:
                    curve.setData(display_times[:, col], display_values[:, col])
                if refresh_table:
                    value = values[-1, col]
                    formatted = str(int(value)) if self.history.channels[col].integer and np.isfinite(value) else "%.7g" % value
                    texts = (formatted if np.isfinite(value) else "—",
                             "有效" if np.isfinite(value) else "无效")
                    for index, item in enumerate((self.value_items[col], self.state_items[col])):
                        if self._table_text[col][index] != texts[index]:
                            item.setText(texts[index])
                    self._table_text[col] = texts
            if refresh_table:
                self._last_table = now
                if self.auto_y.isChecked() and len(visible_values) and now - self._last_auto_range >= 1.0:
                    self._last_auto_range = now
                    columns = [i for i, shown in enumerate(self.selected) if shown]
                    block = visible_values[:, columns]
                    finite = block[np.isfinite(block)]
                    if finite.size:
                        low, high = float(finite.min()), float(finite.max())
                        margin = max(0.01, (high - low) * 0.1)
                        self.plot.setYRange(low - margin, high + margin, padding=0)
        self.render_count += 1
        self.status.setText("样本 %d ｜ 保留 %d/%d ｜ 历史覆盖 %d ｜ %s ｜ %s" % (
            self.history.received, self.history.count, self.history.capacity,
            self.history.overwritten, "显示暂停（采集继续）" if self.paused else "实时显示",
            "跟随最新" if self.follow else "手动视图"))
