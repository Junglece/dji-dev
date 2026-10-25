"""Qt 入口的最小初始化：平台插件必须来自当前绑定，不能误用宿主 Anaconda 路径。"""

import os
import PySide6
from PySide6 import QtCore, QtGui, QtWidgets


def create_application():
    plugin_dir = os.path.join(os.path.dirname(PySide6.__file__), "plugins")
    if os.path.isdir(plugin_dir):
        QtCore.QCoreApplication.addLibraryPath(plugin_dir)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    # Windows 的离屏插件可能没有系统字体库；只给本进程加载字体，不安装字体。
    if os.name == "nt" and not QtGui.QFontDatabase.families():
        font_path = os.path.join(os.environ.get("WINDIR", os.environ.get("SystemRoot", "")), "Fonts", "msyh.ttc")
        font_id = QtGui.QFontDatabase.addApplicationFont(font_path)
        if font_id >= 0:
            families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
            if families:
                app.setFont(QtGui.QFont(families[0], 9))
    return app
