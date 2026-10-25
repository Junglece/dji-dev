"""统一窗口的通信工序；当前 C 板只使用 0x4B 变量流。"""

from host_app.core.ota_host import OtaError
from host_app.core.debug_protocol import DebugClient
from host_app.core.config_parameters import ConfigParameters
import projects


class GuiSession:
    def __init__(self, link, project_name, host, timeout):
        self.link, self.project_name = link, project_name
        self.host, self.timeout = host, timeout
        project = projects.load(project_name) if project_name in projects.PROJECT_NAMES else None
        self.debug = (DebugClient(link, timeout, host._check_cancel)
                      if project and project.PARAMETER_SOURCE == "device_catalog" else None)
        self.parameters = self.debug or (ConfigParameters(host, project) if project else None)

    def stop_telemetry(self):
        """确认当前项目的变量流停止；即使本窗口没开启过流，也发送 STOP。"""
        if self.debug:
            self.debug.stop()

    def upgrade(self, raw, prepared=None):
        if self.project_name not in ("c_board", "a_board"):
            raise ValueError("通用串口不支持项目 OTA")
        with self.link.exclusive():
            state = self.host.probe_state(timeout=min(self.timeout, 2.0))
            if state not in ("app", "bootloader"):
                raise OtaError("无法确认设备状态，未进入升级；请重新探测")
            # STOP是升级前的清理，不是进入Bootloader的前提。
            if state == "app":
                try:
                    self.stop_telemetry()
                except ValueError as exc:
                    self.host._log(f"停止遥测未确认：{exc}；继续请求进入升级")
            self.host.ensure_bootloader(allow_enter=True)
            if self.debug:
                self.debug.may_run = False
                self.debug.catalog = ()  # 新镜像必须重新查询目录。
            self.host.upgrade(raw, prepared=prepared)
            state = "silent"
            for _ in range(5):
                self.host._sleep(0.3)
                if self.host.ping(timeout=0.5) is not None:
                    state = self.host.probe_state(timeout=0.5)
                    if state != "silent":
                        break
            # 只探测，不重新开启遥测或运动。
            return state

    def disconnect(self):
        try:
            if self.debug and self.debug.may_run and self.link.connected:
                self.debug.stop(timeout=min(self.timeout, 1.0), check_cancel=lambda: None)
        finally:
            self.link.close()
