"""固定槽位 RAM 参数适配器；参数定义属于所选项目，不提供遥测或任意地址访问。"""

from host_app.core.debug_protocol import Descriptor, U32
from host_app.core.protocol import CONFIG_WHICH_DEFAULTS, ST_OK
from host_app.core.ota_host import OtaError


class ConfigParameters:
    def __init__(self, host, project):
        self.host, self.project = host, project
        self.catalog = ()

    def _read(self, which=0):
        snapshot = self.host.config_read(which)
        if snapshot is None:
            raise OtaError("参数响应不匹配或未收到，请核对项目与固件")
        return snapshot

    def load_catalog(self):
        defaults = self._read(CONFIG_WHICH_DEFAULTS)
        self.catalog = tuple(
            Descriptor(index + 1, p["name"], p["unit"], U32, True,
                       defaults.values[index], p["minimum"], p["maximum"])
            for index, p in enumerate(self.project.PARAMETERS))
        return self.catalog

    def read(self, descriptor):
        if descriptor not in self.catalog:
            raise ValueError("参数不属于当前已加载列表")
        return self._read().values[descriptor.id - 1]

    def write(self, descriptor, text):
        if descriptor not in self.catalog:
            raise ValueError("参数不属于当前已加载列表")
        value = descriptor.parse(text)
        values = list(self._read().values)
        values[descriptor.id - 1] = value
        snapshot, status, detail = self.host.config_write(values)
        if status != ST_OK or snapshot is None:
            raise OtaError("设备未接受完整参数候选，状态 %s，槽位信息 %s" % (status, detail))
        return snapshot.values[descriptor.id - 1]
