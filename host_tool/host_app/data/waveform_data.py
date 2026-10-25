"""波形历史：有界 NumPy 环形数组；不认识 GUI、串口或设备协议。

调用方在 GUI 线程按批次写入。时间必须来自样本时间轴，不用网络到达时间替代。
"""

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Channel:
    name: str
    unit: str
    color: str
    integer: bool = False


class SampleHistory:
    def __init__(self, channels, capacity=30000):
        if not 1 <= len(channels) <= 16 or capacity < 2:
            raise ValueError("需要 1..16 路和至少两个历史样本")
        self.channels = tuple(channels)
        self.capacity = int(capacity)
        self.times = np.empty(self.capacity, dtype=np.float64)
        self.values = np.empty((self.capacity, len(channels)), dtype=np.float64)
        self.count = self.write = self.received = self.overwritten = 0
        self.last_time = None

    @property
    def storage_bytes(self):
        return self.times.nbytes + self.values.nbytes

    def clear(self):
        self.count = self.write = self.received = self.overwritten = 0
        self.last_time = None

    def append(self, times, values, valid=None):
        times = np.asarray(times, dtype=np.float64)
        values = np.asarray(values, dtype=np.float64)
        if times.ndim != 1 or values.shape != (len(times), len(self.channels)):
            raise ValueError("时间与通道数组形状不一致")
        if len(times) == 0:
            return
        if (not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0) or
                (self.last_time is not None and times[0] <= self.last_time)):
            raise ValueError("样本时间必须有限且严格递增；重启/换流先 clear")
        if valid is not None:
            valid = np.asarray(valid, dtype=bool)
            if valid.shape != values.shape:
                raise ValueError("有效标记形状不一致")
            values = np.where(valid, values, np.nan)
        values = np.where(np.isfinite(values), values, np.nan)
        total = len(times)
        self.received += total
        self.overwritten += max(0, self.count + total - self.capacity)
        self.last_time = float(times[-1])
        if total >= self.capacity:
            self.times[:] = times[-self.capacity:]
            self.values[:] = values[-self.capacity:]
            self.count, self.write = self.capacity, 0
            return
        first = min(total, self.capacity - self.write)
        self.times[self.write:self.write + first] = times[:first]
        self.values[self.write:self.write + first] = values[:first]
        rest = total - first
        if rest:
            self.times[:rest] = times[first:]
            self.values[:rest] = values[first:]
        self.write = (self.write + total) % self.capacity
        self.count = min(self.capacity, self.count + total)

    def snapshot(self):
        """返回独立、有序的副本；暂停视图可保留它，生产者仍可继续覆盖环。"""
        if not self.count:
            return self.times[:0].copy(), self.values[:0].copy()
        start = (self.write - self.count) % self.capacity
        end = start + self.count
        if end <= self.capacity:
            return self.times[start:end].copy(), self.values[start:end].copy()
        return (np.concatenate((self.times[start:], self.times[:end - self.capacity])),
                np.concatenate((self.values[start:], self.values[:end - self.capacity])))


def peak_view(times, values, buckets=600):
    """每列独立保留真实峰值时间，返回同形状的 X/Y 数组；不改原始历史。

    同桶峰值按原采样顺序连接，不能固定 min->max 或放在同一个虚构时间。
    无效桶保持断线；首尾与不足一桶的尾部保留原样。
    """
    if buckets < 1:
        raise ValueError("绘制桶数必须大于 0")
    step = max(1, int(np.ceil(len(times) / buckets)))
    if step == 1:
        return np.broadcast_to(times[:, None], values.shape), values
    groups = len(times) // step
    full = groups * step
    block = values[:full].reshape(groups, step, values.shape[1])
    indices = np.stack((block.argmin(axis=1), block.argmax(axis=1)), axis=1)
    indices.sort(axis=1)
    indices += (np.arange(groups) * step)[:, None, None]
    indices = indices.reshape(groups * 2, values.shape[1])
    # NumPy argmin/argmax 在含 NaN 的桶中都选 NaN，保留原有断线语义。
    endpoints = np.broadcast_to(np.arange(full, len(times))[:, None],
                               (len(times) - full, values.shape[1]))
    indices = np.concatenate((np.zeros((1, values.shape[1]), dtype=int), indices,
                              endpoints, np.full((1, values.shape[1]), len(times) - 1)), axis=0)
    return times[indices], values[indices, np.arange(values.shape[1])]
