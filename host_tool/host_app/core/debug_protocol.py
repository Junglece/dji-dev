"""C 板静态调试目录的线格式与客户端；不含逐变量 Python 名单。

真源：rm_2027_control/shared/protocol/debug_messages.h。
只通过 Connection 的唯一接收者请求；不访问任意地址、不写设备 Flash。
"""
import math
import secrets
import struct
from dataclasses import dataclass
from host_app.core.protocol import ST_OK

CATALOG, READ, WRITE, STREAM = 0x48, 0x49, 0x4A, 0x4B
SAMPLE_ID = STREAM | 0x80
VERSION, MAX_EXPORTS, MAX_CHANNELS, BYTE_BUDGET = 1, 64, 16, 60000
F32, I32, U32, BOOL = 1, 2, 3, 4
TYPE_NAMES = {F32: "float32", I32: "int32", U32: "uint32", BOOL: "bool"}


def decode_bits(kind, bits):
    if kind not in TYPE_NAMES:
        raise ValueError("未知变量类型")
    raw = struct.pack("<I", bits)
    if kind == F32:
        return struct.unpack("<f", raw)[0]
    if kind == I32:
        return struct.unpack("<i", raw)[0]
    if kind == BOOL and bits not in (0, 1):
        raise ValueError("bool 值必须是 0/1")
    return bits


def encode_bits(kind, value):
    if kind == F32:
        value = float(value)
        if not math.isfinite(value):
            raise ValueError("不能写入 NaN/Inf")
        try:
            raw = struct.pack("<f", value)
        except OverflowError:
            raise ValueError("超出 float32 范围")
        if not math.isfinite(struct.unpack("<f", raw)[0]):
            raise ValueError("超出 float32 范围")
    else:
        text = str(value).strip()
        value = int(text, 0) if text.lower().startswith(("0x", "-0x")) else int(text)
        low, high = (-2147483648, 2147483647) if kind == I32 else (0, 4294967295)
        if kind == BOOL:
            low, high = 0, 1
        if kind not in (I32, U32, BOOL) or not low <= value <= high:
            raise ValueError("整数超出类型范围")
        raw = struct.pack("<i" if kind == I32 else "<I", value)
    return struct.unpack("<I", raw)[0]


@dataclass(frozen=True)
class Descriptor:
    id: int
    name: str
    unit: str
    kind: int
    writable: bool
    default: object = 0
    minimum: object = 0
    maximum: object = 0

    def parse(self, text):
        if not self.writable:
            raise ValueError("只读变量不能修改")
        bits = encode_bits(self.kind, text)
        value = decode_bits(self.kind, bits)
        if not self.minimum <= value <= self.maximum:
            raise ValueError("允许范围：%s..%s" % (self.minimum, self.maximum))
        return bits

    def format(self, value):
        return "%.7g" % value if self.kind == F32 else str(int(value))


def decode_descriptor(payload):
    if len(payload) != 68:
        raise ValueError("变量描述长度非法")
    version, total, index, variable_id, kind, access, reserved, default, low, high = struct.unpack_from("<HHHHBBHIII", payload)
    if (version != VERSION or not 1 <= total <= MAX_EXPORTS or index >= total or
            not variable_id or kind not in TYPE_NAMES or access not in (0, 1) or reserved):
        raise ValueError("变量描述字段非法或版本不支持")
    def text(raw):
        if b"\0" not in raw:
            raise ValueError("变量描述字符串未终止")
        head, tail = raw.split(b"\0", 1)
        if any(tail):
            raise ValueError("变量描述字符串尾部非零")
        return head.decode("ascii")
    name, unit = text(payload[24:56]), text(payload[56:68])
    if not name:
        raise ValueError("变量名为空")
    values = [decode_bits(kind, v) for v in (default, low, high)] if access else [0, 0, 0]
    if access and (not all(math.isfinite(v) for v in values) or not values[1] <= values[0] <= values[2]):
        raise ValueError("参数默认值或范围非法")
    return total, index, Descriptor(variable_id, name, unit, kind, bool(access), *values)


def stream_payload(ids=(), hz=0, duration_ms=0, token=0):
    if not ids:
        if hz or duration_ms or token:
            raise ValueError("停止流字段必须为零")
        return bytes(12)
    if (len(ids) > MAX_CHANNELS or len(set(ids)) != len(ids) or
            any(not 1 <= i <= 65535 for i in ids) or not 1 <= hz <= 1000 or 1000 % hz or
            not 0 <= duration_ms <= 30000 or not 1 <= token <= 0xFFFFFFFF or
            (26 + 4 * len(ids)) * hz > BYTE_BUDGET):
        raise ValueError("选定通道/频率超出预算：1kHz 最多 8 路，500Hz 最多 16 路")
    return struct.pack("<BBHHHI", 1, len(ids), hz, duration_ms, 0, token) + struct.pack("<%dH" % len(ids), *ids)


def decode_sample(payload, descriptors):
    if len(payload) != 8 + 4 * len(descriptors):
        raise ValueError("遥测长度与选定目录不匹配")
    timestamp, mask, count, reserved = struct.unpack_from("<IHBB", payload)
    if count != len(descriptors) or reserved or mask >> count:
        raise ValueError("遥测字段非法")
    bits = struct.unpack_from("<%dI" % count, payload, 8)
    values, valid = [], []
    for i, (d, raw) in enumerate(zip(descriptors, bits)):
        ok = bool(mask & (1 << i))
        try:
            value = decode_bits(d.kind, raw) if ok else 0
            ok = ok and math.isfinite(value)
        except ValueError:
            value, ok = 0, False
        values.append(value)
        valid.append(ok)
    return timestamp, values, valid


class SampleClock:
    """TIM2 微秒自然回绕；缺口断线，不用 TCP 到达时刻代替样本时刻。"""
    def __init__(self):
        self.samples = self.missing = self.duplicates = self.segments = 0
        self.last_seq = self.last_us = None
        self.seconds = 0.0

    def push(self, seq, timestamp):
        gap = False
        if self.last_seq is not None:
            distance = (seq - self.last_seq) & 0xFFFF
            if distance == 0:
                self.duplicates += 1
                return None
            elapsed = (timestamp - self.last_us) & 0xFFFFFFFF
            if distance > 0x8000 or elapsed == 0 or elapsed > 30000000:
                self.segments += 1
                return None  # 旧帧或时轴无效；换流必须创建新 clock。
            self.missing += distance - 1
            self.seconds += elapsed / 1e6
            gap = distance > 1
        self.last_seq, self.last_us = seq, timestamp
        self.samples += 1
        return self.seconds, gap


class DebugClient:
    def __init__(self, link, timeout=3.0, check_cancel=lambda: None):
        self.link, self.timeout, self.check_cancel = link, timeout, check_cancel
        self.catalog = ()
        self.may_run = False
        self.token = 0

    def request(self, msg_id, payload, timeout=None, check_cancel=None):
        reply = self.link.request(msg_id, payload, timeout=self.timeout if timeout is None else timeout,
                                  check_cancel=self.check_cancel if check_cancel is None else check_cancel,
                                  reply_filter=(lambda frame: frame.length == 0) if msg_id == STREAM else None)
        if reply is None:
            raise ValueError("调试请求 0x%02X 无响应" % msg_id)
        if reply.status != ST_OK:
            raise ValueError("调试请求 0x%02X 被拒绝，状态 0x%02X" % (msg_id, reply.status))
        return reply

    def load_catalog(self):
        result = []
        total = 1
        while len(result) < total:
            index = len(result)
            reply = self.request(CATALOG, struct.pack("<HH", index, 0))
            count, actual, item = decode_descriptor(reply.payload)
            if actual != index or (index and count != total):
                raise ValueError("读取中目录发生变化，请重新加载")
            total = count
            if any(d.id == item.id or d.name == item.name for d in result):
                raise ValueError("变量目录 ID 或名称重复")
            result.append(item)
        self.catalog = tuple(result)
        return self.catalog

    def read(self, descriptor):
        reply = self.request(READ, struct.pack("<HH", descriptor.id, 0))
        return self._value(reply.payload, descriptor)

    def write(self, descriptor, text):
        bits = descriptor.parse(text)
        reply = self.request(WRITE, struct.pack("<HBBI", descriptor.id, descriptor.kind, 0, bits))
        return self._value(reply.payload, descriptor)

    @staticmethod
    def _value(payload, descriptor):
        if len(payload) != 8:
            raise ValueError("变量响应长度非法")
        id_, kind, valid, bits = struct.unpack("<HBBI", payload)
        if id_ != descriptor.id or kind != descriptor.kind or valid not in (0, 1):
            raise ValueError("变量响应不匹配")
        return decode_bits(kind, bits) if valid else None

    def start(self, descriptors, hz, duration_ms=0):
        self.token = secrets.randbits(32) or 1
        payload = stream_payload([d.id for d in descriptors], hz, duration_ms, self.token)
        self.may_run = True  # ACK 丢失仍可能已开流。
        reply = self.request(STREAM, payload)
        if reply.value != self.token:
            raise ValueError("遥测选择 token 不匹配")
        return self.token

    def stop(self, timeout=None, check_cancel=None):
        self.request(STREAM, stream_payload(), timeout, check_cancel)
        self.may_run = False


def selfcheck():
    errors = []
    if stream_payload([0x201, 0x202], 1000, 0, 0x12345678).hex() != "0102e803000000007856341201020202":
        errors.append("连续调试流固定向量不一致")
    if stream_payload([0x201, 0x202], 1000, 1000, 0x12345678).hex() != "0102e803e80300007856341201020202":
        errors.append("调试流固定向量不一致")
    for kind, value in ((F32, -1.5), (I32, -2147483648), (U32, 4294967295), (BOOL, 1)):
        if decode_bits(kind, encode_bits(kind, value)) != value:
            errors.append("调试变量类型往返失败")
    return errors
