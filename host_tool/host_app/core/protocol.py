"""
protocol.py — 纯协议层，与固件 shared/protocol/protocol_ids.h + frame.h 严格一致。

只做"值 <-> 字节"的转换：不打开端口、不建窗口、不读配置。
所有常量以固件头文件为唯一真源；两边的 CRC 实现必须逐位一致。

帧格式（多字节字段一律小端 LE）：

    +0   u16 magic    0x5AA5
    +2   u8  msg_id   消息号
    +3   u8  status   请求恒 0；响应填状态码
    +4   u16 seq      帧序号，响应原样回传
    +6   u16 length   payload 字节数
    +8   u32 op_id    会话/操作号
    +12  u32 value    msg_id 相关：offset / 能力 / 期望值 / 实测值
    +16  payload
    +16+length u16    CRC-16/CCITT-FALSE，覆盖 [0, 16+length)
"""

import struct
import binascii
from dataclasses import dataclass
from typing import List, Optional, Tuple

try:
    import zlib                      # 优先用 C 实现：896KB 镜像的 CRC 从秒级降到毫秒级
except ImportError:                  # pragma: no cover - 标准库正常情况下总能导入
    zlib = None

# ---------------------------------------------------------------- 常量（对齐固件）

MAGIC = 0x5AA5
PROTO_VERSION = 1
HEADER_BYTES = 16
CRC_BYTES = 2
MAX_PAYLOAD = 1024
OTA_BLOCK_BYTES = 512          # 设备能力上限；实际会话可选更小的4字节对齐块

# 各消息 payload 长度：必须与固件 shared/protocol/system_messages.h、
# ota_messages.h 中对应的 *_BYTES 一致；protocol_ids.h 只保存消息号和状态码。
# selfcheck() 会用编解码函数实际消费/产生的长度对这些值做校验。
IMAGE_BEGIN_BYTES = 20
IMAGE_END_BYTES = 8
PING_BYTES = 4
SESSION_FAILED_BYTES = 8
STATUS_SNAPSHOT_BYTES = 84   # STATUS_QUERY 响应 payload，等于固件 PROTO_STATUS_SNAPSHOT_BYTES

# 0x44 / 0x45（P7.1~P7.3）：长度同样以固件 *_messages.h 的 *_BYTES 为真源
IMU_QUERY_BYTES = 4          # u8 op + 保留 3B
IMU_SNAPSHOT_BYTES = 108     # 0x44 op=0：陀螺 0..55 + 加计与温度 56..107
IMU_MONITOR_BYTES = 24       # 0x44 op=2：栈水位与单次采样耗时（max 与 p50/p95）
ATTITUDE_QUERY_BYTES = 4      # u8 op + 保留 3B
ATTITUDE_SNAPSHOT_BYTES = 52  # 0x45 op=0：四元数/欧拉/时刻/计数/estimator+flags+aligned
ATTITUDE_SELFTEST_BYTES = 48  # 0x45 op=2：check_mask 与两次运行的 quaternion

# 栈水位槽位顺序，与固件 ProtoTaskSlot_e 一致（顺序是协议的一部分）
TASK_SLOT_NAMES = ("CAN2Parser", "CanTx", "UartRx", "UartTx")

# 系统相位，与固件 bb_system.h 的 SystemPhase_e 一致
PHASE_NAMES = ("STARTING", "ACTIVE", "MAINTENANCE")

# 消息号段
SEG_SYSTEM = 0x00        # ..0x0F
SEG_OTA = 0x10           # ..0x2F
SEG_IDENTITY = 0x30      # ..0x3F（预留）
SEG_TUNING = 0x40        # ..0x7F（预留：调参/状态/遥测）
RESPONSE_BIT = 0x80

MSG_SESSION_START = 0x01
MSG_ABORT = 0x02
MSG_PING = 0x03
MSG_ENTER_UPGRADE = 0x05

MSG_IMAGE_BEGIN = 0x10
MSG_IMAGE_DATA = 0x11
MSG_IMAGE_END = 0x12
MSG_SESSION_FAILED = 0x13

# 调参/状态/遥测段（0x40..0x7F）：只有 APP 实现，Bootloader 不认这些消息号
MSG_STATUS_QUERY = 0x40
MSG_CONFIG_READ = 0x41
MSG_CONFIG_WRITE = 0x42
MSG_CONFIG_RESET = 0x43
MSG_IMU_QUERY = 0x44
MSG_ATTITUDE_QUERY = 0x45

# 状态码
ST_OK = 0x00
ST_ERR_CRC16 = 0x01
ST_ERR_MSG_ID = 0x02
ST_ERR_LENGTH = 0x03
ST_ERR_STATE = 0x04
ST_ERR_PARAM = 0x05
ST_ERR_OP_ID = 0x06
ST_ERR_OFFSET = 0x07
ST_ERR_CONFLICT = 0x08
ST_ERR_SIZE = 0x09
ST_ERR_ERASE = 0x0A
ST_ERR_PROGRAM = 0x0B
ST_ERR_CRC32 = 0x0C
ST_ERR_VECTOR = 0x0D
ST_ERR_TIMEOUT = 0x0E
ST_ERR_INTERNAL = 0x0F

# 超时（秒，对齐固件 PROTO_*_TIMEOUT_MS）
TIMEOUT_HOST = 3.0
TIMEOUT_ERASE = 30.0
TIMEOUT_BL_FRAME = 2.0   # 预留：与固件 protocol_ids.h 对齐，当前未使用

PAD_BYTE = 0xFF          # 末块/末包补齐字节，等于 Flash 擦除态

# 固定线格式向量（真机捕获）：与固件 shared/protocol/protocol_ids.h 末尾那一节成对。
# 覆盖帧头布局 + 小端序 + CRC-16/CCITT-FALSE 三个跨语言对照点；
# 任一侧改动线格式都必须同步这两处，否则 selfcheck 会失败。
VECTOR_PING_REQUEST = bytes.fromhex("A55A03003412000000000000000000008F2E")
VECTOR_PING_RESPONSE = bytes.fromhex("A55A83003412040000000000000000000100000233CE")
# STATUS_QUERY 两条是构造向量（不是真机捕获）：把 status_messages.h 的 20 个字段偏移钉死
VECTOR_STATUS_REQUEST = bytes.fromhex("A55A40003412000000000000000000009388")
# 调参消息：READ 请求 / WRITE 请求 / 三者共用的快照响应
VECTOR_CONFIG_READ_REQUEST = bytes.fromhex("A55A410034120400000000000000000001000000B202")
VECTOR_CONFIG_WRITE_REQUEST = bytes.fromhex(
    "A55A420034120C00000000000000000002000000E8030000190000003EFC")
VECTOR_CONFIG_SNAPSHOT_RESPONSE = bytes.fromhex(
    "A55AC1003412100000000000000000000300000001000200E8030000190000000B2A")

VECTOR_STATUS_RESPONSE = bytes.fromhex(
    "A55AC00034125400" "0000000000000000"
    "E8030000" "01010100"
    "E8030000" "00000000" "FA000000" "50000000"
    "00100000" "00000000" "64000000" "01000000" "02000000" "00000000"
    "03000000" "63000000" "00000000"
    "0A000000" "0A000000" "00000000"
    "04000000" "64006E005A005F00" "0084")

# IMU 与姿态（P7.1~P7.3，与固件 protocol_ids.h 末尾那一节成对）：
# 四条响应是 2026-09-22 从真机抓的原始线上字节（tests/capture_wire_vectors.py，
# 抓取时逐帧断言设备发来的 CRC 与本端复算一致），四条请求是构造向量。
# 断言方式是"解码后再编码必须逐字节还原"，所以这里嵌的是设备实测值而不是期望值：
# 字段偏移或浮点字节序一旦改动，selfcheck 立刻失败。
VECTOR_IMU_READ_REQUEST = bytes.fromhex(
    "A55A4400341204000000000000000000000000009074"
)
VECTOR_IMU_MONITOR_REQUEST = bytes.fromhex(
    "A55A440034120400000000000000000002000000F899"
)
VECTOR_IMU_SNAPSHOT = bytes.fromhex(
    "A55AC40034126C0000000000000000003CDC8DBA70930D3A122807BB746489BA"
    "C6529DBB4B4CAC3B6C80676AEA030000EC945C0062915C00000000008A030000"
    "4516F10001010F00BC58763E20E4AB3E850D1AC1EB82676A7102000059819400"
    "567C9400040500000000000000000042F151020000000000011E01012D00"
)
VECTOR_IMU_MONITOR = bytes.fromhex(
    "A55AC400341218000000000000000000960128A0FCA700002D0EF1002F003100"
    "220023000000000057D4"
)
VECTOR_ATTITUDE_READ_REQUEST = bytes.fromhex(
    "A55A450034120400000000000000000000000000A184"
)
VECTOR_ATTITUDE_SELFTEST_REQUEST = bytes.fromhex(
    "A55A450034120400000000000000000002000000C969"
)
VECTOR_ATTITUDE_SNAPSHOT = bytes.fromhex(
    "A55AC500341234000000000000000000DFF47F3FF6AD88BC9C3FFA3B7521E5BA"
    "95CE08BD8642793C68D275BB858E686A9302000000000000A0915C0010000000"
    "0001010031DC"
)
VECTOR_ATTITUDE_SELFTEST = bytes.fromhex(
    "A55AC5003412300000000000000000007F00000000000000C2915C0000000000"
    "F8C07E3F90D9883B5F9EC93D8B4AEB3AF8C07E3F90D9883B5F9EC93D8B4AEB3A"
    "84B2"
)


# 面向界面的简短名称（状态码含义见固件 protocol_ids.h）
STATUS_SHORT = {
    ST_OK: "OK",
    ST_ERR_CRC16: "帧 CRC16 错",
    ST_ERR_MSG_ID: "设备不支持该消息号",
    ST_ERR_LENGTH: "长度非法",
    ST_ERR_STATE: "设备状态不接受",
    ST_ERR_PARAM: "参数非法",
    ST_ERR_OP_ID: "操作号不匹配",
    ST_ERR_OFFSET: "偏移超前",
    ST_ERR_CONFLICT: "块内容或声明冲突",
    ST_ERR_SIZE: "镜像长度非法",
    ST_ERR_ERASE: "擦除失败",
    ST_ERR_PROGRAM: "写入或读回失败",
    ST_ERR_CRC32: "整镜像 CRC32 不符",
    ST_ERR_VECTOR: "向量非法",
    ST_ERR_TIMEOUT: "设备侧单帧超时",
    ST_ERR_INTERNAL: "设备内部错误",
}


def status_short(status: int) -> str:
    return STATUS_SHORT.get(status, f"状态码 0x{status:02X}")


def response_id(msg_id: int) -> int:
    return (msg_id | RESPONSE_BIT) & 0xFF


def is_response(msg_id: int) -> bool:
    return (msg_id & RESPONSE_BIT) != 0


# ---------------------------------------------------------------- CRC

def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE：poly 0x1021、init 0xFFFF、不反射、不取反。
    对 b"123456789" 应得 0x29B1。"""
    return binascii.crc_hqx(data, crc)


_CRC32_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (_c >> 1) ^ 0xEDB88320 if (_c & 1) else (_c >> 1)
    _CRC32_TABLE.append(_c)


def crc32_iso_hdlc(data: bytes) -> int:
    """CRC-32/ISO-HDLC：reflected 0xEDB88320、init 0xFFFFFFFF、xorout 0xFFFFFFFF。
    与固件 shared/codec/crc32_iso_hdlc.c 一致；对 b"123456789" 应得 0xCBF43926。
    优先用 zlib.crc32：同一算法、C 实现，896KB 镜像的 CRC 从秒级降到毫秒级；
    import 不到 zlib 时才退回下面的纯 Python 表。"""
    if zlib is not None:
        return zlib.crc32(data) & 0xFFFFFFFF
    crc = 0xFFFFFFFF
    for b in data:
        crc = _CRC32_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc ^ 0xFFFFFFFF


# ---------------------------------------------------------------- 帧

@dataclass
class Frame:
    msg_id: int
    status: int
    seq: int
    length: int
    op_id: int
    value: int
    payload: bytes

    def is_response_to(self, request_msg_id: int) -> bool:
        return self.msg_id == response_id(request_msg_id)


def build_frame(msg_id: int, seq: int, op_id: int = 0, value: int = 0,
                payload: bytes = b"", status: int = 0) -> bytes:
    """组一帧（含帧头与 CRC16）。"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload 超过 {MAX_PAYLOAD} 字节")
    head = struct.pack("<HBBHHII", MAGIC, msg_id, status, seq,
                       len(payload), op_id, value)
    body = head + payload
    return body + struct.pack("<H", crc16_ccitt(body))


class FrameParser:
    """增量解析器，与固件 FrameParser_Push 行为一致：
    同步字对齐、长度上限、CRC 校验；坏帧丢弃后继续重新对齐。"""

    def __init__(self):
        self._buf = bytearray()
        # 累计诊断不随 reset 清零；只计事实，不改变解析/恢复策略。
        self.stats = dict(crc_errors=0, length_errors=0, sync_discarded_bytes=0,
                          incomplete_resets=0)

    def reset_incomplete(self):
        if self._buf:
            self.stats["incomplete_resets"] += 1
            self.reset()

    def reset(self):
        self._buf.clear()

    def push(self, byte: int) -> Optional[Frame]:
        """喂一个字节。返回完整帧，或 None（还需更多字节 / 本帧被丢弃）。"""
        self._buf.append(byte)

        # 同步字不匹配就丢掉最早的字节，直到对齐或不足 2 字节
        while len(self._buf) >= 2 and struct.unpack_from("<H", self._buf, 0)[0] != MAGIC:
            del self._buf[0]
            self.stats["sync_discarded_bytes"] += 1

        if len(self._buf) < HEADER_BYTES:
            return None

        magic, msg_id, status, seq, length, op_id, value = struct.unpack_from(
            "<HBBHHII", self._buf, 0)
        if length > MAX_PAYLOAD:
            self.stats["length_errors"] += 1
            self.reset()
            return None

        total = HEADER_BYTES + length + CRC_BYTES
        if len(self._buf) < total:
            return None

        expect = struct.unpack_from("<H", self._buf, total - CRC_BYTES)[0]
        actual = crc16_ccitt(bytes(self._buf[:total - CRC_BYTES]))
        if expect != actual:
            self.stats["crc_errors"] += 1
            self.reset()
            return None

        payload = bytes(self._buf[HEADER_BYTES:HEADER_BYTES + length])
        self.reset()
        return Frame(msg_id, status, seq, length, op_id, value, payload)


# ---------------------------------------------------------------- 镜像准备

def prepare_image(raw: bytes) -> Tuple[bytes, int, int]:
    """把 .bin 补齐到 4 字节边界（补 0xFF），返回 (数据, 长度, CRC32)。
    固件要求 image_size 是 4 的倍数且 CRC 覆盖补齐后的全部字节。"""
    if not raw:
        raise ValueError("固件文件为空")
    pad = (-len(raw)) % 4
    data = raw + bytes([PAD_BYTE]) * pad
    return data, len(data), crc32_iso_hdlc(data)


def encode_image_begin(profile: int, size: int, crc32: int, version: int,
                       block: int = OTA_BLOCK_BYTES) -> bytes:
    """IMAGE_BEGIN payload（20B）：profile | size | crc32 | version | block | rsv"""
    return struct.pack("<IIIIHH", profile, size, crc32, version, block, 0)


def encode_image_end(size: int, crc32: int) -> bytes:
    """IMAGE_END payload（8B）：size | crc32"""
    return struct.pack("<II", size, crc32)


def decode_session_failed(payload: bytes) -> Tuple[int, int]:
    """SESSION_FAILED payload（8B）：失败原因 | 相关值（通常为设备实测 CRC32）"""
    return struct.unpack("<II", payload)


def decode_capability(payload: bytes) -> Tuple[int, int]:
    """PING / SESSION_START 响应 payload（4B）：协议版本 | 数据块上限"""
    return struct.unpack("<HH", payload)


# ---------------------------------------------------------------- 状态快照

# 线上顺序即协议（对应固件 status_messages.h）：
#   +0  u32 uptime_ms
#   +4  u8 phase、u8 control_output_allowed、u8 lifecycle_valid、u8 reserved
#   +8  下面这 16 个 u32（顺序不能改，改了等于改线格式）
#   +72 u8 栈水位个数、+73 保留 3B、+76 u16[4] 栈水位
STATUS_U32_FIELDS = (
    "tick_periods_run",
    "tick_missed_periods",
    "tick_max_exec_us",
    "tick_max_release_latency_us",
    "rx_bytes",
    "rx_lost_bytes",
    "frames_ok",
    "crc_errors",
    "length_errors",
    "frame_timeouts",
    "unknown_msg_id",
    "tx_sent",
    "tx_dropped",
    "can2_rx_frames",
    "can2_tx_sent",
    "can2_rx_overrun",
)


@dataclass
class StatusSnapshot:
    """设备状态快照（MSG_STATUS_QUERY 响应 payload）。

    字段只追加：固件以后加字段时长度会变大，解码按实际长度取值，缺的保持默认 0。
    """
    uptime_ms: int = 0
    phase: int = 0
    control_output_allowed: int = 0
    lifecycle_valid: int = 0
    tick_periods_run: int = 0
    tick_missed_periods: int = 0
    tick_max_exec_us: int = 0
    tick_max_release_latency_us: int = 0
    rx_bytes: int = 0
    rx_lost_bytes: int = 0
    frames_ok: int = 0
    crc_errors: int = 0
    length_errors: int = 0
    frame_timeouts: int = 0
    unknown_msg_id: int = 0
    tx_sent: int = 0
    tx_dropped: int = 0
    can2_rx_frames: int = 0
    can2_tx_sent: int = 0
    can2_rx_overrun: int = 0
    stack_free_words: Tuple[int, ...] = ()


def phase_name(phase: int) -> str:
    if 0 <= phase < len(PHASE_NAMES):
        return PHASE_NAMES[phase]
    return f"未知相位 {phase}"


def encode_status(snapshot: StatusSnapshot) -> bytes:
    """编码成 84B payload。只有 --selfcheck 的固定向量断言用它（设备侧真源是固件编码器）。"""
    body = bytearray(STATUS_SNAPSHOT_BYTES)
    struct.pack_into("<I", body, 0, snapshot.uptime_ms & 0xFFFFFFFF)
    body[4] = snapshot.phase & 0xFF
    body[5] = snapshot.control_output_allowed & 0xFF
    body[6] = snapshot.lifecycle_valid & 0xFF
    body[7] = 0
    for index, name in enumerate(STATUS_U32_FIELDS):
        struct.pack_into("<I", body, 8 + index * 4, getattr(snapshot, name) & 0xFFFFFFFF)

    words = tuple(snapshot.stack_free_words)[:len(TASK_SLOT_NAMES)]
    body[72] = len(words)
    for index in range(len(TASK_SLOT_NAMES)):
        value = words[index] if index < len(words) else 0
        struct.pack_into("<H", body, 76 + index * 2, value)
    return bytes(body)


def decode_status(payload: bytes) -> StatusSnapshot:
    minimum = 8 + len(STATUS_U32_FIELDS) * 4
    if len(payload) < minimum:
        raise ValueError(f"状态快照至少 {minimum} 字节，收到 {len(payload)} 字节")

    snapshot = StatusSnapshot()
    snapshot.uptime_ms = struct.unpack_from("<I", payload, 0)[0]
    snapshot.phase = payload[4]
    snapshot.control_output_allowed = payload[5]
    snapshot.lifecycle_valid = payload[6]
    for index, name in enumerate(STATUS_U32_FIELDS):
        setattr(snapshot, name, struct.unpack_from("<I", payload, 8 + index * 4)[0])

    if len(payload) >= 76 + len(TASK_SLOT_NAMES) * 2:
        count = min(payload[72], len(TASK_SLOT_NAMES))
        snapshot.stack_free_words = tuple(
            struct.unpack_from("<H", payload, 76 + index * 2)[0] for index in range(count))
    return snapshot


# ---------------------------------------------------------------- 调参（RAM 参数）

# 旧 C 板固定向量的兼容默认。正式连接使用所选项目的 PARAM_SLOTS，不修改此常量。
PARAM_SLOTS = ("host_frame_timeout_ms", "uart_tx_submit_wait_ms")
PARAM_COUNT = len(PARAM_SLOTS)

CONFIG_WHICH_ACTIVE = 0
CONFIG_WHICH_DEFAULTS = 1
CONFIG_READ_BYTES = 4
CONFIG_WRITE_BYTES = 4 + 4 * PARAM_COUNT
CONFIG_SNAPSHOT_BYTES = 8 + 4 * PARAM_COUNT


@dataclass
class ConfigSnapshot:
    """参数快照（READ / WRITE / RESET 的响应形状相同）。"""
    revision: int = 0
    dirty: int = 0
    which: int = CONFIG_WHICH_ACTIVE
    values: Tuple[int, ...] = ()
    slots: Tuple[str, ...] = PARAM_SLOTS

    def as_dict(self) -> dict:
        if len(self.slots) != len(self.values):
            raise ValueError("参数名字与数值数量不匹配")
        return dict(zip(self.slots, self.values))


def encode_config_read(which: int = CONFIG_WHICH_ACTIVE) -> bytes:
    return struct.pack("<BBBB", which & 0xFF, 0, 0, 0)


def encode_config_write(values, slots=PARAM_SLOTS) -> bytes:
    """提交**完整候选**：设备侧要求个数正好等于 PARAM_COUNT，缺一项就整份拒绝。"""
    values = tuple(values)
    count = len(slots)
    if not 1 <= count <= 255 or len(values) != count:
        raise ValueError(f"参数候选必须正好 {count} 项，收到 {len(values)} 项")
    if any(type(v) is not int or not 0 <= v <= 0xFFFFFFFF for v in values):
        raise ValueError("参数值必须是 uint32 整数")
    return struct.pack("<BBBB", count, 0, 0, 0) + b"".join(
        struct.pack("<I", v) for v in values)


def decode_config_snapshot(payload: bytes, slots=PARAM_SLOTS) -> ConfigSnapshot:
    minimum = 8 + 4 * len(slots)
    if len(payload) != minimum:
        raise ValueError(f"参数快照必须为 {minimum} 字节，收到 {len(payload)} 字节；请核对所选项目")
    revision, dirty, which, count = struct.unpack_from("<IBBB", payload, 0)
    if count != len(slots) or dirty not in (0, 1) or which not in (0, 1) or payload[7]:
        raise ValueError("参数数量或快照字段与当前项目不匹配")
    values = tuple(struct.unpack_from("<I", payload, 8 + i * 4)[0] for i in range(count))
    return ConfigSnapshot(revision=revision, dirty=dirty, which=which, values=values, slots=tuple(slots))


def param_spec_text(name: str, param_info: dict) -> str:
    title, low, high = param_info.get(name, (name, 0, 0xFFFFFFFF))
    return f"{title}（{low}..{high}）"


# ---------------------------------------------------------------- IMU 与姿态读回（0x44 / 0x45）

# 0x44 的三种 op（固件 ProtoImu_*）：读样本 / 重新标定陀螺零偏 / 只读资源监视。
IMU_OP_READ = 0
IMU_OP_CALIBRATE = 1
IMU_OP_MONITOR = 2

# 0x45 的两种 op：读姿态快照 / 跑估计器自检（自检会阻塞链路数毫秒，只给台架用）。
ATTITUDE_OP_READ = 0
ATTITUDE_OP_SELFTEST = 2


@dataclass
class ImuSnapshot:
    """0x44 op=0 响应（108B）。偏移见固件 imu_messages.h，槽位顺序即协议。

    陀螺段 0..55 与 P7.1 逐字节一致；加计与温度是 P7.2 追加在 56 之后的。
    没有另开消息号，是因为它们本来就是同一份 IMU 快照的字段：一次读回
    比发两条命令再拼接更不容易出现时间错配。
    """
    gyro_rad_s: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    gyro_bias_rad_s: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    sample_timestamp_us: int = 0
    sample_interval_us: int = 0
    drdy_isr_count: int = 0
    sample_count: int = 0
    read_failures: int = 0
    missed_count: int = 0
    notifications: int = 0
    calibrated: int = 0
    chip_ok: int = 0
    last_chip_id: int = 0
    calibration_state: int = 0
    acc_mps2: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    acc_timestamp_us: int = 0
    acc_interval_us: int = 0
    acc_drdy_isr_count: int = 0
    acc_sample_count: int = 0
    acc_missed_count: int = 0
    acc_read_failures: int = 0
    temperature_c: float = 0.0
    temperature_samples: int = 0
    temperature_read_failures: int = 0
    accel_chip_ok: int = 0
    accel_last_chip_id: int = 0
    acc_valid: int = 0
    temperature_valid: int = 0


@dataclass
class ImuMonitor:
    """0x44 op=2 响应（24B）：任务栈水位与单次采样耗时。

    和样本快照**故意分开**：这是"资源证据"不是样本，混进 108B 会挤爆 UART 帧预算
    （TX 队列项 128 - 16 帧头 - 2 CRC = 110），也会让"样本"这个语义变脏。
    max 会被更高优先级任务的抢占污染，p95 才是尾部典型值。
    """
    imu_task_stack_free_words: int = 0
    gyro_exec_us_max: int = 0
    accel_exec_us_max: int = 0
    exec_sample_count: int = 0
    gyro_exec_us_p50: int = 0
    gyro_exec_us_p95: int = 0
    accel_exec_us_p50: int = 0
    accel_exec_us_p95: int = 0


@dataclass
class AttitudeSnapshot:
    """0x45 op=0 响应（52B）。quaternion 是 body -> world；yaw 无绝对基准。"""
    quat_wxyz: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    euler_rad: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    sample_ts_us: int = 0
    age_us: int = 0
    hard_resets: int = 0
    updates: int = 0
    coalesced: int = 0
    estimator: int = 0
    flags: int = 0
    aligned: int = 0


@dataclass
class AttitudeSelfTest:
    """0x45 op=2 响应（48B）：同一输入的两次运行结果，必须逐位相同。"""
    check_mask: int = 0
    hard_resets: int = 0
    updates: int = 0
    quat_a: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    quat_b: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)


def encode_imu_request(op: int = IMU_OP_READ) -> bytes:
    """0x44 请求 payload（4B）：u8 op + 保留 3B。"""
    return struct.pack("<BBBB", op & 0xFF, 0, 0, 0)


def encode_attitude_request(op: int = ATTITUDE_OP_READ) -> bytes:
    """0x45 请求 payload（4B）：u8 op + 保留 3B。"""
    return struct.pack("<BBBB", op & 0xFF, 0, 0, 0)


def encode_imu_snapshot(snapshot: ImuSnapshot) -> bytes:
    """编码成 108B payload。只有 --selfcheck 的固定向量断言用它（设备侧真源是固件编码器）。"""
    body = bytearray(IMU_SNAPSHOT_BYTES)
    struct.pack_into("<3f", body, 0, *snapshot.gyro_rad_s)
    struct.pack_into("<3f", body, 12, *snapshot.gyro_bias_rad_s)
    struct.pack_into("<7I", body, 24,
                     snapshot.sample_timestamp_us & 0xFFFFFFFF,
                     snapshot.sample_interval_us & 0xFFFFFFFF,
                     snapshot.drdy_isr_count & 0xFFFFFFFF,
                     snapshot.sample_count & 0xFFFFFFFF,
                     snapshot.read_failures & 0xFFFFFFFF,
                     snapshot.missed_count & 0xFFFFFFFF,
                     snapshot.notifications & 0xFFFFFFFF)
    body[52] = snapshot.calibrated & 0xFF
    body[53] = snapshot.chip_ok & 0xFF
    body[54] = snapshot.last_chip_id & 0xFF
    body[55] = snapshot.calibration_state & 0xFF
    struct.pack_into("<3f", body, 56, *snapshot.acc_mps2)
    struct.pack_into("<6I", body, 68,
                     snapshot.acc_timestamp_us & 0xFFFFFFFF,
                     snapshot.acc_interval_us & 0xFFFFFFFF,
                     snapshot.acc_drdy_isr_count & 0xFFFFFFFF,
                     snapshot.acc_sample_count & 0xFFFFFFFF,
                     snapshot.acc_missed_count & 0xFFFFFFFF,
                     snapshot.acc_read_failures & 0xFFFFFFFF)
    struct.pack_into("<f", body, 92, snapshot.temperature_c)
    struct.pack_into("<2I", body, 96,
                     snapshot.temperature_samples & 0xFFFFFFFF,
                     snapshot.temperature_read_failures & 0xFFFFFFFF)
    body[104] = snapshot.accel_chip_ok & 0xFF
    body[105] = snapshot.accel_last_chip_id & 0xFF
    body[106] = snapshot.acc_valid & 0xFF
    body[107] = snapshot.temperature_valid & 0xFF
    return bytes(body)


def encode_imu_monitor(monitor: ImuMonitor) -> bytes:
    """编码成 24B payload。reserved 两侧都恒为 0，占用偏移 6..7 与 20..23。"""
    body = bytearray(IMU_MONITOR_BYTES)
    struct.pack_into("<3H", body, 0, monitor.imu_task_stack_free_words & 0xFFFF,
                     monitor.gyro_exec_us_max & 0xFFFF, monitor.accel_exec_us_max & 0xFFFF)
    struct.pack_into("<I", body, 8, monitor.exec_sample_count & 0xFFFFFFFF)
    struct.pack_into("<4H", body, 12, monitor.gyro_exec_us_p50 & 0xFFFF,
                     monitor.gyro_exec_us_p95 & 0xFFFF,
                     monitor.accel_exec_us_p50 & 0xFFFF,
                     monitor.accel_exec_us_p95 & 0xFFFF)
    return bytes(body)


def encode_attitude_snapshot(snapshot: AttitudeSnapshot) -> bytes:
    """编码成 52B payload。"""
    body = bytearray(ATTITUDE_SNAPSHOT_BYTES)
    struct.pack_into("<4f", body, 0, *snapshot.quat_wxyz)
    struct.pack_into("<3f", body, 16, *snapshot.euler_rad)
    struct.pack_into("<5I", body, 28,
                     snapshot.sample_ts_us & 0xFFFFFFFF,
                     snapshot.age_us & 0xFFFFFFFF,
                     snapshot.hard_resets & 0xFFFFFFFF,
                     snapshot.updates & 0xFFFFFFFF,
                     snapshot.coalesced & 0xFFFFFFFF)
    body[48] = snapshot.estimator & 0xFF
    body[49] = snapshot.flags & 0xFF
    body[50] = snapshot.aligned & 0xFF
    return bytes(body)


def encode_attitude_selftest(result: AttitudeSelfTest) -> bytes:
    """编码成 48B payload。+12 的 u32 保留位两侧都恒为 0。"""
    body = bytearray(ATTITUDE_SELFTEST_BYTES)
    struct.pack_into("<3I", body, 0, result.check_mask & 0xFFFFFFFF,
                     result.hard_resets & 0xFFFFFFFF, result.updates & 0xFFFFFFFF)
    struct.pack_into("<4f", body, 16, *result.quat_a)
    struct.pack_into("<4f", body, 32, *result.quat_b)
    return bytes(body)


def decode_imu_snapshot(payload: bytes) -> ImuSnapshot:
    """解码 0x44 op=0。字段以后追加时长度会变大：按实际长度取值，缺的保持默认。"""
    if len(payload) < IMU_SNAPSHOT_BYTES:
        raise ValueError(f"IMU 快照至少 {IMU_SNAPSHOT_BYTES} 字节，收到 {len(payload)} 字节")
    snapshot = ImuSnapshot()
    snapshot.gyro_rad_s = struct.unpack_from("<3f", payload, 0)
    snapshot.gyro_bias_rad_s = struct.unpack_from("<3f", payload, 12)
    (snapshot.sample_timestamp_us, snapshot.sample_interval_us, snapshot.drdy_isr_count,
     snapshot.sample_count, snapshot.read_failures, snapshot.missed_count,
     snapshot.notifications) = struct.unpack_from("<7I", payload, 24)
    (snapshot.calibrated, snapshot.chip_ok, snapshot.last_chip_id,
     snapshot.calibration_state) = struct.unpack_from("<4B", payload, 52)
    snapshot.acc_mps2 = struct.unpack_from("<3f", payload, 56)
    (snapshot.acc_timestamp_us, snapshot.acc_interval_us, snapshot.acc_drdy_isr_count,
     snapshot.acc_sample_count, snapshot.acc_missed_count,
     snapshot.acc_read_failures) = struct.unpack_from("<6I", payload, 68)
    snapshot.temperature_c = struct.unpack_from("<f", payload, 92)[0]
    (snapshot.temperature_samples,
     snapshot.temperature_read_failures) = struct.unpack_from("<2I", payload, 96)
    (snapshot.accel_chip_ok, snapshot.accel_last_chip_id, snapshot.acc_valid,
     snapshot.temperature_valid) = struct.unpack_from("<4B", payload, 104)
    return snapshot


def decode_imu_monitor(payload: bytes) -> ImuMonitor:
    """解码 0x44 op=2。"""
    if len(payload) < IMU_MONITOR_BYTES:
        raise ValueError(f"IMU 监视快照至少 {IMU_MONITOR_BYTES} 字节，"
                         f"收到 {len(payload)} 字节")
    monitor = ImuMonitor()
    (monitor.imu_task_stack_free_words, monitor.gyro_exec_us_max,
     monitor.accel_exec_us_max) = struct.unpack_from("<3H", payload, 0)
    monitor.exec_sample_count = struct.unpack_from("<I", payload, 8)[0]
    (monitor.gyro_exec_us_p50, monitor.gyro_exec_us_p95, monitor.accel_exec_us_p50,
     monitor.accel_exec_us_p95) = struct.unpack_from("<4H", payload, 12)
    return monitor


def decode_attitude_snapshot(payload: bytes) -> AttitudeSnapshot:
    """解码 0x45 op=0。"""
    if len(payload) < ATTITUDE_SNAPSHOT_BYTES:
        raise ValueError(f"姿态快照至少 {ATTITUDE_SNAPSHOT_BYTES} 字节，"
                         f"收到 {len(payload)} 字节")
    snapshot = AttitudeSnapshot()
    snapshot.quat_wxyz = struct.unpack_from("<4f", payload, 0)
    snapshot.euler_rad = struct.unpack_from("<3f", payload, 16)
    (snapshot.sample_ts_us, snapshot.age_us, snapshot.hard_resets, snapshot.updates,
     snapshot.coalesced) = struct.unpack_from("<5I", payload, 28)
    (snapshot.estimator, snapshot.flags,
     snapshot.aligned) = struct.unpack_from("<3B", payload, 48)
    return snapshot


def decode_attitude_selftest(payload: bytes) -> AttitudeSelfTest:
    """解码 0x45 op=2。quat_a 与 quat_b 逐位相同才算估计器可重放。"""
    if len(payload) < ATTITUDE_SELFTEST_BYTES:
        raise ValueError(f"姿态自检结果至少 {ATTITUDE_SELFTEST_BYTES} 字节，"
                         f"收到 {len(payload)} 字节")
    result = AttitudeSelfTest()
    (result.check_mask, result.hard_resets,
     result.updates) = struct.unpack_from("<3I", payload, 0)
    result.quat_a = struct.unpack_from("<4f", payload, 16)
    result.quat_b = struct.unpack_from("<4f", payload, 32)
    return result


# ---------------------------------------------------------------- 自检

def selfcheck() -> List[str]:
    """返回失败项列表；空列表表示全部通过。供 CLI --selfcheck 使用。"""
    problems = []

    v = crc16_ccitt(b"123456789")
    if v != 0x29B1:
        problems.append(f"CRC-16/CCITT-FALSE 检查值不符：0x{v:04X} != 0x29B1")

    v = crc32_iso_hdlc(b"123456789")
    if v != 0xCBF43926:
        problems.append(f"CRC-32/ISO-HDLC 检查值不符：0x{v:08X} != 0xCBF43926")

    # payload 长度必须与固件各 *_messages.h 的声明一致
    # （曾经把 IMAGE_BEGIN 写成 18：上位机发 20 字节、BL 按 18 校验，整个升级被拒）
    for name, got, want in (
        ("IMAGE_BEGIN", len(encode_image_begin(0, 4096, 0x11223344, 7)), IMAGE_BEGIN_BYTES),
        ("IMAGE_END", len(encode_image_end(4096, 0x11223344)), IMAGE_END_BYTES),
    ):
        if got != want:
            problems.append(f"{name} payload 实际 {got} 字节，与声明的 {want} 不一致")

    # PING / SESSION_FAILED 只有设备->上位机方向、没有编码函数：
    # 用声明长度喂给对应解码函数，长度不符时 struct.unpack 会抛异常。
    for name, want, decode in (
        ("PING", PING_BYTES, decode_capability),
        ("SESSION_FAILED", SESSION_FAILED_BYTES, decode_session_failed),
    ):
        try:
            decode(bytes(want))
        except struct.error:
            problems.append(f"{name} payload 声明 {want} 字节，与解码函数消费的长度不一致")

    # 固定线格式向量：与固件 protocol_ids.h 记录的线上字节逐字节对照
    built = build_frame(MSG_PING, 0x1234)
    if built != VECTOR_PING_REQUEST:
        problems.append(f"PING 请求与固定向量不符：{built.hex().upper()}")

    parser = FrameParser()
    parsed = None
    for byte in VECTOR_PING_RESPONSE:
        parsed = parser.push(byte)
        if parsed is not None:
            break
    expect_payload = struct.pack("<HH", PROTO_VERSION, OTA_BLOCK_BYTES)
    if parsed is None or (parsed.msg_id, parsed.status, parsed.seq, parsed.payload) != (
            response_id(MSG_PING), ST_OK, 0x1234, expect_payload):
        problems.append(f"PING 响应向量解析不符：{parsed!r}")

    # 帧往返
    payload = bytes(range(18))
    raw = build_frame(MSG_IMAGE_BEGIN, 0x1234, op_id=7, value=0x11223344, payload=payload)
    parser = FrameParser()
    got = None
    for b in raw:
        got = parser.push(b)
        if got is not None:
            break
    if got is None:
        problems.append("帧往返失败：解析器未产出完整帧")
    else:
        if (got.msg_id, got.seq, got.op_id, got.value, got.payload) != (
                MSG_IMAGE_BEGIN, 0x1234, 7, 0x11223344, payload):
            problems.append(f"帧往返字段不一致：{got}")

    # 坏 CRC 必须被丢弃
    bad = bytearray(raw)
    bad[-1] ^= 0xFF
    parser = FrameParser()
    out = [parser.push(b) for b in bad]
    if any(f is not None for f in out):
        problems.append("坏 CRC 帧未被丢弃")

    # 前置噪声后仍能对齐
    parser = FrameParser()
    got = None
    for b in b"\x00\x01\x02" + raw:
        got = parser.push(b)
        if got is not None:
            break
    if got is None or got.msg_id != MSG_IMAGE_BEGIN:
        problems.append("前置噪声后未能重新对齐")

    # 状态快照：字段偏移是这阶段新增的跨语言约定，用构造向量逐字节钉住。
    # 数值与固件 protocol_ids.h 末尾记录的向量完全一致；改动字段顺序/偏移必须同步三处。
    synthetic = StatusSnapshot(
        uptime_ms=1000,
        phase=1, control_output_allowed=1, lifecycle_valid=1,
        tick_periods_run=1000, tick_missed_periods=0,
        tick_max_exec_us=250, tick_max_release_latency_us=80,
        rx_bytes=4096, rx_lost_bytes=0, frames_ok=100,
        crc_errors=1, length_errors=2, frame_timeouts=0,
        unknown_msg_id=3, tx_sent=99, tx_dropped=0,
        can2_rx_frames=10, can2_tx_sent=10, can2_rx_overrun=0,
        stack_free_words=(100, 110, 90, 95),
    )
    encoded = encode_status(synthetic)
    if len(encoded) != STATUS_SNAPSHOT_BYTES:
        problems.append(f"状态快照编码 {len(encoded)} 字节，与声明的 {STATUS_SNAPSHOT_BYTES} 不一致")
    if build_frame(MSG_STATUS_QUERY, 0x1234) != VECTOR_STATUS_REQUEST:
        problems.append(f"STATUS_QUERY 请求与固定向量不符："
                        f"{build_frame(MSG_STATUS_QUERY, 0x1234).hex().upper()}")
    if encoded != VECTOR_STATUS_RESPONSE[16:-2]:
        problems.append(f"状态快照 payload 与固定向量不符：{encoded.hex().upper()}")

    parser = FrameParser()
    parsed = None
    for byte in VECTOR_STATUS_RESPONSE:
        parsed = parser.push(byte)
        if parsed is not None:
            break
    if parsed is None or parsed.msg_id != response_id(MSG_STATUS_QUERY) or parsed.status != ST_OK:
        problems.append(f"STATUS_QUERY 响应向量解析不符：{parsed!r}")
    elif decode_status(parsed.payload) != synthetic:
        problems.append(f"状态快照解码与构造值不一致：{decode_status(parsed.payload)!r}")

    # 调参消息：两条请求向量 + 一条快照响应向量，逐字节对齐
    got = build_frame(MSG_CONFIG_READ, 0x1234, payload=encode_config_read(CONFIG_WHICH_DEFAULTS))
    if got != VECTOR_CONFIG_READ_REQUEST:
        problems.append(f"CONFIG_READ 请求与固定向量不符：{got.hex().upper()}")

    got = build_frame(MSG_CONFIG_WRITE, 0x1234, payload=encode_config_write((1000, 25)))
    if got != VECTOR_CONFIG_WRITE_REQUEST:
        problems.append(f"CONFIG_WRITE 请求与固定向量不符：{got.hex().upper()}")

    parser = FrameParser()
    parsed = None
    for byte in VECTOR_CONFIG_SNAPSHOT_RESPONSE:
        parsed = parser.push(byte)
        if parsed is not None:
            break
    if parsed is None or parsed.msg_id != response_id(MSG_CONFIG_READ) or parsed.status != ST_OK:
        problems.append(f"CONFIG 快照响应向量解析不符：{parsed!r}")
    else:
        snapshot = decode_config_snapshot(parsed.payload)
        if (snapshot.revision, snapshot.dirty, snapshot.which, snapshot.values) != (3, 1, 0, (1000, 25)):
            problems.append(f"CONFIG 快照解码不符：{snapshot!r}")

    # IMU / 姿态（0x44 / 0x45）：先钉住"声明的长度"与编解码函数实际消费的长度一致
    # （与上面 IMAGE_BEGIN 那条同一个用意：曾经把 payload 长度写错，整个升级被拒）
    for name, got, want in (
        ("IMU_REQUEST", len(encode_imu_request(IMU_OP_MONITOR)), IMU_QUERY_BYTES),
        ("IMU_SNAPSHOT", len(encode_imu_snapshot(ImuSnapshot())), IMU_SNAPSHOT_BYTES),
        ("IMU_MONITOR", len(encode_imu_monitor(ImuMonitor())), IMU_MONITOR_BYTES),
        ("ATTITUDE_REQUEST", len(encode_attitude_request(ATTITUDE_OP_SELFTEST)),
         ATTITUDE_QUERY_BYTES),
        ("ATTITUDE_SNAPSHOT", len(encode_attitude_snapshot(AttitudeSnapshot())),
         ATTITUDE_SNAPSHOT_BYTES),
        ("ATTITUDE_SELFTEST", len(encode_attitude_selftest(AttitudeSelfTest())),
         ATTITUDE_SELFTEST_BYTES),
    ):
        if got != want:
            problems.append(f"{name} payload 实际 {got} 字节，与声明的 {want} 不一致")

    # 请求向量（构造）：钉住 4 字节 op payload 的形状——op 在 +0、其余三位恒 0。
    # 中间那条用 op=2 而不是 op=0，因为全零 payload 看不出"op 写在哪一位"。
    for name, got, want in (
        ("IMU_READ", build_frame(MSG_IMU_QUERY, 0x1234,
                                  payload=encode_imu_request(IMU_OP_READ)),
         VECTOR_IMU_READ_REQUEST),
        ("IMU_MONITOR", build_frame(MSG_IMU_QUERY, 0x1234,
                                     payload=encode_imu_request(IMU_OP_MONITOR)),
         VECTOR_IMU_MONITOR_REQUEST),
        ("ATTITUDE_READ", build_frame(MSG_ATTITUDE_QUERY, 0x1234,
                                      payload=encode_attitude_request(ATTITUDE_OP_READ)),
         VECTOR_ATTITUDE_READ_REQUEST),
        ("ATTITUDE_SELFTEST", build_frame(MSG_ATTITUDE_QUERY, 0x1234,
                                          payload=encode_attitude_request(ATTITUDE_OP_SELFTEST)),
         VECTOR_ATTITUDE_SELFTEST_REQUEST),
    ):
        if got != want:
            problems.append(f"{name} 请求与固定向量不符：{got.hex().upper()}")

    # 响应向量（真机捕获）：解码后再编码必须逐字节还原。它钉住的是帧头布局、payload 长度、
    # 保留位恒为 0、浮点字节序，以及本端的 CRC16 实现。
    # 它**钉不住"字段落在哪个偏移"**：从错误的偏移读出来、再写回同一个错误的偏移，往返照样成立。
    # 所以后面还有一段语义抽查，两者互补（缺了抽查，这段就只是"编解码互逆"的自证）。
    for name, vector, decode, encode in (
        ("IMU_SNAPSHOT", VECTOR_IMU_SNAPSHOT, decode_imu_snapshot, encode_imu_snapshot),
        ("IMU_MONITOR", VECTOR_IMU_MONITOR, decode_imu_monitor, encode_imu_monitor),
        ("ATTITUDE_SNAPSHOT", VECTOR_ATTITUDE_SNAPSHOT, decode_attitude_snapshot,
         encode_attitude_snapshot),
        ("ATTITUDE_SELFTEST", VECTOR_ATTITUDE_SELFTEST, decode_attitude_selftest,
         encode_attitude_selftest),
    ):
        parser = FrameParser()
        parsed = None
        for byte in vector:
            parsed = parser.push(byte)
            if parsed is not None:
                break
        if parsed is None or parsed.status != ST_OK:
            problems.append(f"{name} 固定向量未能解出成功响应：{parsed!r}")
            continue
        try:
            rebuilt = build_frame(parsed.msg_id, parsed.seq, op_id=parsed.op_id,
                                  value=parsed.value, payload=encode(decode(parsed.payload)),
                                  status=parsed.status)
        except (ValueError, struct.error) as exc:
            problems.append(f"{name} 固定向量解码失败：{exc}")
            continue
        if rebuilt != vector:
            problems.append(f"{name} 固定向量往返不一致：{rebuilt.hex().upper()}")

    # 语义抽查：真机捕获向量里几个"只有在偏移正确时才成立"的值。
    # 负向对照表明这段不是空转：改坏 108B 向量的 +54（芯片 ID）、48B 向量的 +0（check_mask），
    # 下面就会分别报出不符。
    def parse_first_frame(vector):
        parser = FrameParser()
        for byte in vector:
            frame = parser.push(byte)
            if frame is not None:
                return frame
        return None

    try:
        captured_imu = decode_imu_snapshot(parse_first_frame(VECTOR_IMU_SNAPSHOT).payload)
        captured_monitor = decode_imu_monitor(parse_first_frame(VECTOR_IMU_MONITOR).payload)
        captured_attitude = decode_attitude_snapshot(
            parse_first_frame(VECTOR_ATTITUDE_SNAPSHOT).payload)
        captured_selftest = decode_attitude_selftest(
            parse_first_frame(VECTOR_ATTITUDE_SELFTEST).payload)
    except (AttributeError, ValueError, struct.error) as exc:
        problems.append(f"真机捕获向量解码失败：{exc}")
    else:
        for name, got, want in (
            ("陀螺快照 last_chip_id", captured_imu.last_chip_id, 0x0F),
            ("陀螺快照 accel_last_chip_id", captured_imu.accel_last_chip_id, 0x1E),
            ("陀螺快照 calibrated", captured_imu.calibrated, 1),
            ("陀螺快照 acc_valid", captured_imu.acc_valid, 1),
            ("陀螺快照 temperature_valid", captured_imu.temperature_valid, 1),
            ("陀螺快照 temperature_c", captured_imu.temperature_c, 32.0),
            ("IMU 监视栈水位", captured_monitor.imu_task_stack_free_words, 406),
            ("姿态 estimator", captured_attitude.estimator, 0),
            ("姿态 flags", captured_attitude.flags, 0x01),
            ("姿态 aligned", captured_attitude.aligned, 1),
            ("自检 check_mask", captured_selftest.check_mask, 0x7F),
        ):
            if got != want:
                problems.append(f"{name} 抽查不符：{got!r} != {want!r}")
        # 把 56..67 钉成"三个加速度分量"：错位时模长会明显偏离重力
        acc_norm = sum(value * value for value in captured_imu.acc_mps2) ** 0.5
        if not 9.5 <= acc_norm <= 9.8:
            problems.append(f"陀螺快照 |acc| 抽查不符：{acc_norm:.5f}")
        quat_norm = sum(value * value for value in captured_attitude.quat_wxyz) ** 0.5
        if abs(quat_norm - 1.0) > 1e-3:
            problems.append(f"姿态快照四元数模长不为 1：{quat_norm:.6f}")
        if captured_selftest.quat_a != captured_selftest.quat_b:
            problems.append("自检 quat_a 与 quat_b 不是逐位相同")

    return problems
