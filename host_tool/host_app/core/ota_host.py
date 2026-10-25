"""
ota_host.py — OTA 应用服务（与 GUI 无关）。

把"升级一次固件"写成显式状态机，通过传输层接口收发，通过回调上报进度：

    探测设备 -> 进入 Bootloader -> SESSION_START -> IMAGE_BEGIN(设备擦除)
      -> IMAGE_DATA x N（锁步）-> IMAGE_END（整镜像校验）-> 设备跳转 APP

时序契约：success 那次 IMAGE_END 响应发出后，设备立即清理并跳转 APP
（原本的 500ms 绿灯常亮等待已于 2026-09-15 取消，成功提示改由 APP 启动灯型承担）；
APP 自身启动仍要一点时间。因此 upgrade() 返回后若立刻探测，必须容忍约 0.5~1s 的静默
并重试，不能把一次无响应当作失败。

错误分类（与固件 protocol_ids.h 的状态码一一对应）：
  可重试  帧无响应 / ERR_CRC16            -> 重发同一帧
  需回退  ERR_OFFSET / ERR_CONFLICT       -> 从设备给出的期望偏移续传
  块可重试 ERR_PROGRAM                    -> 重发该块；超预算后由上层重开会话
  终局失败 SESSION_FAILED（设备主动通知）  -> 本次会话结束；设备原地等待，重新运行即可
                                            （不需要复位、不需要按键、不需要经过 APP）
"""

import time
from typing import Callable, Optional, Tuple

from host_app.core.protocol import (
    MSG_ABORT, MSG_ENTER_UPGRADE, MSG_IMAGE_BEGIN, MSG_IMAGE_DATA, MSG_IMAGE_END,
    MSG_CONFIG_READ, MSG_CONFIG_RESET, MSG_CONFIG_WRITE, MSG_IMU_QUERY,
    MSG_PING, MSG_SESSION_FAILED, MSG_SESSION_START, MSG_STATUS_QUERY,
    OTA_BLOCK_BYTES, PROTO_VERSION, CONFIG_WHICH_ACTIVE, ConfigSnapshot,
    IMU_OP_CALIBRATE, IMU_OP_READ, ImuSnapshot,
    ST_ERR_CONFLICT, ST_ERR_CRC16, ST_ERR_CRC32, ST_ERR_OFFSET, ST_ERR_PROGRAM,
    ST_ERR_STATE,
    ST_OK, TIMEOUT_ERASE, TIMEOUT_HOST, Frame, FrameParser, StatusSnapshot, build_frame,
    decode_capability, decode_config_snapshot, decode_imu_snapshot, decode_session_failed, decode_status,
    encode_config_read, encode_config_write, encode_image_begin, encode_image_end, encode_imu_request,
    is_response, prepare_image, status_short,
)
from host_app.core.serial_transport import TransportTimeout


class OtaError(Exception):
    """OTA 失败。status/value 来自设备（若适用）。"""

    def __init__(self, message: str, status: Optional[int] = None,
                 value: Optional[int] = None):
        super().__init__(message)
        self.status = status
        self.value = value


class OtaSessionFailed(OtaError):
    """设备主动报告本轮会话失败（BLError 等）。设备仍在 Bootloader 原地等待。"""


class OtaRetryable(OtaError):
    """本轮可重来：重新 IMAGE_BEGIN 即可（设备会重擦重传）。"""


class OtaCancelled(OtaError):
    """用户主动取消操作。"""


class OtaHost:
    def __init__(self, transport, log: Callable[[str], None] = None,
                 progress: Callable[[int, int], None] = None,
                 frame_retries: int = 5, session_restarts: int = 0,
                 block_bytes: int = OTA_BLOCK_BYTES,
                 host_timeout: float = TIMEOUT_HOST,
                 erase_timeout: float = TIMEOUT_ERASE,
                 cancel_check: Callable[[], bool] = None, connection=None, param_slots=None):
        self._t = transport
        self._connection = connection
        self._log = log or (lambda msg: None)
        self._progress = progress or (lambda done, total: None)
        self._frame_retries = frame_retries
        self._session_restarts = session_restarts
        self._block = block_bytes
        self._host_timeout = host_timeout
        self._erase_timeout = erase_timeout
        self._cancel_check = cancel_check or (lambda: False)
        self._parser = FrameParser()
        self._seq = 0
        self.frame_retries_used = 0
        from host_app.core.protocol import PARAM_SLOTS
        self.param_slots = tuple(PARAM_SLOTS if param_slots is None else param_slots)

    def _check_cancel(self):
        if self._cancel_check():
            raise OtaCancelled("操作已由用户取消")

    def _sleep(self, seconds: float):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self._check_cancel()
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))

    # ------------------------------------------------------------------ 底层

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFF
        return self._seq

    def _recv_frame(self, timeout: float) -> Optional[Frame]:
        deadline = time.monotonic() + timeout
        while True:
            self._check_cancel()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            try:
                byte = self._t.read_exact(1, min(remaining, 0.2))
            except TransportTimeout:
                continue
            frame = self._parser.push(byte[0])
            if frame is not None:
                return frame

    def _request(self, request_msg_id: int, payload: bytes = b"", op_id: int = 0,
                 value: int = 0, timeout: float = TIMEOUT_HOST) -> Optional[Frame]:
        """发一帧并等它的响应；期间收到 SESSION_FAILED 立即抛终局失败。"""
        self._check_cancel()
        if self._connection is not None:
            frame = self._connection.request(request_msg_id, payload, op_id, value,
                                             timeout, self._check_cancel)
            self._raise_if_session_failed(frame)
            return frame
        request_seq = self._next_seq()
        self._t.send(build_frame(request_msg_id, request_seq, op_id, value, payload))

        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            frame = self._recv_frame(remaining)
            if frame is None:
                return None
            self._raise_if_session_failed(frame)
            if (is_response(frame.msg_id) and frame.is_response_to(request_msg_id)
                    and frame.seq == request_seq):
                return frame
            if is_response(frame.msg_id) and frame.is_response_to(request_msg_id):
                self._log(
                    f"忽略同类型旧响应：请求序号 {request_seq}，响应序号 {frame.seq}，"
                    f"状态 {status_short(frame.status)}")
            # 其它帧或旧序号响应：忽略，继续等本次请求

    @staticmethod
    def _raise_if_session_failed(frame):
        if frame is None or frame.msg_id != MSG_SESSION_FAILED:
            return
        reason, detail = (decode_session_failed(frame.payload)
                          if len(frame.payload) >= 8 else (frame.status, 0))
        text = f"设备报告本轮失败：{status_short(reason)}"
        if detail:
            text += f"（相关值 0x{detail:08X}）"
        raise OtaSessionFailed(text, reason, detail)

    def _request_retry(self, request_msg_id: int, payload: bytes = b"", op_id: int = 0,
                       value: int = 0, timeout: float = TIMEOUT_HOST,
                       what: str = "") -> Optional[Frame]:
        """控制帧专用：响应丢失或被噪声破坏（CRC16 错）时重发同一请求。
        这些请求都是幂等的，重发安全（IMAGE_BEGIN 会重新擦除，IMAGE_END 会重新校验）。"""
        label = what or f"消息 0x{request_msg_id:02X}"
        attempts = 0
        while True:
            self._check_cancel()
            frame = self._request(request_msg_id, payload, op_id, value, timeout)
            if frame is not None and frame.status != ST_ERR_CRC16:
                return frame
            attempts += 1
            self.frame_retries_used += 1
            if attempts > self._frame_retries:
                return None
            self._log(f"{label} 无有效响应，重发（{attempts}/{self._frame_retries}）")

    def _drain(self, timeout: float = 0.3):
        if self._connection is not None:
            # 持续接收层只把响应交给当前请求，未请求时的旧帧不会进入下一轮。
            self._check_cancel()
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._recv_frame(0.05)

    # ------------------------------------------------------------------ 命令

    def ping(self, timeout: float = None) -> Optional[Tuple[int, int]]:
        """探测：返回 (协议版本, 数据块上限)，无响应返回 None。
        Bootloader 与 APP 都会回应，因此它只能证明"设备讲这套协议"。"""
        frame = self._request(MSG_PING, timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK or len(frame.payload) < 4:
            return None
        return decode_capability(frame.payload)

    def status(self, timeout: float = None) -> Optional[StatusSnapshot]:
        """读取状态快照（调参/状态段）。

        这是 APP 独有的消息号：Bootloader 回 ERR_MSG_ID，所以它同时能区分设备在哪一侧。
        返回 None 表示未响应或 payload 长度不符（不猜字段，宁可报告失败）。"""
        frame = self._request(MSG_STATUS_QUERY,
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK:
            return None
        try:
            return decode_status(frame.payload)
        except ValueError as exc:
            self._log(f"状态快照长度不符：{exc}")
            return None

    def imu_read(self, timeout: float = None) -> Optional[ImuSnapshot]:
        """读取当前 IMU 快照；Bootloader 不实现 0x44，因此会返回 None。"""
        frame = self._request(MSG_IMU_QUERY, payload=encode_imu_request(IMU_OP_READ),
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK:
            return None
        try:
            return decode_imu_snapshot(frame.payload)
        except ValueError as exc:
            self._log(f"IMU 快照长度不符：{exc}")
            return None

    def imu_calibrate(self, timeout: float = None) -> Optional[ImuSnapshot]:
        """请求一次 RAM 陀螺零偏校准；响应只表示请求已接收，完成状态需继续 imu_read。"""
        frame = self._request(MSG_IMU_QUERY, payload=encode_imu_request(IMU_OP_CALIBRATE),
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK:
            return None
        try:
            return decode_imu_snapshot(frame.payload)
        except ValueError as exc:
            self._log(f"IMU 校准响应长度不符：{exc}")
            return None
    def config_read(self, which: int = CONFIG_WHICH_ACTIVE,
                    timeout: float = None) -> Optional[ConfigSnapshot]:
        """读参数快照：which=活动值或源码默认值。"""
        frame = self._request(MSG_CONFIG_READ, payload=encode_config_read(which),
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK:
            return None
        try:
            return decode_config_snapshot(frame.payload, self.param_slots)
        except ValueError as exc:
            self._log(f"参数快照长度不符：{exc}")
            return None

    def config_write(self, values, timeout: float = None):
        """提交完整候选。返回 (快照, 状态码, value 字段)。

        设备侧整份校验：任一项非法就不改任何参数，状态码 ERR_PARAM、value = 第一个非法槽位 + 1。
        被拒时返回的快照是**当前实际活动值**，调用方可以直接展示"没被改动"。"""
        frame = self._request(MSG_CONFIG_WRITE, payload=encode_config_write(values, self.param_slots),
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None:
            return None, None, None
        try:
            snapshot = decode_config_snapshot(frame.payload, self.param_slots)
        except ValueError as exc:
            self._log(f"参数快照长度不符：{exc}")
            snapshot = None
        return snapshot, frame.status, frame.value

    def config_reset(self, timeout: float = None) -> Optional[ConfigSnapshot]:
        """把源码默认值恢复到 RAM 活动值。"""
        frame = self._request(MSG_CONFIG_RESET,
                              timeout=self._host_timeout if timeout is None else timeout)
        if frame is None or frame.status != ST_OK:
            return None
        try:
            return decode_config_snapshot(frame.payload, self.param_slots)
        except ValueError as exc:
            self._log(f"参数快照长度不符：{exc}")
            return None

    def probe_state(self, timeout: float = 1.5) -> str:
        """用 SESSION_START 区分设备当前在哪一侧：
        Bootloader 回 OK；APP 回 ERR_STATE（它不处理 OTA 消息）。"""
        frame = self._request(MSG_SESSION_START, timeout=timeout)
        if frame is None:
            return "silent"
        if frame.status == ST_OK:
            return "bootloader"
        if frame.status == ST_ERR_STATE:
            return "app"
        return f"status:0x{frame.status:02X}"

    def enter_upgrade(self, timeout: float = TIMEOUT_HOST, tolerant: bool = False) -> bool:
        """请求 APP 进入升级：APP 回 OK 后复位，Bootloader 消费 Boot Request。

        tolerant=True 时把"收不到 OK"当作可接受结果继续：本链路上 18 字节的 OK 帧
        也可能被 CDC 吃掉尾部（见 SerialTransport.WRITE_CHUNK 的说明）；而且只要 APP
        执行了处理函数，复位就一定发生，OK 是否送达不影响结果。后续等待循环会用
        SESSION_START 自行确认设备是否已在 Bootloader。"""
        frame = self._request(MSG_ENTER_UPGRADE, timeout=timeout)
        if frame is None:
            if tolerant:
                return False
            raise OtaError("ENTER_UPGRADE 无响应：APP 未在运行，或串口/波特率不对")
        if frame.status != ST_OK:
            raise OtaError(f"ENTER_UPGRADE 被拒绝：{status_short(frame.status)}", frame.status)
        return True

    def ensure_bootloader(self, wait_timeout: float = 8.0,
                          allow_enter: bool = True) -> str:
        """确保设备处于等待升级状态，返回 'bootloader'。"""
        self._drain(0.2)   # 丢掉上一轮会话遗留的帧（设备在终局失败后会补发 SESSION_FAILED）
        state = self.probe_state()
        # 本链路偶发丢帧（含 22 字节的会话控制帧），首次探测无响应先重试几次再判定。
        for _ in range(5):
            if state != "silent":
                break
            self._sleep(0.3)
            state = self.probe_state()
        self._log(f"设备当前状态：{state}")

        if state == "silent":
            raise OtaError("设备无响应。请确认串口号与波特率；若在跑 APP 且收不到命令，"
                           "请上电时按住按键进入 Bootloader。")
        if state == "app":
            if not allow_enter:
                raise OtaError("设备在运行 APP，但已禁用自动请求进入升级（--no-enter）")
            self._log("发送 ENTER_UPGRADE：APP 将写 Boot Request 并复位")
            self.enter_upgrade(timeout=self._host_timeout, tolerant=True)
        elif state != "bootloader":
            self._log(f"未预期的探测结果（{state}），仍尝试等待 Bootloader 就绪")

        deadline = time.monotonic() + wait_timeout
        while time.monotonic() < deadline:
            frame = self._request(MSG_SESSION_START, timeout=1.0)
            if frame is not None and frame.status == ST_OK:
                if len(frame.payload) >= 4:
                    proto_ver, max_block = decode_capability(frame.payload)
                    self._log(f"Bootloader 就绪：协议版本 {proto_ver}，数据块上限 {max_block}")
                    if proto_ver != PROTO_VERSION:
                        raise OtaError(f"协议版本不匹配：设备 {proto_ver}，上位机 {PROTO_VERSION}")
                return "bootloader"
            self._sleep(0.3)
        raise OtaError("等待 Bootloader 就绪超时")

    # ------------------------------------------------------------------ 升级

    def upgrade(self, raw: bytes, profile: int = 0, version: int = 0,
                prepared: Optional[Tuple[bytes, int, int]] = None):
        # prepared 是上层已经算好的 (data, size, crc32)：GUI 需要在确认对话框里显示
        # 镜像大小和 CRC，重算一遍纯属浪费；传进来就直接复用。
        if prepared is None:
            data, size, crc = prepare_image(raw)
        else:
            data, size, crc = prepared
        blocks = (size + self._block - 1) // self._block
        self._log(f"镜像 {len(raw)} 字节 -> 补齐后 {size} 字节，CRC32 0x{crc:08X}，"
                  f"{blocks} 块 x {self._block}B")

        last_error: Optional[OtaError] = None
        for attempt in range(0, self._session_restarts + 1):
            self._check_cancel()
            if attempt > 0:
                self._log(f"第 {attempt + 1} 次会话（设备将重新擦除并重传）")
                self._drain(0.3)
            try:
                self._run_session(data, size, crc, profile, version)
                return
            except (OtaSessionFailed, OtaRetryable) as exc:
                last_error = exc
                self._log(str(exc))
                continue
        if last_error is not None:
            self._drain(0.3)   # 清掉设备在失败后补发的 SESSION_FAILED，避免污染下一轮
            raise last_error
        raise OtaError("升级失败")

    def _run_session(self, data: bytes, size: int, crc: int,
                     profile: int, version: int):
        # SESSION_START
        frame = self._request_retry(MSG_SESSION_START, timeout=self._host_timeout,
                                    what="SESSION_START")
        if frame is None:
            raise OtaRetryable("SESSION_START 无有效响应：设备不在等待升级状态")
        if frame.status != ST_OK:
            raise OtaError(f"SESSION_START 被拒绝：{status_short(frame.status)}", frame.status)

        # IMAGE_BEGIN：设备此时开始擦除，响应在擦除完成后才发出
        self._log(f"IMAGE_BEGIN：等待设备擦除，最多 {TIMEOUT_ERASE:.0f} 秒。"
                  "擦除期间设备指示灯会定住，属正常现象，请勿断电。")
        frame = self._request_retry(MSG_IMAGE_BEGIN,
                                    payload=encode_image_begin(profile, size, crc, version,
                                                               self._block),
                                    timeout=self._erase_timeout, what="IMAGE_BEGIN")
        if frame is None:
            raise OtaRetryable("IMAGE_BEGIN 响应超时（擦除失败或供电异常）")
        if frame.status != ST_OK:
            raise OtaSessionFailed(f"IMAGE_BEGIN 被拒绝：{status_short(frame.status)}",
                                   frame.status, frame.value)
        op_id = frame.op_id
        self._log(f"设备已擦除完成，操作号 {op_id}")
        self._progress(0, size)

        # IMAGE_DATA：锁步，一次只有一个未确认块
        offset = 0
        program_attempts = 0
        program_offset = -1

        while offset < size:
            self._check_cancel()
            chunk = data[offset:offset + self._block]
            frame = self._request_retry(MSG_IMAGE_DATA, payload=chunk, op_id=op_id,
                                        value=offset, timeout=self._host_timeout,
                                        what=f"偏移 {offset}")

            if frame is None:
                raise OtaRetryable(f"偏移 {offset} 连续无有效响应")

            if frame.status == ST_OK:
                expect = offset + len(chunk)
                if frame.value != expect:
                    raise OtaError(f"设备返回 next_offset=0x{frame.value:X}，期望 0x{expect:X}")
                offset = frame.value
                self._progress(offset, size)
                continue

            if frame.status in (ST_ERR_OFFSET, ST_ERR_CONFLICT):
                if frame.value == offset:
                    raise OtaSessionFailed(
                        f"偏移 {offset} 无法推进（{status_short(frame.status)}）",
                        frame.status, frame.value)
                self._log(f"设备要求移动到偏移 {frame.value}（{status_short(frame.status)}）")
                offset = frame.value
                self._progress(offset, size)
                continue

            if frame.status == ST_ERR_PROGRAM:
                if program_offset != offset:
                    program_offset = offset
                    program_attempts = 0
                program_attempts += 1
                self.frame_retries_used += 1
                if program_attempts > self._frame_retries:
                    raise OtaRetryable(f"偏移 {offset} 写入失败 {program_attempts} 次")
                self._log(f"偏移 {offset} 写入失败，重发（{program_attempts}/{self._frame_retries}）")
                continue

            raise OtaSessionFailed(f"偏移 {offset} 被拒绝：{status_short(frame.status)}",
                                   frame.status, frame.value)

        # IMAGE_END
        self._log("IMAGE_END：等待设备重算整镜像 CRC32 并校验向量...")
        frame = self._request_retry(MSG_IMAGE_END, payload=encode_image_end(size, crc),
                                    op_id=op_id, timeout=self._erase_timeout, what="IMAGE_END")
        if frame is None:
            raise OtaRetryable("IMAGE_END 无有效响应")
        if frame.status != ST_OK:
            extra = ""
            if frame.status == ST_ERR_CRC32:
                extra = f"，设备实测 CRC32 0x{frame.value:08X}（期望 0x{crc:08X}）"
            raise OtaSessionFailed(f"整镜像校验失败：{status_short(frame.status)}{extra}",
                                   frame.status, frame.value)

        self._log("设备已确认升级成功，正在跳转 APP")

    def abort(self):
        """主动放弃当前会话（设备回 OK 后原地等待）。"""
        self._request(MSG_ABORT, timeout=TIMEOUT_HOST)
