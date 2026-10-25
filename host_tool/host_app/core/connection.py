"""持续连接：一个线程读字节，响应交给请求者，终端/遥测各取自己的副本。

不认识 C/A 业务字段，不接触 GUI。CLI 可继续使用一次性 OtaHost；GUI 注入本连接。
"""

from collections import deque
from contextlib import contextmanager
import queue
import threading
import time

from host_app.core.protocol import FrameParser, MSG_SESSION_FAILED, build_frame, response_id
from host_app.core.serial_transport import TransportClosed, TransportError


class ConnectionBusy(TransportError):
    """已有请求或 OTA 操作，不插入另一条发送。"""


class Connection:
    TERMINAL_BYTES = 65536
    TERMINAL_CHUNKS = 512
    FRAME_COUNT = 2048

    def __init__(self, transport, protocol_enabled=True):
        self.transport = transport
        self.protocol_enabled = protocol_enabled
        self._stop = threading.Event()
        self._reader = None
        self._command_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._parser = FrameParser()
        self._seq = 0
        self._pending = None     # (响应号, 请求序号, 队列, 可选载荷判定)，同时至多一项
        self._terminal = deque()
        self._terminal_size = 0
        self._frames = deque()
        self._exclusive = False
        self._opened = False
        self._error = None
        self._frame_recorder = None  # 唯一记录副本；不经 GUI 的有界帧显示队列。
        self._stats = dict(rx_bytes=0, tx_bytes=0, frames=0,
                           terminal_dropped_bytes=0, frames_dropped=0,
                           frame_queue_high_water=0, rx_chunks=0, rx_max_chunk=0,
                           rx_max_gap_ms=0.0, parse_max_ms=0.0,
                           crc_errors=0, length_errors=0, sync_discarded_bytes=0,
                           incomplete_resets=0, recording_errors=0, requests=0, request_timeouts=0,
                           request_last_ms=0.0, request_max_ms=0.0)

    @property
    def connected(self):
        with self._state_lock:
            return self._opened and self._error is None and not self._stop.is_set()

    def snapshot(self):
        with self._state_lock:
            return dict(self._stats, connected=self.connected_unlocked(),
                        error=self._error, exclusive=self._exclusive)

    def connected_unlocked(self):
        return self._opened and self._error is None and not self._stop.is_set()

    def set_frame_recorder(self, recorder):
        """挂接/摘下一个只作非阻塞投递的记录器；不增加接收线程。"""
        with self._state_lock:
            if recorder is not None and self._frame_recorder is not None:
                raise ConnectionBusy("已有 CSV 记录，请先停止")
            self._frame_recorder = recorder

    def open(self):
        if self._reader is not None:
            raise TransportError("请先断开旧连接；重新连接创建一个 Connection")
        self.transport.open()
        self._opened = True
        self._reader = threading.Thread(target=self._receive_loop,
                                        name="host-rx", daemon=True)
        self._reader.start()

    def close(self):
        self._stop.set()
        with self._state_lock:
            self._wake_pending(TransportClosed("连接已断开"))
        # recv 每次最多等待 50ms；先结束读线程，再关闭底层，避免读写句柄同时销毁。
        if self._reader is not None:
            self._reader.join(1.0)
        self.transport.close()
        if self._reader is not None and self._reader.is_alive():
            self._reader.join(1.0)
        self._opened = False
        if self._reader is not None and self._reader.is_alive():
            raise TransportError("接收线程未退出，请检查传输层 recv 的超时实现")

    def _wake_pending(self, item):
        if self._pending is not None:
            try:
                self._pending[2].put_nowait(item)
            except queue.Full:
                pass

    def _record_terminal(self, direction, data):
        # 调用方持有 state_lock；显示来不及只丢显示副本，不丢正在等待的响应。
        data = bytes(data)
        if not data:
            return
        if len(data) > self.TERMINAL_BYTES:
            self._stats["terminal_dropped_bytes"] += len(data) - self.TERMINAL_BYTES
            data = data[-self.TERMINAL_BYTES:]
        while self._terminal and (self._terminal_size + len(data) > self.TERMINAL_BYTES or
                                  len(self._terminal) >= self.TERMINAL_CHUNKS):
            _, old = self._terminal.popleft()
            self._terminal_size -= len(old)
            self._stats["terminal_dropped_bytes"] += len(old)
        self._terminal.append((direction, data))
        self._terminal_size += len(data)

    def _receive_loop(self):
        last_data_at = time.monotonic()
        last_rx_counter = None
        try:
            while not self._stop.is_set():
                data = self.transport.recv(0.05)
                if not data:
                    # 残帧长期未完成时重新找同步字，不让下一次请求粘在残帧后面。
                    if time.monotonic() - last_data_at >= 2.0:
                        self._parser.reset_incomplete()
                        with self._state_lock:
                            self._stats.update(self._parser.stats)
                    continue
                arrived_at = time.perf_counter()
                gap_ms = (arrived_at - last_rx_counter) * 1000 if last_rx_counter is not None else 0.0
                last_rx_counter = arrived_at
                last_data_at = time.monotonic()
                with self._state_lock:
                    self._stats["rx_bytes"] += len(data)
                    self._stats["rx_chunks"] += 1
                    self._stats["rx_max_chunk"] = max(self._stats["rx_max_chunk"], len(data))
                    self._stats["rx_max_gap_ms"] = max(self._stats["rx_max_gap_ms"], gap_ms)
                    self._record_terminal("RX", data)
                if not self.protocol_enabled:
                    continue
                parse_at = time.perf_counter()
                for byte in data:
                    frame = self._parser.push(byte)
                    if frame is None:
                        continue
                    with self._state_lock:
                        self._stats["frames"] += 1
                        if len(self._frames) == self.FRAME_COUNT:
                            self._frames.popleft()
                            self._stats["frames_dropped"] += 1
                        self._frames.append(frame)
                        self._stats["frame_queue_high_water"] = max(
                            self._stats["frame_queue_high_water"], len(self._frames))
                        pending = self._pending
                        if pending is not None and (
                                frame.msg_id == MSG_SESSION_FAILED or
                                (frame.msg_id == pending[0] and frame.seq == pending[1] and
                                 (pending[3] is None or pending[3](frame)))):
                            self._wake_pending(frame)
                        recorder = self._frame_recorder
                        # 同一短锁内投递：摘下记录器后不会再有悬空的一次投递。
                        # offer_frame 只入队，不解码、不写盘。
                        if recorder is not None:
                            try:
                                recorder.offer_frame(frame, time.time_ns())
                            except Exception as exc:
                                self._stats["recording_errors"] += 1
                                try:
                                    recorder.fail("接收记录投递失败：" + str(exc))
                                except Exception:
                                    pass  # 记录错误不能杀死唯一协议接收者。
                with self._state_lock:
                    self._stats.update(self._parser.stats)
                    self._stats["parse_max_ms"] = max(
                        self._stats["parse_max_ms"], (time.perf_counter() - parse_at) * 1000)
        except Exception as exc:
            if not self._stop.is_set():
                with self._state_lock:
                    self._error = str(exc)
                    self._wake_pending(TransportError(str(exc)))

    def take_terminal(self):
        with self._state_lock:
            items = list(self._terminal)
            self._terminal.clear()
            self._terminal_size = 0
            return items

    def take_frames(self):
        with self._state_lock:
            frames = list(self._frames)
            self._frames.clear()
            return frames

    def _send(self, data):
        if not self.connected:
            raise TransportClosed(self._error or "请先连接设备")
        self.transport.send(data)
        with self._state_lock:
            self._stats["tx_bytes"] += len(data)
            self._record_terminal("TX", data)

    def send_raw(self, data):
        if not self._command_lock.acquire(blocking=False):
            raise ConnectionBusy("当前请求未结束，不能插入手动发送")
        try:
            if self._exclusive:
                raise ConnectionBusy("OTA 期间不能手动发送")
            self._send(bytes(data))
        finally:
            self._command_lock.release()

    def request(self, msg_id, payload=b"", op_id=0, value=0, timeout=3.0,
                check_cancel=lambda: None, reply_filter=None):
        """reply_filter 仅作快速帧判定，不操作 GUI；业务决定 ACK 与同号主动帧的区别。"""
        if not self.protocol_enabled:
            raise TransportError("通用串口模式不发送项目协议命令")
        if not self._command_lock.acquire(blocking=False):
            raise ConnectionBusy("当前请求未结束")
        replies = queue.Queue(maxsize=2)
        started_at = time.perf_counter()
        timed_out = False
        try:
            check_cancel()
            with self._state_lock:
                self._seq = (self._seq + 1) & 0xFFFF
                seq = self._seq
                self._pending = (response_id(msg_id), seq, replies, reply_filter)
            self._send(build_frame(msg_id, seq, op_id, value, payload))
            deadline = time.monotonic() + timeout
            while True:
                check_cancel()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    timed_out = True
                    return None
                try:
                    result = replies.get(timeout=min(remaining, 0.05))
                except queue.Empty:
                    continue
                if isinstance(result, Exception):
                    raise result
                return result
        finally:
            with self._state_lock:
                self._pending = None
                elapsed_ms = (time.perf_counter() - started_at) * 1000
                self._stats["requests"] += 1
                self._stats["request_timeouts"] += int(timed_out)
                self._stats["request_last_ms"] = elapsed_ms
                self._stats["request_max_ms"] = max(self._stats["request_max_ms"], elapsed_ms)
            self._command_lock.release()

    @contextmanager
    def exclusive(self):
        """整个 OTA 独占发送，但接收和终端始终工作；内部请求仍由当前线程执行。"""
        if not self._command_lock.acquire(blocking=False):
            raise ConnectionBusy("当前请求未结束，不能开始 OTA")
        try:
            with self._state_lock:
                if self._exclusive:
                    raise ConnectionBusy("已有 OTA 操作")
                self._exclusive = True
            try:
                yield
            finally:
                with self._state_lock:
                    self._exclusive = False
        finally:
            self._command_lock.release()
