"""
serial_transport.py — 传输层抽象。

SerialTransport : 有线串口（COM / USB-TTL）
TcpTransport    : ESP32 透传桥（同一接口；协议层与上层逻辑都不用改）

只暴露 open / close / send / read_exact / recv / flush。
协议层（protocol.py）不得导入本模块。
"""

import time

import serial
import serial.tools.list_ports


class TransportError(Exception):
    """传输层错误（打开 / 收发 / 超时）。"""


class TransportTimeout(TransportError):
    """在约定时间内没有收到足够数据；连接本身未必失效。"""


class TransportClosed(TransportError):
    """对端已经关闭连接。"""


class SerialTransport:
    """串口（COM）传输实现。"""

    # J-Link CDC 实测：一次写入很长的帧时，尾部 1~2 字节可能不会被转发到目标 UART
    # （设备端 NDTR 只前进 528/530）。表现为解析器停在残帧、2 秒后判会话失败；
    # 短帧或非会话帧不会暴露，所以单帧级测试查不出来。拆成小块写即可避免。
    # 这是主机/CDC 行为，与协议字节无关，固件不需要改。
    WRITE_CHUNK = 16
    WRITE_GAP = 0.001

    def __init__(self, port: str, baud: int = 115200, timeout: float = 1.0,
                 write_chunk: int = None, write_gap: float = None):
        self._port = port
        self._baud = baud
        self._timeout = timeout
        self._ser = None
        self._write_chunk = self.WRITE_CHUNK if write_chunk is None else write_chunk
        self._write_gap = self.WRITE_GAP if write_gap is None else write_gap

    def open(self):
        try:
            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baud,
                bytesize=8,
                parity="N",
                stopbits=1,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
                timeout=self._timeout,
                write_timeout=max(self._timeout, 3.0),
            )
            # J-Link CDC 与普通 USB-TTL 都不需要这两根流控线。
            # 某些 CDC 驱动在端口打开时默认拉起 DTR/RTS，会导致
            # 目标端接收中断或长帧尾部丢失。
            self._ser.dtr = False
            self._ser.rts = False
        except serial.SerialException as exc:
            raise TransportError(f"打开串口 {self._port} 失败: {exc}") from exc
        self._ser.reset_input_buffer()

    def close(self):
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def send(self, data: bytes):
        """把一帧完整写出；超过 WRITE_CHUNK 时拆成小块并留出 WRITE_GAP 间隔。"""
        if self._ser is None:
            raise TransportClosed("串口尚未打开")
        chunk = self._write_chunk
        if chunk and len(data) > chunk:
            for off in range(0, len(data), chunk):
                self._send_raw(data[off:off + chunk])
                if self._write_gap:
                    time.sleep(self._write_gap)
        else:
            self._send_raw(data)

    def _send_raw(self, data: bytes):
        try:
            sent = self._ser.write(data)
            self._ser.flush()
            if sent != len(data):
                raise TransportError(f"串口只写入 {sent}/{len(data)} 字节")
        except serial.SerialTimeoutException as exc:
            raise TransportTimeout(f"串口写入 {len(data)} 字节超时") from exc
        except serial.SerialException as exc:
            raise TransportError(f"串口写入失败: {exc}") from exc

    def read_exact(self, n: int, timeout: float) -> bytes:
        """读恰好 n 字节；超时抛 TransportError。"""
        if self._ser is None:
            raise TransportClosed("串口尚未打开")
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while len(buf) < n:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TransportTimeout(f"读 {n} 字节超时（已收 {len(buf)}/{n}）")
            old_timeout = self._ser.timeout
            self._ser.timeout = min(max(remaining, 0.001), 0.2)
            try:
                chunk = self._ser.read(1)
            except serial.SerialException as exc:
                raise TransportError(f"串口读取失败: {exc}") from exc
            finally:
                if self._ser is not None:
                    self._ser.timeout = old_timeout
            if chunk:
                buf += chunk
        return bytes(buf)

    def recv(self, timeout: float) -> bytes:
        """等待第一字节后取当前批次；无数据返回空，断线抛传输异常。"""
        port = self._ser
        if port is None:
            raise TransportClosed("串口尚未打开")
        old_timeout = port.timeout
        try:
            port.timeout = timeout
            first = port.read(1)
            return first + port.read(min(port.in_waiting, 4095)) if first else b""
        except serial.SerialException as exc:
            raise TransportError(f"串口读取失败: {exc}") from exc
        finally:
            if port.is_open:
                port.timeout = old_timeout

    def flush(self):
        if self._ser is None:
            return
        self._ser.reset_input_buffer()


class TcpTransport:
    """ESP32 透传桥的 TCP 传输，接口与 SerialTransport 一致。"""

    def __init__(self, host: str, port: int, timeout: float = 1.0):
        self._host = host
        self._port = port
        self._timeout = timeout
        self._sock = None

    def open(self):
        import socket
        try:
            self._sock = socket.create_connection((self._host, self._port), timeout=5)
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            self._sock.settimeout(self._timeout)
        except OSError as exc:
            raise TransportError(f"连接 {self._host}:{self._port} 失败: {exc}") from exc

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def send(self, data: bytes):
        if self._sock is None:
            raise TransportClosed("TCP 尚未连接")
        try:
            self._sock.sendall(data)
        except OSError as exc:
            raise TransportError(f"TCP 发送失败: {exc}") from exc

    def read_exact(self, n: int, timeout: float) -> bytes:
        import socket
        if self._sock is None:
            raise TransportClosed("TCP 尚未连接")
        old_timeout = self._sock.gettimeout()
        self._sock.settimeout(timeout)
        buf = bytearray()
        try:
            while len(buf) < n:
                d = self._sock.recv(n - len(buf))
                if not d:
                    raise TransportClosed("TCP 对端已关闭连接")
                buf += d
        except socket.timeout:
            raise TransportTimeout(f"读 {n} 字节超时（已收 {len(buf)}/{n}）") from None
        except OSError as exc:
            raise TransportError(f"TCP 读失败: {exc}") from exc
        finally:
            if self._sock is not None:
                self._sock.settimeout(old_timeout)
        return bytes(buf)

    def recv(self, timeout: float) -> bytes:
        import socket
        if self._sock is None:
            raise TransportClosed("TCP 尚未连接")
        self._sock.settimeout(timeout)
        try:
            d = self._sock.recv(4096)
        except socket.timeout:
            return b""
        except OSError as exc:
            raise TransportError(f"TCP 读失败: {exc}") from exc
        if not d:
            raise TransportClosed("TCP 对端已关闭连接")
        return d

    def flush(self):
        import socket
        if self._sock is None:
            return
        try:
            self._sock.settimeout(0.05)
            while True:
                d = self._sock.recv(4096)
                if not d:
                    raise TransportClosed("TCP 对端已关闭连接")
        except socket.timeout:
            pass
        except OSError as exc:
            raise TransportError(f"TCP 清空接收缓冲失败: {exc}") from exc
        finally:
            if self._sock is not None:
                self._sock.settimeout(self._timeout)


def list_ports():
    """列出可用串口（供 CLI / GUI 提示）。"""
    return [p.device for p in serial.tools.list_ports.comports()]
