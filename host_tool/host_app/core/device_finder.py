"""
device_finder.py — 找 ESP32 透传桥。

两条路：
  1) discover_bridge()：往 UDP 广播地址问一句，桥直接回"我的 IP + TCP 端口"。
     广播是二层行为，不需要知道掩码：/24、/22、/16 都一样有效，换 Wi-Fi 也不怕。
     前提是两边在同一个二层广播域、且 AP 没开客户端隔离。
  2) find_bridge()：兜底扫本网段（按每块网卡的真实掩码算范围）。
     给没刷新固件的旧桥用，或者 UDP 被防火墙挡住时用。

为什么不靠 mDNS：这台 Windows 没有 mDNS 解析器（"xxx.local" 走 getaddrinfo 直接失败），
而且实测手机热点不转发组播（组播查询一个应答都收不到）。

只依赖标准库（装了 psutil 就用它拿网卡和掩码，没有也能跑）；不做任何写操作。
"""

import socket
import struct
import time
from concurrent.futures import ThreadPoolExecutor

DEFAULT_TCP_PORT = 3333
DISCOVERY_PORT = 3334
QUERY_MAGIC = b"RMF407?"          # 上位机 -> 桥
REPLY_MAGIC = b"RMF407!"          # 桥 -> 上位机
_SCAN_LIMIT = 1022                # 单个网段最多扫这么多地址；更大的只扫本机所在 /24
INTERFACE_DEGRADE_REASON = None   # 最近一次枚举网卡降级的原因（None 表示 psutil 正常）


# ---------------------------------------------------------------- 本机网卡信息

def default_route_ipv4():
    """默认路由出口的本机 IPv4；取不到返回 None。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 53))
        return sock.getsockname()[0]
    except OSError:
        return None
    finally:
        sock.close()


def local_ipv4_interfaces():
    """[(address, netmask)]：尽量枚举本机 IPv4 网卡。

    优先用 psutil（能拿到真实掩码）；没有就退回主机名解析 + 猜 /24。
    psutil 缺失或查询失败时，原因记在模块级 INTERFACE_DEGRADE_REASON 里供调用方
    提示；已经枚举到的网卡不会被清空，也不会为降级目的重复一轮猜测。
    """
    global INTERFACE_DEGRADE_REASON
    found = []
    try:
        import psutil
        stats = psutil.net_if_stats()
        for name, addresses in psutil.net_if_addrs().items():
            state = stats.get(name)
            if state is not None and not state.isup:
                continue
            for addr in addresses:
                if addr.family == socket.AF_INET and addr.netmask:
                    found.append((addr.address, addr.netmask))
        INTERFACE_DEGRADE_REASON = None
    except (ImportError, AttributeError, OSError) as exc:
        # 只处理"psutil 拿不到网卡信息"这几种异常；已收集的结果保留
        INTERFACE_DEGRADE_REASON = "psutil 拿不到网卡信息（%s），掩码按 /24 估算" % exc

    if not found:
        try:
            for address in socket.gethostbyname_ex(socket.gethostname())[2]:
                found.append((address, "255.255.255.0"))
        except OSError:
            pass

    route = default_route_ipv4()
    if route is not None and all(route != address for address, _ in found):
        found.append((route, "255.255.255.0"))
    return found


# ---------------------------------------------------------------- 地址运算

def _ip_to_int(text):
    try:
        return struct.unpack(">I", socket.inet_aton(str(text).strip()))[0]
    except (OSError, TypeError, ValueError):
        return None


def _int_to_ip(value):
    return socket.inet_ntoa(struct.pack(">I", value & 0xFFFFFFFF))


def _prefix24(text):
    value = _ip_to_int(text)
    return None if value is None else value & 0xFFFFFF00


def _is_skippable(value):
    """回环、链路本地、组播、广播这些网段不用扫。"""
    return (value >> 24 == 127 or value >> 24 == 0 or value >> 24 >= 224 or
            value >> 16 == 0xA9FE)


def _usable_range(address, netmask, limit=_SCAN_LIMIT):
    """把 (地址, 掩码) 变成要扫的整数区间；不可用返回 None。

    网段比 limit 大（例如 /16）时，只扫本机所在的 /24。
    """
    ip_value = _ip_to_int(address)
    mask_value = _ip_to_int(netmask)
    if ip_value is None or mask_value is None:
        return None
    if _is_skippable(ip_value) or mask_value in (0, 0xFFFFFFFF):
        return None

    network = ip_value & mask_value
    broadcast = network | (~mask_value & 0xFFFFFFFF)
    first, last = network + 1, broadcast - 1
    if last < first:
        return None
    if last - first + 1 > limit:
        base = ip_value & 0xFFFFFF00
        first, last = base + 1, base + 254
    return first, last


def scan_ranges(host=None):
    """要扫的地址区间（去重）；默认路由网段排最前，其次是配置里那个地址所在 /24。"""
    interfaces = []
    for address, netmask in local_ipv4_interfaces():
        span = _usable_range(address, netmask)
        if span is not None:
            interfaces.append(span)

    route = default_route_ipv4()
    candidates = []
    for base in (_prefix24(route), _prefix24(host)):
        if base is not None:
            candidates.append((base + 1, base + 254))
    candidates.extend(interfaces)

    ranges = []
    for span in candidates:
        if span not in ranges:
            ranges.append(span)
    return ranges


def broadcast_addresses():
    """有限广播地址 + 每块网卡的定向广播地址。"""
    addresses = ["255.255.255.255"]
    for address, netmask in local_ipv4_interfaces():
        ip_value = _ip_to_int(address)
        mask_value = _ip_to_int(netmask)
        if ip_value is None or mask_value in (None, 0, 0xFFFFFFFF):
            continue
        if _is_skippable(ip_value):
            continue
        text = _int_to_ip(ip_value | (~mask_value & 0xFFFFFFFF))
        if text not in addresses:
            addresses.append(text)
    return addresses


# ---------------------------------------------------------------- 两套查找

def _port_open(ip, port, timeout):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        sock.connect((ip, port))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def _parse_reply(data, source_ip):
    """解析桥的应答：magic(7) + IP(4) + TCP端口(2, 大端/网络序)。"""
    head = len(REPLY_MAGIC)
    if len(data) < head + 6 or not data.startswith(REPLY_MAGIC):
        return None
    address = socket.inet_ntoa(data[head:head + 4])
    if address == "0.0.0.0":
        address = source_ip
    port = struct.unpack_from(">H", data, head + 4)[0]
    if port == 0:
        return None
    return address, port


def discover_bridge(discovery_port=DISCOVERY_PORT, timeout=1.0, tries=2,
                    cancel_check=None, query=QUERY_MAGIC):
    """UDP 广播发现，返回 [(ip, tcp_port), ...]（按应答先后）。

    往有限广播 255.255.255.255 和每块网卡的定向广播各发一份；应答是单播回来的，
    所以只需要一个普通 UDP socket。收不到就返回空列表。
    """
    targets = broadcast_addresses()
    found = []
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(0.2)
        for _ in range(max(1, tries)):
            for target in targets:
                if cancel_check is not None and cancel_check():
                    return found
                try:
                    sock.sendto(query, (target, discovery_port))
                except OSError:
                    continue
            deadline = time.monotonic() + timeout / max(1, tries)
            while time.monotonic() < deadline:
                try:
                    data, source = sock.recvfrom(256)
                except socket.timeout:
                    continue
                except OSError:
                    break
                answer = _parse_reply(data, source[0])
                if answer is not None and answer not in found:
                    found.append(answer)
            if found:
                break
    finally:
        sock.close()
    return found


def find_bridge(port=DEFAULT_TCP_PORT, timeout=0.35, workers=128, host=None,
                cancel_check=None):
    """网段扫描兜底，返回找到的 IP 列表；找不到返回 []。"""
    found = []
    for first, last in scan_ranges(host):
        targets = [_int_to_ip(value) for value in range(first, last + 1)]

        def probe(ip):
            if cancel_check is not None and cancel_check():
                return None
            return ip if _port_open(ip, port, timeout) else None

        with ThreadPoolExecutor(max_workers=workers) as pool:
            for result in pool.map(probe, targets):
                if result is not None and result not in found:
                    found.append(result)
        if found:
            break
    return found


def locate_bridge(tcp_port=DEFAULT_TCP_PORT, discovery_port=DISCOVERY_PORT,
                  host=None, cancel_check=None, log=None):
    """先广播发现、再扫网段兜底。返回 (ip, tcp_port) 或 None。"""
    note = log if log is not None else (lambda text: None)

    note("UDP 广播发现（端口 %d）…" % discovery_port)
    for address, port in discover_bridge(discovery_port=discovery_port,
                                         cancel_check=cancel_check):
        note("桥应答：%s:%d" % (address, port))
        return address, port

    note("广播没有应答，改扫本网段（每段约 1 秒）…")
    if INTERFACE_DEGRADE_REASON:
        note(INTERFACE_DEGRADE_REASON)
    for address in find_bridge(port=tcp_port, host=host, cancel_check=cancel_check):
        note("网段扫描找到：%s:%d" % (address, tcp_port))
        return address, tcp_port
    return None
