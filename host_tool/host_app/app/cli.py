"""
cli.py — 命令行入口（先做 CLI，GUI 复用同一 OTA 核心，见 host-application-engineering 规范）

用法：
  python cli.py --projects                          列出可选项目（c_board / a_board）与各自的链路、速率
  python cli.py --project a_board --selfcheck       先选项目，再跑公共向量 + 该项目的固件对账
  python cli.py --list                              列出可用串口
  python cli.py --selfcheck                         校验 CRC 与帧编解码（不需要硬件）
  # 业务号按项目解释：--project 不写时用 c_board；C 板变量流为 0x4B，不发送退役台架命令
  python cli.py -p COM9 --ping                      探测设备是否讲这套协议
  python cli.py -p COM9 --status                    读取 APP 状态快照（计数与健康）
  python cli.py -p COM9 --config                    读取 RAM 参数并与源码默认值对比
  python cli.py -p COM9 --set host_frame_timeout_ms=500   修改 RAM 参数（复位恢复默认值）
  python cli.py -p COM9 --config-reset               恢复源码默认值
  python cli.py -p COM9 --config-export params.json  保存到电脑端并打印源码片段
  python cli.py -p COM9 --imu                       读取当前 IMU 样本与校准状态
  python cli.py -p COM9 --imu-calibrate             静止时手动校准陀螺零偏（仅 RAM）
  python cli.py -p COM9 --imu-export imu.json       保存当前 IMU 值并打印源码零偏
  python cli.py -p COM9 --bin app.bin               全流程升级（自动判断是否需要先请求进入升级）
  python cli.py -p COM9 --bin app.bin --no-enter    设备已在 Bootloader 等待时直接升级
  python cli.py -p COM9 --bin app.bin --yes --retry-session 2

失败后设备会停在 Bootloader 原地等待：直接重新运行本命令即可，不需要复位、不需要按键。
"""

import argparse
import json
import sys
import time

import projects
from host_app.core import protocol
from host_app.core.ota_host import OtaError, OtaHost, OtaRetryable, OtaSessionFailed
from host_app.core.serial_transport import SerialTransport, TcpTransport, TransportError, list_ports

# 串口默认速率由所选项目模块给出（projects/<name>.py:DEFAULT_BAUD），不再写死在这里。


def _print_ports():
    ports = list_ports()
    if not ports:
        print("未发现可用串口。")
        return
    print("可用串口：")
    for p in ports:
        print(f"  {p}")


def _print_projects():
    print("可选项目（0x40..0x7F 的业务号按项目解释：先选项目，再发业务帧）：")
    for name, module in projects.registry():
        mark = "  <-- 默认" if name == projects.DEFAULT_PROJECT else ""
        print(f"  {name:<8} {module.LABEL}{mark}")
        print(f"           板端链路  {module.HOST_LINK}")
        print(f"           串口速率  {module.DEFAULT_BAUD} 8N1（固件固定值，上位机不可改）")
        print(f"           固件仓库  {module.FIRMWARE_REPO}")
        print(f"           升级文件  {module.APPS['APP']}")
        for msg_id, text in sorted(module.MESSAGES.items()):
            print(f"           0x{msg_id:02X}      {text}")
        for msg_id, text in sorted(module.NOT_IMPLEMENTED.items()):
            print(f"           0x{msg_id:02X}      未实现：{text}")


def _print_status(s) -> None:
    print("设备状态快照：")
    print(f"  运行时间   {s.uptime_ms} ms")
    print(f"  系统相位   {protocol.phase_name(s.phase)}"
          f"（控制输出{'允许' if s.control_output_allowed else '禁止'}），"
          f"生命周期快照读取{'成功' if s.lifecycle_valid else '失败'}")
    print(f"  控制节拍   周期 {s.tick_periods_run}，漏周期 {s.tick_missed_periods}，"
          f"最长执行 {s.tick_max_exec_us}us，最长释放延迟 {s.tick_max_release_latency_us}us")
    print(f"  串口接收   已取走 {s.rx_bytes} B，未能取走 {s.rx_lost_bytes} B")
    print(f"  串口帧     正常 {s.frames_ok}，CRC错 {s.crc_errors}，长度错 {s.length_errors}，"
          f"残帧超时 {s.frame_timeouts}，未知消息号 {s.unknown_msg_id}")
    print(f"  串口发送   已发出 {s.tx_sent}，被丢弃 {s.tx_dropped}")
    print(f"  CAN2       收到 {s.can2_rx_frames}，发出 {s.can2_tx_sent}，"
          f"FIFO 溢出 {s.can2_rx_overrun}")
    if s.stack_free_words:
        slots = ", ".join(
            f"{protocol.TASK_SLOT_NAMES[i]} 余 {w} 字"
            for i, w in enumerate(s.stack_free_words)
            if i < len(protocol.TASK_SLOT_NAMES))
        print(f"  任务栈水位 {slots}")
    else:
        print("  任务栈水位 未读取")


IMU_CALIBRATION_NAMES = {
    0: "SOURCE（源码默认值）",
    1: "COLLECTING（采集中）",
    2: "RAM（本次手动校准值）",
    3: "REJECTED（检测到运动，旧值继续有效）",
}


def _print_imu(s) -> None:
    state = IMU_CALIBRATION_NAMES.get(s.calibration_state, f"UNKNOWN({s.calibration_state})")
    print("IMU 当前快照：")
    print(f"  芯片       gyro={'OK' if s.chip_ok else 'FAIL'} id=0x{s.last_chip_id:02X}，"
          f"accel={'OK' if s.accel_chip_ok else 'FAIL'} id=0x{s.accel_last_chip_id:02X}")
    print(f"  校准       {state}，有效={'是' if s.calibrated else '否'}")
    print("  角速度     " + ", ".join(f"{v:+.6f}" for v in s.gyro_rad_s) + " rad/s")
    print("  当前零偏   " + ", ".join(f"{v:+.8f}" for v in s.gyro_bias_rad_s) + " rad/s")
    print("  加速度     " + ", ".join(f"{v:+.5f}" for v in s.acc_mps2) + " m/s^2")
    print(f"  温度       {s.temperature_c:.2f} °C（{'有效' if s.temperature_valid else '尚未更新'}）")
    print(f"  样本计数   gyro={s.sample_count}，accel={s.acc_sample_count}，"
          f"missed={s.missed_count}/{s.acc_missed_count}")


def _export_imu(path, snapshot, project) -> None:
    data = {
        "project": project.NAME,
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "note": "设备当前 IMU 快照；设备端不写 Flash。确认静止校准结果后，人工固化到 imu_config.c。",
        "calibration_state": snapshot.calibration_state,
        "gyro_bias_body_rad_s": list(snapshot.gyro_bias_rad_s),
        "gyro_rad_s": list(snapshot.gyro_rad_s),
        "acc_mps2": list(snapshot.acc_mps2),
        "temperature_c": snapshot.temperature_c,
    }
    with open(path, "w", encoding="utf-8") as fp:
        json.dump(data, fp, ensure_ascii=False, indent=2)
        fp.write("\n")
    print(f"已保存到 {path}")
    print("确认结果可信后，把下面三项替换到 imu_config.c 的 gyro_bias_body_rad_s：")
    print("    { " + ", ".join(f"{v:+.8f}f" for v in snapshot.gyro_bias_rad_s) + " },")


def _run_imu(host, args, project) -> int:
    snapshot = None
    if args.imu_calibrate:
        print("请让控制板保持静止：本次校准只改 RAM，复位后仍使用 imu_config.c 的源码值。")
        if host.imu_calibrate() is None:
            print("设备没有接受 IMU 校准请求：可能停在 Bootloader 或未响应。")
            return 3
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            time.sleep(0.05)
            snapshot = host.imu_read()
            if snapshot is None:
                continue
            if snapshot.calibration_state == 2:
                print("手动校准完成，新的陀螺零偏已在 RAM 中生效。")
                break
            if snapshot.calibration_state == 3:
                print("校准被拒绝：检测到运动或重力模长异常；旧零偏继续有效。")
                _print_imu(snapshot)
                return 1
        else:
            print("等待校准结果超时；旧零偏仍继续有效。")
            return 3
    else:
        snapshot = host.imu_read()

    if snapshot is None:
        print("设备没有返回 IMU 快照：可能停在 Bootloader（不实现 0x44）或未响应。")
        return 3
    _print_imu(snapshot)
    if args.imu_export:
        _export_imu(args.imu_export, snapshot, project)
    return 0

def _print_config(host, active, project) -> None:
    defaults = host.config_read(protocol.CONFIG_WHICH_DEFAULTS)
    default_map = defaults.as_dict() if defaults is not None else {}
    print("RAM 参数（复位后回到源码默认值；设备端不做参数 Flash 写入）：")
    print(f"  revision {active.revision}   与默认值有差异：{'是' if active.dirty else '否'}")
    for name, value in active.as_dict().items():
        base = default_map.get(name)
        mark = "  <-- 已改" if base is not None and base != value else ""
        print(f"  {name:<26} 默认 {base}  活动 {value}{mark}")
        print(f"  {'':<26} {protocol.param_spec_text(name, project.PARAM_INFO)}")


def _export_config(host, path, active, project) -> None:
    defaults = host.config_read(protocol.CONFIG_WHICH_DEFAULTS)
    data = {
        "project": project.NAME,
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "note": "设备端 RAM 参数快照。参数只存在于 RAM，复位后回到源码默认值；"
                "本文件保存在电脑端，不写 MCU Flash。",
        "revision": active.revision,
        "values": active.as_dict(),
        "defaults": defaults.as_dict() if defaults is not None else {},
    }
    with open(path, "w", encoding="utf-8") as fp:
        json.dump(data, fp, ensure_ascii=False, indent=2)
        fp.write("\n")
    print(f"已保存到 {path}")
    default_macros = getattr(project, "PARAM_DEFAULT_MACROS", None)
    if default_macros:
        print("把下面的默认值宏写回 shared/protocol/tuning_messages.h，保留现有合法区间：")
        for name, value in active.as_dict().items():
            print(f"#define {default_macros[name]} {value}u")
        return
    print("把下面这段替换 config_service.c 的默认值表即可固化（合法区间保持原样）：")
    print("static const ConfigParamSpec_t s_specs[PROTO_PARAM_COUNT] =")
    print("{")
    for name, value in active.as_dict().items():
        _, low, high = project.PARAM_INFO.get(name, (name, 0, 0xFFFFFFFF))
        print(f"    /* {name} */ {{ {value}u, {low}u, {high}u }},")
    print("};")


def _run_config(host, args, project) -> int:
    active = host.config_read(protocol.CONFIG_WHICH_ACTIVE)
    if active is None:
        print("设备没有返回参数快照：可能停在 Bootloader（不实现调参段）或未响应。")
        return 3

    changed = False
    if args.set:
        values = list(active.values)
        for item in args.set:
            if "=" not in item:
                print(f"--set 需要 NAME=VALUE 形式：{item}")
                return 2
            name, text = item.split("=", 1)
            if name not in project.PARAM_SLOTS:
                print(f"未知参数 {name}；可用：{', '.join(project.PARAM_SLOTS)}")
                return 2
            try:
                candidate = int(text, 0)
            except ValueError:
                print(f"{name} 的值不是整数：{text}")
                return 2
            _, low, high = project.PARAM_INFO[name]
            if not low <= candidate <= high:
                print(f"{name} 越界：{protocol.param_spec_text(name, project.PARAM_INFO)}")
                return 2
            values[project.PARAM_SLOTS.index(name)] = candidate

        snapshot, status, detail = host.config_write(values)
        if status != protocol.ST_OK or snapshot is None:
            print(f"设备拒绝了这次修改：{protocol.status_short(status)}")
            if status == protocol.ST_ERR_PARAM and 1 <= detail <= len(project.PARAM_SLOTS):
                bad = project.PARAM_SLOTS[detail - 1]
                print(f"  第一个非法参数：{bad}，{protocol.param_spec_text(bad, project.PARAM_INFO)}")
            print("  设备没有改动任何参数。")
            return 1
        active = snapshot
        changed = True

    if args.config_reset:
        snapshot = host.config_reset()
        if snapshot is None:
            print("恢复默认值失败：设备没有返回快照。")
            return 3
        active = snapshot
        changed = True

    if changed or args.config:
        _print_config(host, active, project)

    if args.config_export:
        _export_config(host, args.config_export, active, project)
    return 0


def _run_selfcheck(project) -> int:
    problems = protocol.selfcheck()
    print(f"项目       {project.NAME} — {project.LABEL}")
    print(f"链路       {project.HOST_LINK}，串口默认 {project.DEFAULT_BAUD} 8N1")
    print("公共协议自检（与项目无关的帧信封 / CRC / 系统会话 / OTA）：")
    print(f"  CRC-16/CCITT-FALSE(b'123456789') = 0x{protocol.crc16_ccitt(b'123456789'):04X}"
          "  （期望 0x29B1）")
    print(f"  CRC-32/ISO-HDLC  (b'123456789') = 0x{protocol.crc32_iso_hdlc(b'123456789'):08X}"
          "  （期望 0xCBF43926）")
    print(f"  payload 长度校验：IMAGE_BEGIN {protocol.IMAGE_BEGIN_BYTES}B、"
          f"IMAGE_END {protocol.IMAGE_END_BYTES}B、PING {protocol.PING_BYTES}B、"
          f"SESSION_FAILED {protocol.SESSION_FAILED_BYTES}B")
    if problems:
        for p in problems:
            print(f"  [失败] {p}")
        return 1
    print(f"  状态快照校验：payload {protocol.STATUS_SNAPSHOT_BYTES}B 编码/解码与固定向量逐字节一致")
    print("  C 板旧调参固定向量：通过；不作为其他项目参数数量的依据")
    print(f"  当前项目 RAM 参数：{len(project.PARAM_SLOTS)} 项，写请求 "
          f"{4 + 4 * len(project.PARAM_SLOTS)}B，快照 {8 + 4 * len(project.PARAM_SLOTS)}B")
    print(f"  IMU/姿态校验：0x44 快照 {protocol.IMU_SNAPSHOT_BYTES}B 与监视 "
          f"{protocol.IMU_MONITOR_BYTES}B、0x45 快照 {protocol.ATTITUDE_SNAPSHOT_BYTES}B 与自检 "
          f"{protocol.ATTITUDE_SELFTEST_BYTES}B（真机捕获）逐字节还原 + 字段语义抽查一致")
    print("  帧编解码、坏帧丢弃、噪声后重新对齐、payload 长度：通过")
    print(f"项目线格式对账（{project.NAME}：本工具声明 vs 该固件仓库头文件）：")
    fails = []
    for state, text in project.contract_checks():
        print(f"  [{state}] {text}")
        if state == projects.FAIL:
            fails.append(text)
    if fails:
        print(f"  失败 {len(fails)} 项：本工具与该固件的线格式不一致，先改代码再上板。")
        return 1
    return 0


def _make_progress(total: int):
    state = {"t0": time.monotonic(), "last": ""}

    def progress(done: int, _total: int):
        elapsed = max(1e-6, time.monotonic() - state["t0"])
        rate = done / elapsed / 1024.0
        line = f"  进度 {done * 100 // max(1, total):3d}%  {done}/{total} B  {rate:6.1f} KB/s"
        if line != state["last"]:
            sys.stdout.write("\r" + line)
            sys.stdout.flush()
            state["last"] = line

    return progress


def _confirm(args, project, baud, size: int, crc: int) -> bool:
    print("即将执行的操作：")
    print(f"  项目      {project.NAME}（{project.LABEL}）")
    print(f"  板端链路  {project.HOST_LINK}")
    if args.transport == "espnow_usb":
        print(f"  连接      ESP-NOW USB {args.port}（整帧发送，OTA块 {args.block_size}B）")
    elif args.transport == "serial":
        print(f"  连接      串口 {args.port} @ {baud} 8N1（有线）")
    else:
        print(f"  连接      TCP {args.host}:{args.tcp_port}（无线桥；桥的透传 UART 速率必须与板端一致）")
    print(f"  固件      {args.bin_path}")
    print(f"  镜像      补齐后 {size} 字节，CRC32 0x{crc:08X}")
    print(f"  目标      APP 区 0x08020000..0x080FFFFF（设备当前固件将被覆盖）")
    if args.yes:
        return True
    answer = input("确认开始升级？输入 y 继续：").strip().lower()
    return answer in ("y", "yes")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="RM F407 统一固件串口 OTA 上位机（锁步 + 逐块读回 + 整镜像 CRC32）")
    parser.add_argument("--list", action="store_true", help="列出可用串口")
    parser.add_argument("--selfcheck", action="store_true", help="协议自检（不需要硬件）")
    parser.add_argument("--project", choices=projects.PROJECT_NAMES,
                        default=projects.DEFAULT_PROJECT,
                        help="选择板型项目（默认 c_board）；业务号按项目解释，不要跨项目猜")
    parser.add_argument("--projects", action="store_true",
                        help="列出可选项目、各自链路/默认速率/固件仓库，然后退出")
    parser.add_argument("-p", "--port", help="串口号，如 COM9")
    # 没有 --baud：速率是板端固件里的固定值（项目的 DEFAULT_BAUD），上位机不能替板子改它。
    parser.add_argument("--transport", choices=("serial", "tcp", "espnow_usb"), default="serial",
                        help="serial 有线串口 / tcp Wi-Fi桥 / espnow_usb ESP-NOW USB")
    parser.add_argument("--host", default="rm-f407-bridge.local",
                        help="ESP32 地址（IP 或 rm-f407-bridge.local）；名字解析不了就用 IP")
    parser.add_argument("--tcp-port", type=int, default=3333, help="ESP32 TCP 端口")
    parser.add_argument("--timeout", type=float,
                        help="普通响应超时；串口默认 3 秒，TCP 默认 5 秒")
    parser.add_argument("--bin", dest="bin_path", help="要升级的 .bin 文件")
    parser.add_argument("--ping", action="store_true", help="只探测设备并退出")
    parser.add_argument("--status", action="store_true",
                        help="读取 APP 状态快照并退出（Bootloader 不支持）")
    parser.add_argument("--config", action="store_true",
                        help="读取 RAM 参数并与源码默认值对比")
    parser.add_argument("--set", action="append", metavar="NAME=VALUE",
                        help="修改 RAM 参数（可重复；复位后恢复默认值）")
    parser.add_argument("--config-reset", action="store_true", help="把 RAM 参数恢复成源码默认值")
    parser.add_argument("--config-export", metavar="PATH",
                        help="把当前参数保存到电脑端文件，并打印可固化的源码片段")
    parser.add_argument("--imu", action="store_true", help="读取当前 IMU 快照")
    parser.add_argument("--imu-calibrate", action="store_true",
                        help="设备静止时手动校准陀螺零偏（只在 RAM 生效）")
    parser.add_argument("--imu-export", metavar="PATH",
                        help="保存当前 IMU 快照并打印可固化的源码零偏")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--enter", dest="enter", action="store_true", default=None,
                       help="强制先请求 APP 进入升级")
    group.add_argument("--no-enter", dest="enter", action="store_false",
                       help="不请求进入升级（设备应已在 Bootloader 等待）")
    parser.add_argument("--yes", action="store_true", help="跳过确认提示")
    parser.add_argument("--retry-session", type=int, default=0,
                        help="整轮失败后自动重开会话的次数（默认 0：交给人再点一次）")
    parser.add_argument("--frame-retries", type=int, default=5,
                        help="单帧/单块的重发上限")
    parser.add_argument("--block-size", type=int,
                        help="OTA数据块4..512且4字节对齐；ESP-NOW USB默认512，其他默认256")
    parser.add_argument("--profile", type=int, default=0, help="目标 profile（预留）")
    parser.add_argument("--version", type=int, default=0, help="固件版本号（预留）")
    args = parser.parse_args(argv)

    if args.projects:
        _print_projects()
        return 0
    if args.list:
        _print_ports()
        return 0
    project = projects.load(args.project)
    from host_app.data import paths
    for key in ("config_export", "imu_export"):
        filename = getattr(args, key)
        if filename and not os.path.isabs(filename) and os.path.basename(filename) == filename:
            setattr(args, key, paths.export_path(project.NAME, filename))
    baud = project.DEFAULT_BAUD   # 固定值：改速率要改板端 .ioc 并重烧固件
    if args.selfcheck:
        return _run_selfcheck(project)
    if args.transport != "tcp" and not args.port:
        parser.error("需要 -p/--port（或用 --list 查看可用串口）")
    config_mode = bool(args.config or args.set or args.config_reset or args.config_export)
    imu_mode = bool(args.imu or args.imu_calibrate or args.imu_export)
    if not args.ping and not args.status and not config_mode and not imu_mode and not args.bin_path:
        parser.error("需要 --bin 指定固件，或用 --ping / --status / --config 只做读取")

    normal_timeout = args.timeout if args.timeout is not None else (
        5.0 if args.transport == "tcp" else 3.0)
    if normal_timeout <= 0.0:
        parser.error("--timeout 必须大于 0")
    if args.block_size is None:
        args.block_size = protocol.OTA_BLOCK_BYTES if args.transport == "espnow_usb" else 256
    if not 4 <= args.block_size <= protocol.OTA_BLOCK_BYTES or (args.block_size & 3):
        parser.error("--block-size 必须在 4..512 且为4字节倍数")
    if args.transport == "tcp":
        if not 1 <= args.tcp_port <= 65535:
            parser.error("--tcp-port 必须在 1..65535")
        transport = TcpTransport(args.host, args.tcp_port, timeout=0.2)
    elif args.transport == "espnow_usb":
        transport = SerialTransport(args.port, baud, timeout=0.2, write_chunk=0, write_gap=0)
    else:
        transport = SerialTransport(args.port, baud, timeout=0.2)
    try:
        transport.open()
    except TransportError as exc:
        print(f"[错误] {exc}")
        return 2

    host = OtaHost(transport, log=lambda m: print(f"  {m}"),
                   frame_retries=args.frame_retries,
                   session_restarts=args.retry_session,
                   block_bytes=args.block_size,
                   host_timeout=normal_timeout, param_slots=project.PARAM_SLOTS)

    try:
        if args.transport == "espnow_usb":
            time.sleep(2.0)  # 本地原生USB可能重启C3，等待桥会话恢复。
        if args.ping:
            caps = host.ping()
            if caps is None:
                print("设备无响应：请确认串口号、波特率，或上电长按按键进入 Bootloader。")
                return 3
            state = host.probe_state()
            print(f"项目：{project.NAME}（{project.LABEL}）；板端链路 {project.HOST_LINK}；"
                  f"串口 {baud} 8N1")
            print(f"设备在线：协议版本 {caps[0]}，数据块上限 {caps[1]}；"
                  f"当前状态 {state}")
            return 0

        if imu_mode:
            return _run_imu(host, args, project)

        if config_mode:
            return _run_config(host, args, project)

        if args.status:
            snapshot = host.status()
            if snapshot is None:
                print("设备没有返回状态快照：可能停在 Bootloader（不实现调参/状态段）或未响应。")
                return 3
            _print_status(snapshot)
            return 0

        with open(args.bin_path, "rb") as fp:
            raw = fp.read()

        data, size, crc = protocol.prepare_image(raw)
        if not _confirm(args, project, baud, size, crc):
            print("已取消。")
            return 0

        allow_enter = True if args.enter is None else args.enter
        host.ensure_bootloader(allow_enter=allow_enter)

        t0 = time.monotonic()
        host.upgrade(raw, profile=args.profile, version=args.version,
                     prepared=(data, size, crc))
        elapsed = time.monotonic() - t0
        print()
        print(f"升级完成：{size} 字节，用时 {elapsed:.1f} 秒，"
              f"平均 {size / max(1e-6, elapsed) / 1024.0:.1f} KB/s，"
              f"帧重发 {host.frame_retries_used} 次")

        time.sleep(1.0)
        caps = host.ping()
        if caps is not None and host.probe_state() != "bootloader":
            print("已确认新固件在运行（设备响应探测且不在 Bootloader）。")
        else:
            print("提示：设备尚未响应探测，请手动确认新固件是否已运行。")
        return 0

    except OtaSessionFailed as exc:
        print(f"[升级失败] {exc}")
        print("设备仍停在 Bootloader 原地等待：直接重新运行本命令即可，"
              "不需要复位、不需要按键。")
        return 4
    except OtaRetryable as exc:
        print(f"[本轮失败] {exc}")
        print("设备仍停在 Bootloader 原地等待：直接重新运行本命令即可。")
        return 4
    except OtaError as exc:
        print(f"[错误] {exc}")
        return 5
    except (TransportError, OSError) as exc:
        print(f"[串口错误] {exc}")
        return 2
    except KeyboardInterrupt:
        print("\n用户中断。")
        return 1
    finally:
        transport.close()


if __name__ == "__main__":
    sys.exit(main())
