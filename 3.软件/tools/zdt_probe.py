# -*- coding: utf-8 -*-
"""zdt_probe.py —— ZDT_X42_V2 闭环驱动器 CAN 调测工具（阶段1用）

协议依据: 6.文档/ZDT_X42_CAN协议说明.md（提取自官方 STM32F1 例程）
依赖: pip install python-can

用法示例:
  Linux (SocketCAN, PCAN-USB 内核自带 peak_usb 驱动):
    python zdt_probe.py scan
    python zdt_probe.py read 1 ver
    python zdt_probe.py enable 1
    python zdt_probe.py move 1 360 --vel 120 --acc 200
    python zdt_probe.py monitor 1 --csv 5.测试/测试记录/单关节-功能验证.csv
  Windows (PEAK 官方驱动 + PCANBasic.dll):
    python zdt_probe.py --bus pcan --channel PCAN_USBBUS1 read 1 cpos
    python zdt_probe.py --bus pcan --channel PCAN_USBBUS1 dump --secs 5

注意: 读回数值的解码为初步实现(字节序/缩放因子), 阶段1需与官方上位机对照校准。
波特率: X42 的 CAN 波特率为 500kbps(官方 STM32F1 例程 board.c 配置), 本工具默认 500k,
与 PcanView / ZDT CAN 上位机一致。
"""
import argparse
import csv
import struct
import sys
import time

import can

# ---------- 读寄存器表 ----------
READ_REGS = {
    "ver": 0x1F, "rl": 0x20, "pid": 0x21, "org": 0x22,
    "vbus": 0x24, "cbus": 0x26, "cpha": 0x27, "enc": 0x29,
    "cpul": 0x30, "encl": 0x31, "tpul": 0x32, "tpos": 0x33,
    "opos": 0x34, "vel": 0x35, "cpos": 0x36, "perr": 0x37,
    "temp": 0x39, "sflag": 0x3A, "oflag": 0x3B,
}
CONF_STATE = {"conf": (0x42, 0x6C), "state": (0x43, 0x7A)}

# 缩放因子: 名称 -> (字节数, 除数, 单位, 载荷首字节是否为符号位)
# 响应结构(台架实测确认): Data = [功能码回显, 载荷…, 0x6B尾字节]
# 缩放/字节序已与 X57 说明书 Rev1.0 §7.2.2 全部示例逐条核对(2026-09-19)
DECODE = {
    "vbus": (2, 1000, "V", False),   # 实测 5C17 = 23575 mV = 23.58V; 说明书 5C6A = 23658mV ✓
    "cbus": (2, 1, "mA", False),     # 说明书: 0x0080 = 128mA ✓
    "cpha": (2, 1, "mA", False),     # 说明书: 0x0273 = 627mA ✓
    "vel": (2, 10, "RPM", True),     # 说明书: 01 4E20 = -2000.0RPM (符号字节 + u16 BE)
    "perr": (4, 100, "°", True),     # 说明书: 01 00000008 = -0.08° (符号字节 + u32 BE, ÷100)
    "tpos": (4, 10, "°", True),      # 位置类: 符号字节 + u32 BE (°×10)
    "opos": (4, 10, "°", True),
    "cpos": (4, 10, "°", True),
    "temp": (1, 1, "℃", True),      # 说明书: 00 21 = +33℃ (符号字节 + u8)
}


def decode_value(name, raw):
    """按响应结构解码: 跳过功能码回显、去尾 0x6B、按符号位取符号"""
    if name not in DECODE:
        return None
    n, div, unit, signed = DECODE[name]
    payload = raw[1:]
    if payload and payload[-1] == 0x6B:
        payload = payload[:-1]
    if len(payload) < n + (1 if signed else 0):
        return None
    if signed:
        sign, body = payload[0], payload[1:1 + n]
        val = int.from_bytes(body, "big")
        if sign:
            val = -val
    else:
        val = int.from_bytes(payload[:n], "big")
    return f"{val/div:.2f}{unit}"

# PCANBasic TPCANStatus 状态位(仅 pcan 后端有意义; socketcan 后端无 status 方法)
PCAN_STATUS_BITS = {
    0x01: "发送缓冲满", 0x02: "接收缓冲溢出",
    0x04: "总线轻度错误(BUSLIGHT)", 0x08: "总线重度错误(BUSHEAVY)",
    0x10: "总线关闭(BUSOFF)", 0x20: "检测到总线错误",
}


def bus_status_text(bus):
    """读总线错误状态并转成可读文本; 不支持时返回空串"""
    if not hasattr(bus, "status"):
        return ""
    try:
        st = bus.status()
    except Exception:
        return ""
    if not st:
        return ""
    bits = [name for mask, name in PCAN_STATUS_BITS.items() if st & mask]
    return f"总线状态 0x{st:04X}: {', '.join(bits) or '未知状态位'}"


def encode_cmd(addr, func, params=b""):
    """按协议分包: ExtId=(addr<<8)|pack, Data=[func]+参数(每帧最多7字节)
    参数末尾自动补 0x6B 校验尾字节(官方 can_SendCmd 每条命令都带, 实测必须)"""
    payload = bytes([func]) + bytes(params) + b"\x6B"
    frames = []
    for pack in range(0, (len(payload) + 5) // 7):  # 帧数 = ceil((len-1)/7)
        chunk = payload[1 + pack * 7: 1 + (pack + 1) * 7]
        frames.append(can.Message(
            arbitration_id=(addr << 8) | pack,
            is_extended_id=True,
            data=bytes([func]) + chunk,
        ))
    return frames


def make_bus(args):
    channel = args.channel
    if args.bus == "socketcan" and not channel:
        channel = "can0"
    elif args.bus == "pcan" and not channel:
        channel = "PCAN_USBBUS1"  # PCAN-USB 默认通道
    # 注意: python-can >= 4.2 的 Bus() 签名为 Bus(channel, interface, ...),
    # 第一个位置参数是 channel, 与旧式 Bus(interface, channel, ...) 不同。
    # 必须全用关键字传参, 否则会把 bustype 误当 channel 并触发
    # "Bus() got multiple values for argument 'channel'"。
    return can.interface.Bus(interface=args.bus, channel=channel, bitrate=args.bitrate)


def txrx(bus, addr, func, params=b"", timeout=0.1):
    """发送命令并收集响应: 按 ExtId>>8==addr 匹配, 多包按包序号拼接"""
    for f in encode_cmd(addr, func, params):
        bus.send(f)
    data, pack, deadline = {}, 0, time.time() + timeout
    while time.time() < deadline:
        msg = bus.recv(timeout=0.02)
        if msg is None:
            continue
        if msg.is_extended_id and (msg.arbitration_id >> 8) == addr:
            data[msg.arbitration_id & 0xFF] = msg.data
            if len(data) == 1 and msg.arbitration_id & 0xFF == 0 and len(msg.data) < 8:
                break  # 单包短响应直接返回
            deadline = time.time() + 0.05  # 收到包后延长等待后续分包
    if not data:
        return None
    return b"".join(data[i] for i in sorted(data))


def fmt_resp(name, raw):
    if raw is None:
        return "无响应(超时)"
    s = " ".join(f"{b:02X}" for b in raw)
    dec = decode_value(name, raw)
    if dec:
        return f"{s}  解码: {dec}(已按说明书校准)"
    return s


def cmd_read(args, bus):
    for name in (args.regs or ["ver"]):
        if name in READ_REGS:
            # 读命令 = [功能码, 0x6B] 两字节(0x6B 由 encode_cmd 自动补)
            raw = txrx(bus, args.addr, READ_REGS[name])
            print(f"#{args.addr} {name}(0x{READ_REGS[name]:02X}): {fmt_resp(name, raw)}")
        elif name in CONF_STATE:
            f1, f2 = CONF_STATE[name]
            raw = txrx(bus, args.addr, f1, bytes([f2]))
            print(f"#{args.addr} {name}(0x{f1:02X} 0x{f2:02X}): {fmt_resp(name, raw)}")
        else:
            print(f"未知寄存器: {name} (可用: {sorted(set(READ_REGS)|set(CONF_STATE))})")


def status_text(raw):
    """写命令响应: Data=[功能码回显, 状态, 0x6B]; 02=正确, E2=条件不满足, 00/EE=命令错误(说明书)"""
    if raw is None:
        return "无响应(超时)"
    if len(raw) >= 2:
        s = raw[1]
        if s == 0x02:
            return "OK"
        if s == 0xE2:
            return "条件不满足(如未使能/堵转保护)"
        if s == 0x12:
            return "已执行(实测: 0x9A回零响应, 回零完成后cpos归零)"
        if s in (0x00, 0x86, 0xEE):
            return "命令错误"
        return f"状态 0x{s:02X}(未知)"
    return " ".join(f"{b:02X}" for b in raw)


def cmd_enable(args, bus):
    # 台架实测(2026-09-19)+说明书: 使能 F3 AB 01 00 6B / 失能 F3 AB 00 00 6B
    # 0xAB 是辅助码(Data[1]), 不能省; 0x6B 由 encode_cmd 自动补
    raw = txrx(bus, args.addr, 0xF3, bytes([0xAB, 0 if args.off else 1, 0]))
    print(f"#{args.addr} 已{'关闭' if args.off else '使能'}电机 ({status_text(raw)})")


def cmd_stop(args, bus):
    txrx(bus, args.addr, 0xFE, bytes([0x98, 1 if args.sync else 0]))
    print(f"#{args.addr} 立即停止")


def cmd_jog(args, bus):
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHHB", 1 if args.dir else 0, 0, vel, 0)
    raw = txrx(bus, args.addr, 0xF6, params)
    print(f"#{args.addr} 速度模式: {'CCW' if args.dir else 'CW'} {args.vel:.1f} RPM "
          f"({status_text(raw)}, 按 Ctrl+C 停, 需手动 stop)")


def cmd_torque(args, bus):
    torque = min(4000, abs(args.ma))
    params = struct.pack(">BHHB", 1 if args.neg else 0, args.ramp, torque, 0)
    raw = txrx(bus, args.addr, 0xF5, params)
    print(f"#{args.addr} 力矩模式: {('-' if args.neg else '+')}{torque} mA, 斜率 {args.ramp} mA/s ({status_text(raw)})")


def cmd_move(args, bus):
    """梯形曲线位置模式(驱动内插补)"""
    pos = abs(int(round(args.deg * 10)))
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHHHIBB", 1 if args.dir else 0, args.acc, args.dec,
                         vel, pos, 0 if args.rel else 1, 1 if args.sync else 0)
    raw = txrx(bus, args.addr, 0xFD, params)
    print(f"#{args.addr} 梯形位置: {args.deg:.1f}° {'(相对)' if args.rel else '(绝对)'}, "
          f"最大 {args.vel:.1f} RPM, acc={args.acc} dec={args.dec} RPM/s, "
          f"{'已入同步队列, 发 sync 触发' if args.sync else '立即执行'} ({status_text(raw)})")


def cmd_bypass(args, bus):
    """直通限速位置模式"""
    pos = abs(int(round(args.deg * 10)))
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHIBB", 1 if args.dir else 0, vel, pos,
                         0 if args.rel else 1, 1 if args.sync else 0)
    raw = txrx(bus, args.addr, 0xFB, params)
    print(f"#{args.addr} 直通限速位置: {args.deg:.1f}° ({status_text(raw)})")


def cmd_home(args, bus):
    raw = txrx(bus, args.addr, 0x9A, bytes([args.mode, 1 if args.sync else 0]))
    print(f"#{args.addr} 触发回零(模式{args.mode}) ({status_text(raw)})")


def cmd_simple(args, bus):
    commands = {
        "clear": (0x0A, b"\x6D"),       # 当前位置清零
        "unclog": (0x0E, b"\x52"),      # 解除堵转保护
        "calib": (0x06, b"\x45"),       # 触发编码器校准(说明书)
        "factory": (0x0F, b"\x5F"),     # 恢复出厂设置(危险: 清空全部参数)
        "sync": (0xFF, b"\x66"),        # 多机同步触发
        "home-set": (0x93, b"\x88\x01"),  # 设单圈零点(存储)
        "home-abort": (0x9C, b"\x48"),  # 强制退出回零
    }
    func, params = commands[args.simple]
    raw = txrx(bus, args.addr, func, params)
    print(f"#{args.addr} {args.simple} ({status_text(raw)})")


def cmd_scan(args, bus):
    found = []
    for addr in range(1, 33):
        raw = txrx(bus, addr, 0x1F, timeout=0.05)
        if raw:
            found.append((addr, raw))
            print(f"发现电机 #{addr}: {fmt_resp('ver', raw)}")
    if not found:
        print("未发现任何电机。检查: CAN 接线(R/A/H, T/B/L)、终端电阻、ZDT_CAN 模块、P_Serial=CAN1_MAP")
    s = bus_status_text(bus)
    if s:
        print(s)


def cmd_dump(args, bus):
    """裸帧监听: 打印总线上所有帧, 诊断物理层/协议问题用"""
    print(f"监听 {args.secs}s (Ctrl+C 提前结束) ...")
    s = bus_status_text(bus)
    if s:
        print(s)
    n, deadline = 0, time.time() + args.secs
    try:
        while time.time() < deadline:
            msg = bus.recv(timeout=0.05)
            if msg is None:
                continue
            n += 1
            ts = f"{time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d}"
            if msg.is_error_frame:
                print(f"[{ts}] <总线错误帧>")
                continue
            kind = "EXT" if msg.is_extended_id else "STD"
            data = " ".join(f"{b:02X}" for b in msg.data) or "(空)"
            print(f"[{ts}] {kind} ID={msg.arbitration_id:08X} "
                  f"(addr={msg.arbitration_id >> 8:3d}, pack={msg.arbitration_id & 0xFF:2d}) "
                  f"DLC={msg.dlc} [{data}]")
    except KeyboardInterrupt:
        pass
    s = bus_status_text(bus)
    if s:
        print(s)
    print(f"共收到 {n} 帧" + ("" if n else
          " —— 总线上无任何帧, 检查: 驱动器上电 / ZDT_CAN 模块 / P_Serial=CAN1_MAP / 接线 / 终端电阻 / 波特率"))


def cmd_monitor(args, bus):
    regs = [("cpos", "位置°"), ("vel", "转速RPM"), ("perr", "误差°"),
            ("cpha", "相电流mA"), ("temp", "温度℃"), ("vbus", "母线V")]
    out = None
    if args.csv:
        out = open(args.csv, "w", newline="", encoding="utf-8-sig")
        writer = csv.writer(out)
        writer.writerow(["时间", "地址", "参数", "原始HEX", "解码值"])
    print("Ctrl+C 结束")
    try:
        while True:
            t = time.strftime("%H:%M:%S")
            for name, label in regs:
                raw = txrx(bus, args.addr, READ_REGS[name])
                if raw is None:
                    print(f"{t} #{args.addr} {name}: 无响应")
                    continue
                s = " ".join(f"{b:02X}" for b in raw)
                dec = decode_value(name, raw) or ""
                print(f"{t} #{args.addr} {label}: {dec:>12}  [{s}]")
                if out:
                    writer.writerow([t, args.addr, label, s, dec])
            if args.once:
                break
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()


def main():
    ap = argparse.ArgumentParser(description="ZDT_X42_V2 CAN 调测工具")
    ap.add_argument("--bus", default="socketcan", help="python-can 总线类型: socketcan(默认) / pcan(Windows PCAN-USB)")
    ap.add_argument("--channel", default=None, help="通道: socketcan 默认 can0; pcan 默认 PCAN_USBBUS1")
    ap.add_argument("--bitrate", type=int, default=500000, help="CAN 波特率, 默认 500kbps(X42 官方例程波特率)")
    sub = ap.add_subparsers(dest="cmd")

    p = sub.add_parser("scan", help="扫描总线上 1~32 号电机")
    p.set_defaults(fn=cmd_scan)

    p = sub.add_parser("dump", help="裸帧监听, 诊断总线(物理层/协议)")
    p.add_argument("--secs", type=float, default=5, help="监听时长 s (默认 5)")
    p.set_defaults(fn=cmd_dump)

    p = sub.add_parser("read", help="读寄存器")
    p.add_argument("addr", type=int, help="电机地址")
    p.add_argument("regs", nargs="+", help="寄存器名: ver/rl/pid/org/vbus/cbus/cpha/enc/cpul/encl/tpul/tpos/opos/vel/cpos/perr/temp/sflag/oflag/conf/state")
    p.set_defaults(fn=cmd_read)

    p = sub.add_parser("enable", help="使能电机")
    p.add_argument("addr", type=int)
    p.add_argument("--off", action="store_true", help="关闭使能")
    p.set_defaults(fn=cmd_enable)

    p = sub.add_parser("stop", help="立即停止")
    p.add_argument("addr", type=int)
    p.add_argument("--sync", action="store_true")
    p.set_defaults(fn=cmd_stop)

    p = sub.add_parser("jog", help="速度模式点动(发完即停不下来, 记得再发 stop)")
    p.add_argument("addr", type=int)
    p.add_argument("vel", type=float, help="转速 RPM")
    p.add_argument("--dir", type=int, default=0, help="1=CCW")
    p.set_defaults(fn=cmd_jog)

    p = sub.add_parser("torque", help="力矩模式(实验)")
    p.add_argument("addr", type=int)
    p.add_argument("ma", type=int, help="力矩 mA (0~4000)")
    p.add_argument("--neg", action="store_true", help="负方向")
    p.add_argument("--ramp", type=int, default=100, help="斜率 mA/s")
    p.set_defaults(fn=cmd_torque)

    p = sub.add_parser("move", help="梯形曲线位置模式(驱动内插补)")
    p.add_argument("addr", type=int)
    p.add_argument("deg", type=float, help="角度 °")
    p.add_argument("--vel", type=float, default=120, help="最大速度 RPM")
    p.add_argument("--acc", type=int, default=200, help="加速度 RPM/s")
    p.add_argument("--dec", type=int, default=200, help="减速度 RPM/s")
    p.add_argument("--dir", type=int, default=0, help="1=CCW")
    p.add_argument("--rel", action="store_true", help="相对位置(默认绝对)")
    p.add_argument("--sync", action="store_true", help="入同步队列, 等 sync 命令触发")
    p.set_defaults(fn=cmd_move)

    p = sub.add_parser("bypass", help="直通限速位置模式")
    p.add_argument("addr", type=int)
    p.add_argument("deg", type=float)
    p.add_argument("--vel", type=float, default=120)
    p.add_argument("--dir", type=int, default=0)
    p.add_argument("--rel", action="store_true")
    p.add_argument("--sync", action="store_true")
    p.set_defaults(fn=cmd_bypass)

    p = sub.add_parser("home", help="触发回零")
    p.add_argument("addr", type=int)
    p.add_argument("--mode", type=int, default=0, help="0=单圈就近 1=单圈方向 2=多圈无限位碰撞 3=多圈有限位开关")
    p.add_argument("--sync", action="store_true")
    p.set_defaults(fn=cmd_home)

    p = sub.add_parser("simple", help="简单命令")
    p.add_argument("addr", type=int)
    p.add_argument("simple", choices=["clear", "unclog", "calib", "factory", "sync", "home-set", "home-abort"])
    p.set_defaults(fn=cmd_simple)

    p = sub.add_parser("monitor", help="轮询监视并可选写 CSV")
    p.add_argument("addr", type=int)
    p.add_argument("--csv", default=None, help="CSV 输出路径")
    p.add_argument("--interval", type=float, default=0.2, help="轮询间隔 s")
    p.add_argument("--once", action="store_true", help="只采一轮")
    p.set_defaults(fn=cmd_monitor)

    args = ap.parse_args()
    if not args.cmd:
        ap.print_help()
        return
    try:
        bus = make_bus(args)
    except Exception as e:
        print(f"打开总线失败: {e}")
        print("  Linux: 先 ip link set can0 type can bitrate 500000 && ip link set up can0")
        print("  Windows PCAN: --bus pcan --channel PCAN_USBBUS1 (需装 PEAK 驱动 + PCANBasic.dll)")
        sys.exit(1)
    try:
        args.fn(args, bus)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
