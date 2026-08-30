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

注意: 读回数值的解码为初步实现(字节序/缩放因子), 阶段1需与官方上位机对照校准。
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

# 缩放因子（初步，待与上位机校准）: 名称 -> (字节数, 除数, 单位)
DECODE = {
    "vbus": (2, 100, "V"), "cbus": (2, 1, "mA"), "cpha": (2, 1, "mA"),
    "vel": (2, 10, "RPM"), "perr": (2, 10, "°"),
    "tpos": (4, 10, "°"), "opos": (4, 10, "°"), "cpos": (4, 10, "°"),
    "temp": (1, 1, "℃"),
}


def encode_cmd(addr, func, params=b""):
    """按协议分包: ExtId=(addr<<8)|pack, Data=[func]+参数(每帧最多7字节)"""
    payload = bytes([func]) + bytes(params)
    frames = []
    for pack in range(0, (len(payload) + 6) // 7):
        chunk = payload[1 + pack * 7: 1 + (pack + 1) * 7]
        frames.append(can.Message(
            arbitration_id=(addr << 8) | pack,
            is_extended_id=True,
            data=bytes([func]) + chunk,
        ))
    return frames


def make_bus(args):
    kwargs = {"channel": args.channel, "bitrate": args.bitrate}
    if args.bus == "socketcan":
        if not args.channel:
            kwargs["channel"] = "can0"
    elif args.bus == "pcan" and not args.channel:
        kwargs["channel"] = "PCAN_USBBUS1"  # PCAN-USB 默认通道
    return can.interface.Bus(args.bus, **kwargs)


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
    if name in DECODE:
        n, div, unit = DECODE[name]
        if len(raw) >= n:
            val = int.from_bytes(raw[:n], "big")
            return f"{s}  解码: {val/div:.2f}{unit}(初步,待校准)"
    return s


def cmd_read(args, bus):
    for name in (args.regs or ["ver"]):
        if name in READ_REGS:
            raw = txrx(bus, args.addr, READ_REGS[name])
            print(f"#{args.addr} {name}(0x{READ_REGS[name]:02X}): {fmt_resp(name, raw)}")
        elif name in CONF_STATE:
            f1, f2 = CONF_STATE[name]
            raw = txrx(bus, args.addr, f1, bytes([f2]))
            print(f"#{args.addr} {name}(0x{f1:02X} 0x{f2:02X}): {fmt_resp(name, raw)}")
        else:
            print(f"未知寄存器: {name} (可用: {sorted(set(READ_REGS)|set(CONF_STATE))})")


def cmd_enable(args, bus):
    txrx(bus, args.addr, 0xF3, bytes([0 if args.off else 1, 0]))
    print(f"#{args.addr} 已{'关闭' if args.off else '使能'}电机")


def cmd_stop(args, bus):
    txrx(bus, args.addr, 0xFE, bytes([0x98, 1 if args.sync else 0]))
    print(f"#{args.addr} 立即停止")


def cmd_jog(args, bus):
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHHB", 1 if args.dir else 0, 0, vel, 0)
    txrx(bus, args.addr, 0xF6, params)
    print(f"#{args.addr} 速度模式: {'CCW' if args.dir else 'CW'} {args.vel:.1f} RPM (按 Ctrl+C 停, 需手动 stop)")


def cmd_torque(args, bus):
    torque = min(4000, abs(args.ma))
    params = struct.pack(">BHHB", 1 if args.neg else 0, args.ramp, torque, 0)
    txrx(bus, args.addr, 0xF5, params)
    print(f"#{args.addr} 力矩模式: {('-' if args.neg else '+')}{torque} mA, 斜率 {args.ramp} mA/s")


def cmd_move(args, bus):
    """梯形曲线位置模式(驱动内插补)"""
    pos = abs(int(round(args.deg * 10)))
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHHHIBB", 1 if args.dir else 0, args.acc, args.dec,
                         vel, pos, 0 if args.rel else 1, 1 if args.sync else 0)
    txrx(bus, args.addr, 0xFD, params)
    print(f"#{args.addr} 梯形位置: {args.deg:.1f}° {'(相对)' if args.rel else '(绝对)'}, "
          f"最大 {args.vel:.1f} RPM, acc={args.acc} dec={args.dec} RPM/s, "
          f"{'已入同步队列, 发 sync 触发' if args.sync else '立即执行'}")


def cmd_bypass(args, bus):
    """直通限速位置模式"""
    pos = abs(int(round(args.deg * 10)))
    vel = abs(int(round(args.vel * 10)))
    params = struct.pack(">BHIBB", 1 if args.dir else 0, vel, pos,
                         0 if args.rel else 1, 1 if args.sync else 0)
    txrx(bus, args.addr, 0xFB, params)
    print(f"#{args.addr} 直通限速位置: {args.deg:.1f}°")


def cmd_home(args, bus):
    txrx(bus, args.addr, 0x9A, bytes([args.mode, 1 if args.sync else 0]))
    print(f"#{args.addr} 触发回零(模式{args.mode})")


def cmd_simple(args, bus):
    commands = {
        "clear": (0x0A, b"\x6D"),       # 当前位置清零
        "unclog": (0x0E, b"\x52"),      # 解除堵转保护
        "sync": (0xFF, b"\x66"),        # 多机同步触发
        "home-set": (0x93, b"\x88\x01"),  # 设单圈零点(存储)
        "home-abort": (0x9C, b"\x48"),  # 强制退出回零
    }
    func, params = commands[args.simple]
    txrx(bus, args.addr, func, params)
    print(f"#{args.addr} {args.simple} 已发送")


def cmd_scan(args, bus):
    found = []
    for addr in range(1, 33):
        raw = txrx(bus, addr, 0x1F, timeout=0.05)
        if raw:
            found.append((addr, raw))
            print(f"发现电机 #{addr}: {fmt_resp('ver', raw)}")
    if not found:
        print("未发现任何电机。检查: CAN 接线(R/A/H, T/B/L)、终端电阻、ZDT_CAN 模块、P_Serial=CAN1_MAP")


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
                dec = ""
                if name in DECODE:
                    n, div, unit = DECODE[name]
                    if len(raw) >= n:
                        dec = f"{int.from_bytes(raw[:n],'big')/div:.2f}{unit}"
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
    ap.add_argument("--bitrate", type=int, default=1000000, help="CAN 波特率, 默认 1Mbps")
    sub = ap.add_subparsers(dest="cmd")

    p = sub.add_parser("scan", help="扫描总线上 1~32 号电机")
    p.set_defaults(fn=cmd_scan)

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
    p.add_argument("simple", choices=["clear", "unclog", "sync", "home-set", "home-abort"])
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
        print("  Linux: 先 ip link set can0 type can bitrate 1000000 && ip link set up can0")
        print("  Windows PCAN: --bus pcan --channel PCAN_USBBUS1 (需装 PEAK 驱动 + PCANBasic.dll)")
        sys.exit(1)
    try:
        args.fn(args, bus)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
