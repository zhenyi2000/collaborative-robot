# -*- coding: utf-8 -*-
"""zdt_listen.py —— PCAN 总线监听 + 物理层诊断工具

用于排查 read/scan 无响应问题:
  1) 纯监听: 看总线上是否有帧流动(驱动器上电一般会周期性发帧)
  2) --tx 发送探测帧并检查总线错误状态, 区分物理层问题:
     - 发帧后 status_string 报 TX error / Bus Off -> 接线断/无终端电阻/驱动未上电(无人ACK)
     - status OK 但仍收不到响应 -> 物理层正常, 问题在地址/波特率/协议层

用法(Windows PCAN):
  python zdt_listen.py 5                  # 监听5秒, 只看
  python zdt_listen.py 5 --tx             # 发探测帧(读地址1 ver) + 看总线状态
  python zdt_listen.py 5 --tx --bitrate 500000   # 换波特率
  python zdt_listen.py 5 --tx --addr 2    # 探测2号机
"""
import argparse
import time

import can


def main():
    ap = argparse.ArgumentParser(description="监听 PCAN 总线并诊断物理层状态")
    ap.add_argument("seconds", nargs="?", type=float, default=3, help="监听时长(秒), 默认3")
    ap.add_argument("--channel", default="PCAN_USBBUS1", help="PCAN 通道, 默认 PCAN_USBBUS1")
    ap.add_argument("--bitrate", type=int, default=500000, help="CAN 波特率, 默认 500kbps")
    ap.add_argument("--tx", action="store_true", help="周期性发探测帧(读指定地址 ver)")
    ap.add_argument("--addr", type=int, default=1, help="探测的电机地址, 默认1")
    args = ap.parse_args()

    bus = can.interface.Bus(interface="pcan", channel=args.channel, bitrate=args.bitrate)
    print(f"总线已打开: pcan {args.channel} @ {args.bitrate // 1000}kbps, "
          f"监听 {args.seconds}s (Ctrl+C 提前结束)")
    if args.tx:
        print(f"探测帧: EXT ID=0x{args.addr << 8:03X} data=1F 6B (读地址{args.addr} ver, 每0.5s发一次)")

    deadline = time.time() + args.seconds
    n_rx = 0
    last_status = None
    try:
        while time.time() < deadline:
            if args.tx:
                try:
                    bus.send(can.Message(arbitration_id=(args.addr << 8) | 0,
                                         is_extended_id=True, data=b"\x1F\x6B"))
                    # 发送后立即读总线状态: 若物理层断开/无人ACK, 会出现 TX error / Bus Off
                    st = bus.status_string()
                    state = str(bus.state).split(".")[-1]
                    if st != last_status:
                        print(f"[{time.strftime('%H:%M:%S')}] 总线状态: {state} | {st}"
                              + ("  <-- 异常: 检查接线/终端电阻/驱动供电" if st != "OK" else ""))
                        last_status = st
                    if "BUS_OFF" in st.upper() or str(bus.state) == "BusState.BUS_OFF":
                        print("  检测到 Bus Off, 尝试 reset...")
                        bus.reset()
                except Exception as e:
                    print(f"发送异常: {type(e).__name__}: {e}")
            msg = bus.recv(timeout=0.2)
            if msg is None:
                continue
            n_rx += 1
            kind = "EXT" if msg.is_extended_id else "STD"
            data = " ".join(f"{b:02X}" for b in msg.data)
            print(f"[{time.strftime('%H:%M:%S')}] {kind} ID=0x{msg.arbitration_id:08X} "
                  f"DLC={msg.dlc} data={data}")
    except KeyboardInterrupt:
        pass
    finally:
        bus.shutdown()
    print(f"共收到 {n_rx} 帧" + ("  <- 总线上完全没有帧流动!" if n_rx == 0 else ""))


if __name__ == "__main__":
    main()
