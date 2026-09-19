"""6轴参数快照: 一次读全 6 轴的 ver/pid/org/conf/state, 存 CSV(阶段1清单第4节交付物)

用法: python zdt_snapshot.py
输出: 5.测试/测试记录/参数快照.csv
"""
import csv, os, types

from zdt_probe import make_bus, txrx, fmt_resp, READ_REGS, CONF_STATE

REGS = ("ver", "pid", "org", "conf", "state")
AXES = range(1, 7)  # 6 轴


def main():
    args = types.SimpleNamespace(bus="pcan", channel="PCAN_USBBUS1", bitrate=500000)
    bus = make_bus(args)
    out_path = os.path.normpath(os.path.join(
        os.path.dirname(__file__), "..", "..", "5.测试", "测试记录", "参数快照.csv"))
    with open(out_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["轴", "寄存器", "原始HEX"])
        for addr in AXES:
            for name in REGS:
                if name in READ_REGS:
                    raw = txrx(bus, addr, READ_REGS[name])
                else:
                    f1, f2 = CONF_STATE[name]
                    raw = txrx(bus, addr, f1, bytes([f2]))
                line = fmt_resp(name, raw)
                print(f"#{addr} {name}: {line}")
                w.writerow([addr, name, line])
    print(f"完成: {out_path}")


if __name__ == "__main__":
    main()
