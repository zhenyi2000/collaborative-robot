# -*- coding: utf-8 -*-
"""生成参数核算表.xlsx —— 阶段0.2 电气参数核算
用法: python make_budget_xlsx.py
输出: 同目录 参数核算表.xlsx
颜色约定: 黄色=手动填写(铭牌/CAD/厂家手册/实测), 绿色=公式自动计算
"""
import os
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
from openpyxl.formatting.rule import CellIsRule

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "参数核算表.xlsx")

# ---------- 样式 ----------
F_HEADER = Font(name="微软雅黑", size=11, bold=True, color="FFFFFF")
F_NORMAL = Font(name="微软雅黑", size=10)
F_BOLD   = Font(name="微软雅黑", size=10, bold=True)
F_NOTE   = Font(name="微软雅黑", size=9, color="595959")

FILL_HEADER = PatternFill("solid", fgColor="4472C4")
FILL_INPUT  = PatternFill("solid", fgColor="FFF2CC")   # 黄: 手动填写
FILL_CALC   = PatternFill("solid", fgColor="E2EFDA")   # 绿: 公式
FILL_SEC    = PatternFill("solid", fgColor="DDEBF7")   # 蓝: 分节标题

THIN = Side(style="thin", color="BFBFBF")
BORDER = Border(left=THIN, right=THIN, top=THIN, bottom=THIN)
CENTER = Alignment(horizontal="center", vertical="center", wrap_text=True)
LEFT   = Alignment(horizontal="left", vertical="center", wrap_text=True)

# 判定条件格式: 绿(>=1.5) / 黄(1~1.5) / 红(<1)
CF_RULES = [
    CellIsRule(operator="greaterThanOrEqual", formula=["1.5"],
               fill=PatternFill("solid", fgColor="C6EFCE"),
               font=Font(color="006100", size=10)),
    CellIsRule(operator="between", formula=["1", "1.5"],
               fill=PatternFill("solid", fgColor="FFEB9C"),
               font=Font(color="9C6500", size=10)),
    CellIsRule(operator="lessThan", formula=["1"],
               fill=PatternFill("solid", fgColor="FFC7CE"),
               font=Font(color="9C0006", size=10)),
]

JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]  # 列 C..H

def make_table(ws, rows, ncols, header):
    """rows: [(label, unit, kind, value|None, fmt, note)], kind in {'in','calc','sec'}"""
    ws.append([header] + ["单位"] + JOINTS + ["说明"])
    for c in range(1, ncols + 1):
        cell = ws.cell(row=1, column=c)
        cell.font = F_HEADER; cell.fill = FILL_HEADER
        cell.alignment = CENTER; cell.border = BORDER
    r = 2
    for label, unit, kind, value, fmt, note in rows:
        ws.cell(row=r, column=1, value=label)
        ws.cell(row=r, column=2, value=unit)
        for i in range(6):
            cell = ws.cell(row=r, column=3 + i)
            v = value[i] if isinstance(value, (list, tuple)) else value
            if kind == "calc" and v:
                cell.value = v.replace("$", chr(67 + i))  # $ -> 本列字母
            elif kind == "in":
                cell.value = v
            if fmt:
                cell.number_format = fmt
            cell.font = F_BOLD if kind == "sec" else F_NORMAL
            cell.fill = FILL_CALC if kind == "calc" else (FILL_INPUT if kind == "in" else FILL_SEC)
            cell.alignment = CENTER
            cell.border = BORDER
        note_cell = ws.cell(row=r, column=ncols, value=note)
        note_cell.font = F_NOTE; note_cell.alignment = LEFT
        ws.cell(row=r, column=1).font = F_BOLD
        ws.cell(row=r, column=2).alignment = CENTER
        ws.cell(row=r, column=2).font = F_NOTE
        r += 1
    return r  # 下一空行

def sheet2_能力(wb):
    ws = wb.create_sheet("电机与关节能力")
    rows = [
        ("电机型号", "", "in", "42BYGH34", "@", "以铭牌为准"),
        ("额定电流", "A", "in", 1.5, "0.00", "铭牌/上位机"),
        ("峰值电流", "A", "in", 2.0, "0.00", "铭牌/驱动器参数"),
        ("保持转矩", "Nm", "in", 0.27, "0.00", "铭牌（42BYGH34 实测值）"),
        ("最大可用转速", "rpm", "in", 500, "0", "按实测扭矩-转速曲线上仍能加速的点取值，勿用空载最高转速"),
        ("谐波减速比", "", "in", [100, 100, 100, 30, 30, 30], "0", "J1-J3 用 1:100（转矩×100×效率 / 速度÷100），J4-J6 用 1:30"),
        ("谐波效率", "", "in", [0.65, 0.65, 0.65, 0.75, 0.75, 0.75], "0.00", "1:100 约 0.60~0.70，1:30 约 0.70~0.85，以厂家手册为准"),
        ("附加传动比", "", "in", 1, "0", "若关节有同步带等附加传动，填其减速比；否则 1"),
        ("附加传动效率", "", "in", 1, "0.00", "同步带约 0.95；无则 1"),
        ("编码器线数", "", "in", 16384, "0", "ZDT 磁编码器 16384 线"),
        ("电机侧控制精度", "°", "in", 0.08, "0.00", "ZDT 标称 <0.08°（电机侧）"),
        ("", "", "sec", None, None, "—— 以下为自动计算，勿手改 ——"),
        ("关节连续转矩", "Nm", "calc", "=$5*$7*$8*$10", "0.00", "= 保持转矩×减速比×谐波效率×附加效率"),
        ("关节峰值转矩", "Nm", "calc", "=$5*($4/$3)*$7*$8*$10", "0.00", "= 保持转矩×(峰值/额定电流)×减速比×效率"),
        ("关节最大角速度", "°/s", "calc", "=$6*6/$7", "0.0", "= 转速(rpm)×6 ÷ 减速比"),
        ("关节角分辨率", "°", "calc", "=360/($11*$7)", "0.00000", "= 360 ÷ (编码器线数×减速比)"),
        ("电机精度折算到关节侧", "°", "calc", "=$12/$7", "0.0000", "= 控制精度 ÷ 减速比（背隙另计）"),
        ("该关节折算末端线速度", "m/s", "calc", "=$16/57.2958*负载核算!$5", "0.00", "= 该关节角速度 × 末端到该关节距离（姿态水平时）"),
    ]
    make_table(ws, rows, 9, "参数")
    ws.freeze_panes = "C2"
    ws.column_dimensions["A"].width = 24
    ws.column_dimensions["B"].width = 8
    for c in range(3, 9):
        ws.column_dimensions[chr(64 + c)].width = 11
    ws.column_dimensions["I"].width = 52

def sheet3_负载(wb):
    ws = wb.create_sheet("负载核算")
    rows = [
        ("本关节下游总质量", "kg", "in", [8, 6.5, 5, 3.5, 2, 1], "0.00", "该关节轴线之后所有连杆+负载总质量，CAD 质量属性里查，示例值"),
        ("下游质心到本关节轴距离", "m", "in", [0.45, 0.4, 0.3, 0.22, 0.12, 0.06], "0.00", "臂水平伸直姿态下的质心距，CAD 里测"),
        ("末端负载质量", "kg", "in", 1.0, "0.00", "目标额定负载+夹爪"),
        ("末端到本关节轴距离", "m", "in", [0.9, 0.8, 0.65, 0.5, 0.3, 0.15], "0.00", "臂水平伸直姿态下末端到该关节的距离"),
        ("最坏姿态重力矩", "Nm", "calc", "=($2*$3+$4*$5)*9.81", "0.00", "= (下游质量×质心距 + 负载×末端距) × 9.81"),
        ("加减速余量系数", "", "in", 1.5, "0.00", "覆盖加减速动态力矩，1.5~2 保守"),
        ("需求峰值转矩", "Nm", "calc", "=$6*$7", "0.00", "= 重力矩 × 余量系数"),
        ("关节连续转矩能力", "Nm", "calc", "=电机与关节能力!$14", "0.00", "引自「电机与关节能力」"),
        ("关节峰值转矩能力", "Nm", "calc", "=电机与关节能力!$15", "0.00", "引自「电机与关节能力」"),
        ("连续转矩裕量", "", "calc", "=$9/$6", "0.00", "= 能力 ÷ 重力矩，≥1.5 充足 / 1~1.5 临界 / <1 不足"),
        ("峰值转矩裕量", "", "calc", "=$10/$8", "0.00", "= 能力 ÷ 需求峰值"),
        ("谐波额定转矩", "Nm", "in", 10, "0.00", "厂家手册额定值；J1-J3（1:100）需 ~17Nm 级（0.27×100×0.65）、J4-J6（1:30）~6Nm 级，务必按所选型号替换"),
        ("谐波瞬时最大转矩", "Nm", "in", 20, "0.00", "厂家手册瞬时最大值（示例值，务必替换）"),
        ("谐波额定裕量", "", "calc", "=$13/$6", "0.00", "谐波减速机自身额定也要够，往往比电机更先到极限"),
        ("谐波峰值裕量", "", "calc", "=$14/$8", "0.00", ""),
        ("综合判定", "", "calc", '=IF(AND($11>=1.5,$12>=1.5,$15>=1.5,$16>=1.5),"充足",IF(AND($11>=1,$12>=1,$15>=1,$16>=1),"临界","不足"))', "@", "电机与谐波四档裕量全部 ≥1.5 才算充足"),
        ("该关节折算末端线速度", "m/s", "calc", "=电机与关节能力!$16/57.2958*$5", "0.00", "= 关节角速度 × 末端到该关节距离"),
    ]
    end = make_table(ws, rows, 9, "参数")
    ws.cell(row=end, column=1, value="末端最大线速度(取各关节最小)").font = F_BOLD
    ws.cell(row=end, column=2, value="m/s")
    for i in range(6):
        c = ws.cell(row=end, column=3 + i, value="=MIN(C18:H18)")
        c.number_format = "0.00"; c.fill = FILL_CALC; c.border = BORDER; c.alignment = CENTER
    ws.cell(row=end, column=9, value="末端真实线速度上限≈各关节单独驱动时折算速度的最小值（示例演示，可参考）").font = F_NOTE
    ws.cell(row=end, column=9).alignment = LEFT
    # 裕量条件格式
    for rng in ("C11:H12", "C15:H16"):
        for rule in CF_RULES:
            ws.conditional_formatting.add(rng, rule)
    ws.freeze_panes = "C2"
    ws.column_dimensions["A"].width = 24
    ws.column_dimensions["B"].width = 8
    for c in range(3, 9):
        ws.column_dimensions[chr(64 + c)].width = 11
    ws.column_dimensions["I"].width = 52

def sheet4_电源(wb):
    ws = wb.create_sheet("电源核算")
    ws.append(["参数", "单位", "数值", "说明"])
    for c in range(1, 5):
        cell = ws.cell(row=1, column=c)
        cell.font = F_HEADER; cell.fill = FILL_HEADER; cell.alignment = CENTER; cell.border = BORDER
    rows = [
        ("母线电压", "V", "in", 24, "0", "以驱动器说明书允许范围为准（若要提高转速可用更高母线电压）"),
        ("六轴额定电流合计", "A", "calc", "=SUM(电机与关节能力!C3:H3)", "0.00", "= 各轴额定电流之和"),
        ("六轴峰值电流合计", "A", "calc", "=SUM(电机与关节能力!C4:H4)", "0.00", "= 各轴峰值电流之和"),
        ("同时系数", "", "in", 0.6, "0.00", "多轴不会同时峰值，0.5~0.7"),
        ("连续总功率", "W", "calc", "=C2*C3*C5", "0.0", "= 电压 × 额定电流合计 × 同时系数"),
        ("峰值总功率", "W", "calc", "=C2*C4*C5", "0.0", "= 电压 × 峰值电流合计 × 同时系数"),
        ("功率裕量系数", "", "in", 1.3, "0.00", "开关电源长期满载降额，留 30%"),
        ("建议电源功率", "W", "calc", "=CEILING(C7*C8,50)", "0", "= 峰值总功率 × 裕量，向上取整到 50W"),
        ("建议电源电流", "A", "calc", "=C9/C2", "0.0", "= 建议功率 ÷ 母线电压"),
        ("逻辑控制电", "", "sec", None, None, "建议独立 24V/2A 小电源给上位机与控制回路，与动力电分开"),
        ("", "", "sec", None, None, "—— 每轴保险丝建议（就近选标准系列 2/3/4/5/6/8/10A）——"),
    ]
    r = 2
    for label, unit, kind, value, fmt, note in rows:
        ws.cell(row=r, column=1, value=label).font = F_BOLD
        ws.cell(row=r, column=2, value=unit).font = F_NOTE
        c = ws.cell(row=r, column=3, value=value)
        c.font = F_BOLD if kind == "sec" else F_NORMAL
        c.fill = FILL_CALC if kind == "calc" else (FILL_INPUT if kind == "in" else FILL_SEC)
        if fmt: c.number_format = fmt
        c.alignment = CENTER; c.border = BORDER
        n = ws.cell(row=r, column=4, value=note)
        n.font = F_NOTE; n.alignment = LEFT
        ws.cell(row=r, column=1).border = BORDER
        ws.cell(row=r, column=2).border = BORDER
        ws.cell(row=r, column=2).alignment = CENTER
        r += 1
    # 保险丝表
    ws.cell(row=r, column=1, value="各轴保险丝建议值").font = F_BOLD
    ws.cell(row=r, column=2, value="A")
    for i in range(6):
        c = ws.cell(row=r, column=3 + i, value="=CEILING(电机与关节能力!{0}4*1.25,1)".format(chr(67 + i)))
        c.fill = FILL_CALC; c.border = BORDER; c.alignment = CENTER; c.number_format = "0"
    ws.cell(row=r, column=9, value="= 峰值电流 × 1.25 向上取整，再就近选标准系列").font = F_NOTE
    ws.freeze_panes = "B2"
    ws.column_dimensions["A"].width = 24
    ws.column_dimensions["B"].width = 8
    ws.column_dimensions["C"].width = 14
    for i in range(6):
        ws.column_dimensions[chr(67 + i)].width = 11
    ws.column_dimensions["I"].width = 52

def sheet5_can(wb):
    ws = wb.create_sheet("CAN带宽")
    ws.append(["参数", "单位", "数值", "说明"])
    for c in range(1, 5):
        cell = ws.cell(row=1, column=c)
        cell.font = F_HEADER; cell.fill = FILL_HEADER; cell.alignment = CENTER; cell.border = BORDER
    rows = [
        ("CAN 波特率", "bit/s", "in", 500000, "0", "X42 CAN_Baud 菜单 10k~1M，默认 500k；1kHz 六轴连续路径需切 1M"),
        ("控制周期", "Hz", "in", 1000, "0", "上位机插补周期，目标 1kHz"),
        ("单帧估长(8字节数据+位填充)", "bit", "in", 135, "0", "8 字节标准帧名义 ~111bit，位填充最坏 +20%"),
        ("每周期位置指令帧数", "帧", "in", 13, "0", "直通模式 0xFB 每轴 2 帧 × 6 + 1 同步 = 13（连续路径上限 500Hz@1M；P2P 梯形插补不占带宽）"),
        ("状态轮询轴数/周期", "轴", "in", 3, "0", "分时轮询：每周期只读一部分轴，轮完一圈再循环"),
        ("轮询帧数", "帧", "calc", "=C6*2", "0", "每轴 1 请求 + 1 响应"),
        ("每周期总帧数", "帧", "calc", "=C5+C7", "0", ""),
        ("单帧时间", "µs", "calc", "=C4/C2*1000000", "0.0", ""),
        ("每周期占用时间", "µs", "calc", "=C8*C9", "0.0", ""),
        ("总线负载", "%", "calc", "=C10/(1000000/C3)*100", "0.0", "= 占用时间 ÷ 周期时间"),
        ("判定", "", "calc", '=IF(C11<=70,"通过（建议 <70%）","超载：降低轮询轴数或控制周期")', "@", "若超载优先降轮询频率（状态读取不影响运动）"),
    ]
    r = 2
    for label, unit, kind, value, fmt, note in rows:
        ws.cell(row=r, column=1, value=label).font = F_BOLD
        ws.cell(row=r, column=2, value=unit).font = F_NOTE
        c = ws.cell(row=r, column=3, value=value)
        c.font = F_BOLD if kind == "sec" else F_NORMAL
        c.fill = FILL_CALC if kind == "calc" else FILL_INPUT
        if fmt: c.number_format = fmt
        c.alignment = CENTER; c.border = BORDER
        n = ws.cell(row=r, column=4, value=note)
        n.font = F_NOTE; n.alignment = LEFT
        ws.cell(row=r, column=1).border = BORDER
        ws.cell(row=r, column=2).border = BORDER
        ws.cell(row=r, column=2).alignment = CENTER
        r += 1
    ws.freeze_panes = "B2"
    ws.column_dimensions["A"].width = 30
    ws.column_dimensions["B"].width = 8
    ws.column_dimensions["C"].width = 14
    ws.column_dimensions["D"].width = 52

def sheet1_说明(wb):
    ws = wb.create_sheet("使用说明", 0)
    lines = [
        ("参数核算表 —— 六轴协作机器人（42步进 + 谐波(J1-J3 1:100 / J4-J6 1:30) + ZDT闭环驱动）", F_BOLD, 13),
        ("", None, 10),
        ("颜色约定", F_BOLD, 11),
        ("黄色 = 手动填写（来源：电机铭牌 / 驱动器上位机寄存器 / CAD 质量属性 / 谐波厂家手册 / 实测）", F_NORMAL, 10),
        ("绿色 = 公式自动计算，请勿手改", F_NORMAL, 10),
        ("裕量判定配色：绿 ≥1.5 充足，黄 1~1.5 临界，红 <1 不足", F_NORMAL, 10),
        ("", None, 10),
        ("填写顺序（按表从左到右）", F_BOLD, 11),
        ("1. 「电机与关节能力」：电机铭牌参数 + 谐波效率 + 编码器参数 → 得到每个关节的输出能力", F_NORMAL, 10),
        ("2. 「负载核算」：从 CAD 质量属性量取各关节下游质量/质心距/末端距 → 得到力矩需求与裕量判定", F_NORMAL, 10),
        ("3. 「电源核算」：自动汇总电流 → 电源功率与保险丝规格", F_NORMAL, 10),
        ("4. 「CAN带宽」：确认 1kHz 六轴同步的通信余量（阶段3的压力测试依据）", F_NORMAL, 10),
        ("", None, 10),
        ("注意事项", F_BOLD, 11),
        ("· 表中所有数值均为【示例值】，仅演示公式与判定效果，务必全部替换为真实数据", F_NORMAL, 10),
        ("· 42 步进扭矩随转速明显衰减：「最大可用转速」请按实测扭矩-转速曲线上仍能提供足够加速扭矩的点取值，勿用空载最高转速", F_NORMAL, 10),
        ("· 谐波效率：1:100 约 0.60~0.70、1:30 约 0.70~0.85；其【额定/瞬时最大转矩】来自厂家手册，往往是比电机更早触顶的约束（J1-J3 为 1:100，电机转矩放大 100 倍，谐波必须选大号）", F_NORMAL, 10),
        ("· 若考虑提高母线电压（如 36V）以改善高速扭矩，需先确认驱动器允许范围（以说明书为准）", F_NORMAL, 10),
        ("· 若任一关节综合判定为「不足」：换更大电机 / 加大减速比 / 减臂展或负载 / 调整构型缩短末端力臂——这是改硬件代价最小的时机", F_NORMAL, 10),
        ("· 本表在 Excel/WPS 打开时自动计算公式；修改黄色格后自动刷新", F_NORMAL, 10),
    ]
    r = 1
    for text, font, size in lines:
        c = ws.cell(row=r, column=1, value=text)
        if font: c.font = Font(name="微软雅黑", size=size, bold=(font == F_BOLD))
        else: c.font = Font(name="微软雅黑", size=size)
        r += 1
    ws.column_dimensions["A"].width = 110

wb = Workbook()
wb.remove(wb.active)
sheet1_说明(wb)
sheet2_能力(wb)
sheet3_负载(wb)
sheet4_电源(wb)
sheet5_can(wb)
wb.save(OUT)
print("已生成:", OUT)
