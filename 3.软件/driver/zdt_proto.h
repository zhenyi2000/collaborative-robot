// zdt_proto.h —— L1 协议层: ZDT_X42_V2 CAN 帧编解码(纯逻辑, 无硬件依赖)
//
// 逐字节移植自 3.软件/tools/zdt_probe.py(2026-09-19 台架验证), 协议依据:
//   6.文档/ZDT_X42_CAN协议说明.md + X57 说明书 Rev1.0 §7.2.2
// 帧格式: ExtId = (地址<<8)|包序号; Data = [功能码每帧重复, 参数(每帧≤7字节), 尾字节0x6B(随最后一帧)]
// 响应格式: 同请求结构, 功能码回显(每包重复), 末包以 0x6B 结尾
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#ifndef ZDT_PROTO_H
#define ZDT_PROTO_H

#include <stdint.h>

struct CanFrame;  // 完整定义见 hal_can.h

namespace zdt {

// ---- 功能码 ----
enum {
    FUNC_ENABLE      = 0xF3,  // 使能/失能, 参数 [AB, 1/0, 0]
    FUNC_STOP        = 0xFE,  // 立即停止, 参数 [98, sync]
    FUNC_SPEED       = 0xF6,  // 速度模式, 参数 [dir, 0, 0, velH, velL, 0]
    FUNC_TORQUE      = 0xF5,  // 力矩模式, 参数 [neg, rampH, rampL, maH, maL, 0]
    FUNC_MOVE_TRAP   = 0xFD,  // 梯形位置, 13 参数 -> 2 帧
    FUNC_MOVE_BYPASS = 0xFB,  // 直通限速位置, 9 参数 -> 2 帧
    FUNC_HOME        = 0x9A,  // 回零, 参数 [mode, sync]
    FUNC_CLEAR_POS   = 0x0A,  // 当前位置清零, 参数 [6D]
    FUNC_UNCLOG      = 0x0E,  // 解除堵转保护, 参数 [52]
    FUNC_CALIB       = 0x06,  // 编码器校准, 参数 [45]
    FUNC_FACTORY     = 0x0F,  // 恢复出厂, 参数 [5F]
    FUNC_SYNC        = 0xFF,  // 多机同步触发, 参数 [66]
    FUNC_HOME_SET    = 0x93,  // 设单圈零点(存储), 参数 [88 01]
    FUNC_HOME_ABORT  = 0x9C,  // 强制退出回零, 参数 [48]
    FUNC_CONF        = 0x42,  // 读配置, 参数 [6C]
    FUNC_STATE       = 0x43,  // 读状态, 参数 [7A]

    TAIL             = 0x6B,  // 尾字节(每条命令必带, 台架实测必须)
    AUX_ENABLE       = 0xAB,  // 使能辅助码(Data[1], 不能省)
};

// ---- 读寄存器 ----
enum {
    REG_VER   = 0x1F,  // 固件版本(不透明)
    REG_RL    = 0x20,  // 圈数(不透明)
    REG_PID   = 0x21,  // PID 参数(不透明)
    REG_ORG   = 0x22,  // 回零参数(不透明)
    REG_VBUS  = 0x24,  // 母线电压 mV
    REG_CBUS  = 0x26,  // 母线电流 mA
    REG_CPHA  = 0x27,  // 相电流 mA
    REG_ENC   = 0x29,  // 编码器原始值(不透明)
    REG_CPUL  = 0x30,  // 指令脉冲(不透明)
    REG_ENCL  = 0x31,  // 编码器脉冲(不透明)
    REG_TPUL  = 0x32,  // 目标脉冲(不透明)
    REG_TPOS  = 0x33,  // 目标位置 0.1°
    REG_OPOS  = 0x34,  // 输出位置 0.1°
    REG_VEL   = 0x35,  // 实际转速 0.1RPM(有符号)
    REG_CPOS  = 0x36,  // 当前位置 0.1°(有符号)
    REG_PERR  = 0x37,  // 位置误差 0.01°(有符号)
    REG_TEMP  = 0x39,  // 温度 ℃(有符号)
    REG_SFLAG = 0x3A,  // 状态标志
    REG_OFLAG = 0x3B,  // 运行标志: bit0=编码器就绪 bit1=校准表就绪 bit2=正在回零 bit3=回零失败
};

// ---- 写命令响应状态(raw[1], 说明书+台架实测) ----
enum {
    ST_OK        = 0x02,  // 正确
    ST_COND      = 0xE2,  // 条件不满足(未使能/堵转保护等)
    ST_HOME_DONE = 0x12,  // 回零已执行(说明书未列, 台架实测)
    ST_ERR_00    = 0x00,  // 命令错误(说明书)
    ST_ERR_86    = 0x86,  // 命令错误(说明书)
    ST_ERR_EE    = 0xEE,  // 命令错误(说明书)
    ST_NONE      = 0xFF,  // 无响应
};

// ---- 编码边界 ----
enum {
    MAX_PARAMS = 35,  // 参数上限 -> 最多 6 帧
    MAX_FRAMES = 6,
};

// 寄存器解码表项: nbytes=有效字节数, div=缩放除数, is_signed=载荷首字节为符号位
struct RegInfo {
    uint8_t  nbytes;
    uint16_t div;
    uint8_t  is_signed;
};

// 查寄存器解码表; 未解码寄存器返回 0
const RegInfo* reg_info(uint8_t reg);

// 编码请求为 CAN 帧序列; 返回帧数, 0 = 失败(参数超限/输出空间不足)
// 实现与 zdt_probe.py encode_cmd 逐字节等价: payload = [func]+params+[0x6B],
// 帧数 = ceil((len-1)/7), 每帧 Data[0] = func 重复
int encode(uint8_t func, const uint8_t* params, uint8_t n, uint16_t addr,
           struct CanFrame* out, uint8_t max_frames);

// 解码: raw = 完整响应拼接(含功能码回显, 尾 0x6B 可选)
// 返回缩放前的整数值(含符号); *ok=1 成功, 0 = 长度不足
int32_t decode_raw(const uint8_t* raw, uint8_t len, const RegInfo* info, uint8_t* ok);

// 按寄存器号自动查表解码(表中无此项 -> *ok=0)
int32_t decode_reg(uint8_t reg, const uint8_t* raw, uint8_t len, uint8_t* ok);

// 缩放为整数: 就近舍入(半值远离零), 与 zdt_probe.py 显示值的整数部分一致
int32_t scale(int32_t raw, uint16_t div);

// 写命令响应状态 = raw[1]; 无响应 -> ST_NONE
uint8_t status_of(const uint8_t* raw, uint8_t len);

}  // namespace zdt

#endif  // ZDT_PROTO_H
