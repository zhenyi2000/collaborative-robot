// zdt_proto.cpp —— L1 协议层实现(见 zdt_proto.h 头注释)
#include "zdt_proto.h"
#include "hal_can.h"   // CanFrame 完整定义(头文件内仅前向声明)

namespace zdt {

namespace {

// 解码表(与 zdt_probe.py DECODE 表逐条对应, 2026-09-19 已按说明书 §7.2.2 校准)
const RegInfo g_vbus = {2, 1000, 0};
const RegInfo g_cbus = {2, 1, 0};
const RegInfo g_cpha = {2, 1, 0};
const RegInfo g_vel  = {2, 10, 1};
const RegInfo g_perr = {4, 100, 1};
const RegInfo g_pos  = {4, 10, 1};   // tpos/opos/cpos 共用
const RegInfo g_temp = {1, 1, 1};
const RegInfo g_flag = {1, 1, 0};    // sflag/oflag

}  // namespace

const RegInfo* reg_info(uint8_t reg)
{
    switch (reg) {
    case REG_VBUS:  return &g_vbus;
    case REG_CBUS:  return &g_cbus;
    case REG_CPHA:  return &g_cpha;
    case REG_VEL:   return &g_vel;
    case REG_PERR:  return &g_perr;
    case REG_TPOS:
    case REG_OPOS:
    case REG_CPOS:  return &g_pos;
    case REG_TEMP:  return &g_temp;
    case REG_SFLAG:
    case REG_OFLAG: return &g_flag;
    default:        return 0;
    }
}

int encode(uint8_t func, const uint8_t* params, uint8_t n, uint16_t addr,
           struct CanFrame* out, uint8_t max_frames)
{
    if (n > MAX_PARAMS || out == 0) return 0;
    uint8_t buf[MAX_PARAMS + 2];   // [func] + params + [0x6B]
    buf[0] = func;
    for (uint8_t i = 0; i < n; ++i) buf[1 + i] = params[i];
    buf[1 + n] = TAIL;

    // 帧数 = ceil((len-1)/7), len = n+2 => (n+7)/7
    uint8_t nf = (uint8_t)((n + 7) / 7);
    if (nf > max_frames) return 0;
    uint8_t total = (uint8_t)(n + 2);

    for (uint8_t p = 0; p < nf; ++p) {
        uint8_t start = (uint8_t)(1 + p * 7);
        uint8_t end = start + 7;
        if (end > total) end = total;
        CanFrame* f = &out[p];
        f->ext_id = ((uint32_t)addr << 8) | p;
        f->dlc = (uint8_t)(1 + (end - start));
        f->data[0] = func;
        for (uint8_t i = 1; i < f->dlc; ++i) f->data[i] = buf[start + i - 1];
    }
    return (int)nf;
}

int32_t decode_raw(const uint8_t* raw, uint8_t len, const RegInfo* info, uint8_t* ok)
{
    if (ok) *ok = 0;
    if (raw == 0 || info == 0 || len < 1 || info->nbytes == 0) return 0;
    const uint8_t* p = raw + 1;              // 跳过功能码回显
    uint8_t plen = (uint8_t)(len - 1);
    if (plen > 0 && p[plen - 1] == TAIL) --plen;   // 剥尾(可选)
    uint8_t need = (uint8_t)(info->nbytes + (info->is_signed ? 1 : 0));
    if (plen < need) return 0;

    uint8_t i = info->is_signed ? 1 : 0;     // 跳过符号字节
    uint32_t v = 0;
    for (uint8_t k = 0; k < info->nbytes; ++k) v = (v << 8) | p[i + k];
    if (info->is_signed && p[0] != 0) {
        if (ok) *ok = 1;
        int32_t r = (int32_t)v;
        return -r;
    }
    if (ok) *ok = 1;
    return (int32_t)v;
}

int32_t decode_reg(uint8_t reg, const uint8_t* raw, uint8_t len, uint8_t* ok)
{
    return decode_raw(raw, len, reg_info(reg), ok);
}

int32_t scale(int32_t raw, uint16_t div)
{
    if (div == 0) return raw;
    if (raw >= 0) return (raw + (int32_t)div / 2) / (int32_t)div;
    return (raw - (int32_t)div / 2) / (int32_t)div;
}

uint8_t status_of(const uint8_t* raw, uint8_t len)
{
    if (raw == 0 || len < 2) return ST_NONE;
    return raw[1];
}

}  // namespace zdt
