// test_proto.cpp —— L1 协议层单元测试
// 黄金字节全部来自 2026-09-19 台架记录(zdt_probe.py)与 X57 说明书 §7.2.2 示例,
// 作为"固件侧字节级等价"的回归锚点。
#include <string.h>
#include "test_util.h"
#include "hal_can.h"
#include "zdt_proto.h"

// ---- 通用帧比对 ----
static void check_frames(const char* what, const CanFrame* out, const CanFrame* exp, int nf)
{
    for (int i = 0; i < nf; ++i) {
        CHECK_EQ(out[i].ext_id, exp[i].ext_id);
        CHECK_EQ(out[i].dlc, exp[i].dlc);
        for (int k = 0; k < exp[i].dlc; ++k) {
            if (out[i].data[k] != exp[i].data[k]) {
                ++g_fail;
                printf("FAIL %s 帧%d 字节%d: %02X vs %02X\n", what, i, k, out[i].data[k], exp[i].data[k]);
            }
        }
    }
}

static void encode_expect(const char* what, uint8_t func, const uint8_t* params, uint8_t n,
                          uint16_t addr, const CanFrame* exp, int nf_exp)
{
    CanFrame out[zdt::MAX_FRAMES];
    int nf = zdt::encode(func, params, n, addr, out, zdt::MAX_FRAMES);
    CHECK_EQ(nf, nf_exp);
    check_frames(what, out, exp, nf_exp);
}

// ---- 黄金字节: 台架验证过的命令 ----
static void test_golden_enable(void)
{
    const CanFrame exp[1] = { {0x100, 5, {0xF3, 0xAB, 0x01, 0x00, 0x6B, 0, 0, 0}} };
    const uint8_t p[3] = {0xAB, 0x01, 0x00};
    encode_expect("使能", zdt::FUNC_ENABLE, p, 3, 1, exp, 1);
}

static void test_golden_disable(void)
{
    const CanFrame exp[1] = { {0x100, 5, {0xF3, 0xAB, 0x00, 0x00, 0x6B, 0, 0, 0}} };
    const uint8_t p[3] = {0xAB, 0x00, 0x00};
    encode_expect("失能", zdt::FUNC_ENABLE, p, 3, 1, exp, 1);
}

static void test_golden_read_ver(void)
{
    const CanFrame exp[1] = { {0x100, 2, {0x1F, 0x6B, 0, 0, 0, 0, 0, 0}} };
    encode_expect("读ver", zdt::REG_VER, 0, 0, 1, exp, 1);
}

static void test_golden_stop(void)
{
    const CanFrame exp[1] = { {0x100, 4, {0xFE, 0x98, 0x00, 0x6B, 0, 0, 0, 0}} };
    const uint8_t p[2] = {0x98, 0x00};
    encode_expect("立即停止", zdt::FUNC_STOP, p, 2, 1, exp, 1);
}

static void test_golden_home(void)
{
    const CanFrame exp[1] = { {0x100, 4, {0x9A, 0x00, 0x00, 0x6B, 0, 0, 0, 0}} };
    const uint8_t p[2] = {0x00, 0x00};
    encode_expect("回零模式0", zdt::FUNC_HOME, p, 2, 1, exp, 1);
}

static void test_golden_jog(void)
{
    // 台架: jog 1 60 --dir 1 -> >BHHB(1, 0, 600, 0)
    const CanFrame exp[1] = { {0x100, 8, {0xF6, 0x01, 0x00, 0x00, 0x02, 0x58, 0x00, 0x6B}} };
    const uint8_t p[6] = {0x01, 0x00, 0x00, 0x02, 0x58, 0x00};
    encode_expect("速度模式60RPM", zdt::FUNC_SPEED, p, 6, 1, exp, 1);
}

static void test_golden_torque(void)
{
    // 台架: torque 1 300 --neg --ramp 100 -> >BHHB(1, 100, 300, 0)
    const CanFrame exp[1] = { {0x100, 8, {0xF5, 0x01, 0x00, 0x64, 0x01, 0x2C, 0x00, 0x6B}} };
    const uint8_t p[6] = {0x01, 0x00, 0x64, 0x01, 0x2C, 0x00};
    encode_expect("力矩300mA负向", zdt::FUNC_TORQUE, p, 6, 1, exp, 1);
}

static void test_golden_move_trap(void)
{
    // 台架: move 1 3600 --vel 120 --acc 200 --dec 200 --dir 1(绝对) -> >BHHHIBB
    const CanFrame exp[2] = {
        {0x100, 8, {0xFD, 0x01, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0}},
        {0x101, 8, {0xFD, 0x00, 0x00, 0x8C, 0xA0, 0x00, 0x00, 0x6B}},
    };
    const uint8_t p[13] = {0x01, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0,
                           0x00, 0x00, 0x8C, 0xA0, 0x00, 0x00};
    encode_expect("梯形位置3600°", zdt::FUNC_MOVE_TRAP, p, 13, 1, exp, 2);
}

static void test_golden_move_bypass(void)
{
    // >BHIBB(dir, vel, pos, rel, sync) -> 9 参数 2 帧
    const CanFrame exp[2] = {
        {0x100, 8, {0xFB, 0x00, 0x04, 0xB0, 0x00, 0x00, 0x8C, 0xA0}},
        {0x101, 4, {0xFB, 0x01, 0x00, 0x6B, 0, 0, 0, 0}},
    };
    const uint8_t p[9] = {0x00, 0x04, 0xB0, 0x00, 0x00, 0x8C, 0xA0, 0x01, 0x00};
    encode_expect("直通限速位置", zdt::FUNC_MOVE_BYPASS, p, 9, 1, exp, 2);
}

static void test_golden_simple_cmds(void)
{
    const uint8_t p_md[1] = {0x6D};
    const uint8_t p_52[1] = {0x52};
    const uint8_t p_45[1] = {0x45};
    const uint8_t p_66[1] = {0x66};
    const uint8_t p_88[2] = {0x88, 0x01};
    const uint8_t p_48[1] = {0x48};
    const uint8_t p_6c[1] = {0x6C};
    const uint8_t p_7a[1] = {0x7A};

    const CanFrame e_clear[1] = { {0x100, 3, {0x0A, 0x6D, 0x6B, 0, 0, 0, 0, 0}} };
    const CanFrame e_unclog[1] = { {0x100, 3, {0x0E, 0x52, 0x6B, 0, 0, 0, 0, 0}} };  // 台架实测
    const CanFrame e_calib[1] = { {0x100, 3, {0x06, 0x45, 0x6B, 0, 0, 0, 0, 0}} };
    const CanFrame e_sync[1] = { {0x100, 3, {0xFF, 0x66, 0x6B, 0, 0, 0, 0, 0}} };
    const CanFrame e_hset[1] = { {0x100, 4, {0x93, 0x88, 0x01, 0x6B, 0, 0, 0, 0}} };
    const CanFrame e_habort[1] = { {0x100, 3, {0x9C, 0x48, 0x6B, 0, 0, 0, 0, 0}} };
    const CanFrame e_conf[1] = { {0x100, 3, {0x42, 0x6C, 0x6B, 0, 0, 0, 0, 0}} };
    const CanFrame e_state[1] = { {0x100, 3, {0x43, 0x7A, 0x6B, 0, 0, 0, 0, 0}} };

    encode_expect("清零", zdt::FUNC_CLEAR_POS, p_md, 1, 1, e_clear, 1);
    encode_expect("解除堵转", zdt::FUNC_UNCLOG, p_52, 1, 1, e_unclog, 1);
    encode_expect("校准", zdt::FUNC_CALIB, p_45, 1, 1, e_calib, 1);
    encode_expect("同步", zdt::FUNC_SYNC, p_66, 1, 1, e_sync, 1);
    encode_expect("设零点", zdt::FUNC_HOME_SET, p_88, 2, 1, e_hset, 1);
    encode_expect("退出回零", zdt::FUNC_HOME_ABORT, p_48, 1, 1, e_habort, 1);
    encode_expect("读conf", zdt::FUNC_CONF, p_6c, 1, 1, e_conf, 1);
    encode_expect("读state", zdt::FUNC_STATE, p_7a, 1, 1, e_state, 1);
}

// ---- 分包边界: 帧数 = ceil((len-1)/7) ----
static void test_pack_boundaries(void)
{
    uint8_t p[zdt::MAX_PARAMS];
    for (uint8_t i = 0; i < zdt::MAX_PARAMS; ++i) p[i] = (uint8_t)(i + 1);
    CanFrame out[zdt::MAX_FRAMES];

    // n=6 -> 1 帧 8 字节: [F, p1..p6, 6B]
    CHECK_EQ(zdt::encode(0xAA, p, 6, 1, out, zdt::MAX_FRAMES), 1);
    CHECK_EQ(out[0].dlc, 8);
    CHECK_EQ(out[0].data[0], 0xAA);
    CHECK_EQ(out[0].data[6], 0x06);
    CHECK_EQ(out[0].data[7], 0x6B);

    // n=7 -> 2 帧 (8, 2): 第二帧仅 [F, 6B]
    CHECK_EQ(zdt::encode(0xAA, p, 7, 1, out, zdt::MAX_FRAMES), 2);
    CHECK_EQ(out[0].dlc, 8);
    CHECK_EQ(out[1].dlc, 2);
    CHECK_EQ(out[1].data[0], 0xAA);
    CHECK_EQ(out[1].data[1], 0x6B);

    // n=13 -> 2 帧 (8, 8)
    CHECK_EQ(zdt::encode(0xAA, p, 13, 1, out, zdt::MAX_FRAMES), 2);
    CHECK_EQ(out[1].dlc, 8);
    CHECK_EQ(out[1].data[7], 0x6B);

    // n=14 -> 3 帧 (8, 8, 2)
    CHECK_EQ(zdt::encode(0xAA, p, 14, 1, out, zdt::MAX_FRAMES), 3);
    CHECK_EQ(out[2].dlc, 2);
    CHECK_EQ(out[2].data[1], 0x6B);

    // n=35 -> 6 帧, 末帧 [F, 6B]
    CHECK_EQ(zdt::encode(0xAA, p, 35, 1, out, zdt::MAX_FRAMES), 6);
    CHECK_EQ(out[5].dlc, 2);

    // 输出空间不足 -> 0
    CHECK_EQ(zdt::encode(0xAA, p, 13, 1, out, 1), 0);
    // 参数超限 -> 0
    CHECK_EQ(zdt::encode(0xAA, p, 36, 1, out, zdt::MAX_FRAMES), 0);
}

// ---- ExtId = (addr<<8)|pack ----
static void test_ext_id(void)
{
    const uint8_t p[13] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    CanFrame out[zdt::MAX_FRAMES];
    CHECK_EQ(zdt::encode(0xAA, p, 13, 6, out, zdt::MAX_FRAMES), 2);
    CHECK_EQ(out[0].ext_id, 0x600);
    CHECK_EQ(out[1].ext_id, 0x601);
    CHECK_EQ(zdt::encode(0xAA, p, 13, 32, out, zdt::MAX_FRAMES), 2);
    CHECK_EQ(out[0].ext_id, 0x2000);
}

// ---- 解码: 黄金字节对照(台架记录 + 说明书示例) ----
static void test_decode_golden(void)
{
    uint8_t ok = 0;

    // vel: 说明书 01 4E20 = -2000.0 RPM
    {
        const uint8_t raw[5] = {0x35, 0x01, 0x4E, 0x20, 0x6B};
        int32_t v = zdt::decode_reg(zdt::REG_VEL, raw, 5, &ok);
        CHECK_EQ(ok, 1);
        CHECK_EQ(v, -20000);
        CHECK_EQ(zdt::scale(v, 10), -2000);
    }
    // vel: 正向 120.0 RPM (raw = 1200)
    {
        const uint8_t raw[5] = {0x35, 0x00, 0x04, 0xB0, 0x6B};
        int32_t v = zdt::decode_reg(zdt::REG_VEL, raw, 5, &ok);
        CHECK_EQ(v, 1200);
        CHECK_EQ(ok, 1);
        CHECK_EQ(zdt::scale(v, 10), 120);
    }
    // perr: 台架实测 37 01 00 2D 28 A6 6B = -29595.26°
    {
        const uint8_t raw[7] = {0x37, 0x01, 0x00, 0x2D, 0x28, 0xA6, 0x6B};
        int32_t v = zdt::decode_reg(zdt::REG_PERR, raw, 7, &ok);
        CHECK_EQ(ok, 1);
        CHECK_EQ(v, -2959526);
        CHECK_EQ(zdt::scale(v, 100), -29595);
    }
    // perr: 说明书 01 00000008 = -0.08°
    {
        const uint8_t raw[7] = {0x37, 0x01, 0x00, 0x00, 0x00, 0x08, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_PERR, raw, 7, &ok), -8);
        CHECK_EQ(ok, 1);
    }
    // cpos: 台架实测断电后 36 00 00 00 00 00 6B = 0.00°
    {
        const uint8_t raw[7] = {0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_CPOS, raw, 7, &ok), 0);
        CHECK_EQ(ok, 1);
    }
    // cpos: 41115.2° = 411152 = 0x00064610
    {
        const uint8_t raw[7] = {0x36, 0x00, 0x00, 0x06, 0x46, 0x10, 0x6B};
        int32_t v = zdt::decode_reg(zdt::REG_CPOS, raw, 7, &ok);
        CHECK_EQ(ok, 1);
        CHECK_EQ(v, 411152);
        CHECK_EQ(zdt::scale(v, 10), 41115);
    }
    // cpos: 负值 -0.5°
    {
        const uint8_t raw[7] = {0x36, 0x01, 0x00, 0x00, 0x00, 0x05, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_CPOS, raw, 7, &ok), -5);
        CHECK_EQ(ok, 1);
    }
    // vbus: 台架实测 5C17 = 23575 mV = 23.58V
    {
        const uint8_t raw[4] = {0x24, 0x5C, 0x17, 0x6B};
        int32_t v = zdt::decode_reg(zdt::REG_VBUS, raw, 4, &ok);
        CHECK_EQ(ok, 1);
        CHECK_EQ(v, 23575);
        CHECK_EQ(zdt::scale(v, 1000), 24);
    }
    // cpha: 说明书 0273 = 627 mA
    {
        const uint8_t raw[4] = {0x27, 0x02, 0x73, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_CPHA, raw, 4, &ok), 627);
        CHECK_EQ(ok, 1);
    }
    // temp: 说明书 00 21 = +33℃
    {
        const uint8_t raw[4] = {0x39, 0x00, 0x21, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_TEMP, raw, 4, &ok), 33);
        CHECK_EQ(ok, 1);
    }
    // temp: 负值 -5℃
    {
        const uint8_t raw[4] = {0x39, 0x01, 0x05, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_TEMP, raw, 4, &ok), -5);
        CHECK_EQ(ok, 1);
    }
    // oflag: 台架实测 3B 03 6B = 0x03(编码器+校准表就绪)
    {
        const uint8_t raw[3] = {0x3B, 0x03, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_OFLAG, raw, 3, &ok), 3);
        CHECK_EQ(ok, 1);
    }
    // sflag: 0
    {
        const uint8_t raw[3] = {0x3A, 0x00, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_SFLAG, raw, 3, &ok), 0);
        CHECK_EQ(ok, 1);
    }
}

// ---- 解码异常路径 ----
static void test_decode_errors(void)
{
    uint8_t ok = 1;

    // 长度不足(vel 需要 符号+2 字节)
    {
        const uint8_t raw[4] = {0x35, 0x01, 0x4E, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_VEL, raw, 4, &ok), 0);
        CHECK_EQ(ok, 0);
    }
    // 未解码寄存器(ver 不透明) -> ok=0
    {
        const uint8_t raw[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
        CHECK_EQ(zdt::decode_reg(zdt::REG_VER, raw, 6, &ok), 0);
        CHECK_EQ(ok, 0);
    }
    // 无尾字节仍可解码(尾字节剥除是可选的, 与 python 一致)
    {
        const uint8_t raw[4] = {0x24, 0x5C, 0x17, 0x00};
        CHECK_EQ(zdt::decode_reg(zdt::REG_VBUS, raw, 4, &ok), 23575);
        CHECK_EQ(ok, 1);
    }
}

// ---- 写响应状态映射(说明书 + 台架实测 0x12) ----
static void test_status_of(void)
{
    const uint8_t ok[3] = {0xF3, 0x02, 0x6B};
    const uint8_t cond[3] = {0xF3, 0xE2, 0x6B};
    const uint8_t done[3] = {0x9A, 0x12, 0x6B};
    const uint8_t e0[3] = {0xF3, 0x00, 0x6B};
    const uint8_t e86[3] = {0xF3, 0x86, 0x6B};
    const uint8_t eee[3] = {0xF3, 0xEE, 0x6B};
    const uint8_t unk[3] = {0xF3, 0x55, 0x6B};
    const uint8_t short1[1] = {0xF3};

    CHECK_EQ(zdt::status_of(ok, 3), zdt::ST_OK);
    CHECK_EQ(zdt::status_of(cond, 3), zdt::ST_COND);
    CHECK_EQ(zdt::status_of(done, 3), zdt::ST_HOME_DONE);
    CHECK_EQ(zdt::status_of(e0, 3), zdt::ST_ERR_00);
    CHECK_EQ(zdt::status_of(e86, 3), zdt::ST_ERR_86);
    CHECK_EQ(zdt::status_of(eee, 3), zdt::ST_ERR_EE);
    CHECK_EQ(zdt::status_of(unk, 3), 0x55);
    CHECK_EQ(zdt::status_of(short1, 1), zdt::ST_NONE);
}

// ---- scale 边界 ----
static void test_scale_edge(void)
{
    CHECK_EQ(zdt::scale(0, 10), 0);
    CHECK_EQ(zdt::scale(5, 10), 1);    // 0.5 -> 1(半值远离零)
    CHECK_EQ(zdt::scale(4, 10), 0);
    CHECK_EQ(zdt::scale(-5, 10), -1);
    CHECK_EQ(zdt::scale(-4, 10), 0);
    CHECK_EQ(zdt::scale(123, 0), 123); // div=0 防御
}

int main()
{
    test_golden_enable();
    test_golden_disable();
    test_golden_read_ver();
    test_golden_stop();
    test_golden_home();
    test_golden_jog();
    test_golden_torque();
    test_golden_move_trap();
    test_golden_move_bypass();
    test_golden_simple_cmds();
    test_pack_boundaries();
    test_ext_id();
    test_decode_golden();
    test_decode_errors();
    test_status_of();
    test_scale_edge();

    if (g_fail != 0) { printf("test_proto FAILED: %d\n", g_fail); return 1; }
    printf("test_proto ALL PASS\n");
    return 0;
}
