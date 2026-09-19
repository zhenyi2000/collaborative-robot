// test_driver.cpp —— L2 事务层单元测试
// txrx 状态机行为锚点: zdt_probe.py txrx()(单包提前返回/每包延后 50ms/默认超时 100ms),
// 加上有意差异: 组齐才完成、校验功能码回显与尾字节、先抽干后判超时。
#include <string.h>
#include "test_util.h"
#include "mock_hal_can.h"
#include "zdt_driver.h"
#include "zdt_proto.h"   // REG_*/ST_* 常量

static MockCan g_m;
static zdt::Driver g_d;

static uint32_t test_now(void) { return g_m.now_ms; }

static void setup(uint16_t addr)
{
    mock_init(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, addr);
}

static void check_tx(uint8_t i, uint32_t id, uint8_t dlc, const uint8_t* data)
{
    const CanFrame* f = mock_tx_at(&g_m, i);
    if (f == 0) { ++g_fail; printf("FAIL tx[%d] 不存在\n", i); return; }
    CHECK_EQ(f->ext_id, id);
    CHECK_EQ(f->dlc, dlc);
    for (uint8_t k = 0; k < dlc; ++k) {
        if (f->data[k] != data[k]) {
            ++g_fail;
            printf("FAIL tx[%d][%d]: %02X vs %02X\n", i, k, f->data[k], data[k]);
        }
    }
}

// conf 响应 5 包(参数快照 #2 实测 40 字节)
static const uint8_t CONF_P0[8] = {0x42, 0x25, 0x18, 0x00, 0x01, 0x01, 0x03, 0x02};
static const uint8_t CONF_P1[8] = {0x42, 0x00, 0x10, 0x01, 0x00, 0x00, 0x04, 0xB0};
static const uint8_t CONF_P2[8] = {0x42, 0x0B, 0xB8, 0x0B, 0xB8, 0x03, 0xE8, 0x05};
static const uint8_t CONF_P3[8] = {0x42, 0x07, 0x00, 0x01, 0x00, 0x01, 0x00, 0x08};
static const uint8_t CONF_P4[8] = {0x42, 0x08, 0x98, 0x07, 0xD0, 0x00, 0x08, 0x6B};
static const uint8_t CONF_ALL[40] = {
    0x42, 0x25, 0x18, 0x00, 0x01, 0x01, 0x03, 0x02,
    0x42, 0x00, 0x10, 0x01, 0x00, 0x00, 0x04, 0xB0,
    0x42, 0x0B, 0xB8, 0x0B, 0xB8, 0x03, 0xE8, 0x05,
    0x42, 0x07, 0x00, 0x01, 0x00, 0x01, 0x00, 0x08,
    0x42, 0x08, 0x98, 0x07, 0xD0, 0x00, 0x08, 0x6B,
};

// trap 两帧(与 test_proto 黄金字节一致)
static const uint8_t TRAP_P0[8] = {0xFD, 0x00, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0};
static const uint8_t TRAP_P1[8] = {0xFD, 0x00, 0x00, 0x8C, 0xA0, 0x01, 0x00, 0x6B};

static void begin_trap(void)
{
    CHECK_EQ(zdt::move_trap(&g_d, 0, 200, 200, 1200, 36000, 1, 0), zdt::RES_OK);
}

// ---- 单包短响应提前返回(pack0 且 dlc<8, 无需等截止) ----
static void test_single_short_early(void)
{
    setup(1);
    const uint8_t resp[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_push(&g_m, 0x100, 6, resp);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);   // 无需推进时钟
    CHECK_EQ(g_d.rx_len, 6);
    CHECK(memcmp(g_d.rx_buf, resp, 6) == 0);
}

// ---- 写命令响应 + 状态字节 ----
static void test_write_response(void)
{
    setup(1);
    CHECK_EQ(zdt::set_enable(&g_d, 1), zdt::RES_OK);
    mock_push_status(&g_m, 1, 0xF3, 0xE2);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 3);
    CHECK_EQ(zdt::resp_status(&g_d), zdt::ST_COND);
}

// ---- 多包乱序到达 ----
static void test_multipack_out_of_order(void)
{
    setup(2);
    CHECK_EQ(zdt::get_conf(&g_d), zdt::RES_OK);
    mock_push(&g_m, 0x204, 8, CONF_P4);   // 末包先到
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_push(&g_m, 0x202, 8, CONF_P2);
    mock_push(&g_m, 0x200, 8, CONF_P0);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_push(&g_m, 0x203, 8, CONF_P3);
    mock_push(&g_m, 0x201, 8, CONF_P1);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 40);
    CHECK(memcmp(g_d.rx_buf, CONF_ALL, 40) == 0);
}

// ---- pack0 dlc==8 不提前返回, 等末包 0x6B 组齐 ----
static void test_pack0_full_no_early(void)
{
    setup(1);
    begin_trap();
    mock_push(&g_m, 0x100, 8, TRAP_P0);   // dlc==8 -> 无提前返回
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_push(&g_m, 0x101, 8, TRAP_P1);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 16);
}

// ---- 截止时间每包延后 50ms ----
static void test_deadline_extension(void)
{
    setup(2);
    CHECK_EQ(zdt::get_conf(&g_d), zdt::RES_OK);
    mock_push(&g_m, 0x200, 8, CONF_P0);
    mock_tick(&g_m, 90);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);   // 90 < 100, 未超时
    mock_push(&g_m, 0x201, 8, CONF_P1);
    mock_tick(&g_m, 60);                        // t=150 > 初始 100, 延后生效未超时
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_push(&g_m, 0x202, 8, CONF_P2);
    mock_push(&g_m, 0x203, 8, CONF_P3);
    mock_push(&g_m, 0x204, 8, CONF_P4);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 40);
}

// ---- 超时: 零包 ----
static void test_timeout_no_pack(void)
{
    setup(1);
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_tick(&g_m, 101);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_TIMEOUT);
    CHECK_EQ(g_d.timeout_cnt, 1);
    CHECK_EQ(g_d.rx_len, 0);
    CHECK_EQ(g_d.busy, 0);
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);   // 可再次发起
}

// ---- 超时: 部分包(不返回部分数据, 与 python 的有意差异) ----
static void test_timeout_partial(void)
{
    setup(1);
    begin_trap();
    mock_push(&g_m, 0x100, 8, TRAP_P0);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);   // 截止延至 t+50
    mock_tick(&g_m, 51);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_TIMEOUT);
    CHECK_EQ(g_d.timeout_cnt, 1);
    CHECK_EQ(g_d.rx_len, 0);
}

// ---- 先抽干后判超时: 已入缓冲的帧即使晚于截止也接收 ----
static void test_late_frame_accepted(void)
{
    setup(1);
    const uint8_t resp[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_tick(&g_m, 101);
    mock_push(&g_m, 0x100, 6, resp);   // 截止已过才到
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 6);
}

// ---- 非本地址帧忽略 ----
static void test_other_addr_ignored(void)
{
    setup(1);
    const uint8_t resp[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_push(&g_m, 0x201, 6, resp);   // addr=2
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_tick(&g_m, 101);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_TIMEOUT);
}

// ---- 响应校验: 功能码回显不符 ----
static void test_bad_func_echo(void)
{
    setup(1);
    const uint8_t resp[6] = {0x2F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_push(&g_m, 0x100, 6, resp);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BAD_RESP);
    CHECK_EQ(g_d.bad_resp_cnt, 1);
}

// ---- 响应校验: 尾字节错误 ----
static void test_bad_tail(void)
{
    setup(1);
    const uint8_t resp[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x00};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_push(&g_m, 0x100, 6, resp);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BAD_RESP);
    CHECK_EQ(g_d.bad_resp_cnt, 1);
}

// ---- 重复包忽略(位图去重) ----
static void test_duplicate_pack(void)
{
    setup(1);
    begin_trap();
    mock_push(&g_m, 0x100, 8, TRAP_P0);
    mock_push(&g_m, 0x100, 8, TRAP_P0);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_push(&g_m, 0x101, 8, TRAP_P1);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_OK);
    CHECK_EQ(g_d.rx_len, 16);
}

// ---- 包序号越界忽略 ----
static void test_pack_index_overflow(void)
{
    setup(1);
    const uint8_t resp[6] = {0x1F, 0x00, 0xCA, 0x23, 0x14, 0x6B};
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    mock_push(&g_m, 0x107, 6, resp);   // pack=7 越界
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);
    mock_tick(&g_m, 101);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_TIMEOUT);
}

// ---- 各 helper 黄金帧(与 zdt_probe.py 打包逐字节一致) ----
static void test_helpers_golden(void)
{
    setup(3);   // addr=3 -> ExtId 0x300

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::set_enable(&g_d, 1), zdt::RES_OK);
    const uint8_t e_en[5] = {0xF3, 0xAB, 0x01, 0x00, 0x6B};
    check_tx(0, 0x300, 5, e_en);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::set_enable(&g_d, 0), zdt::RES_OK);
    const uint8_t e_dis[5] = {0xF3, 0xAB, 0x00, 0x00, 0x6B};
    check_tx(0, 0x300, 5, e_dis);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::stop(&g_d, 0), zdt::RES_OK);
    const uint8_t e_stop[4] = {0xFE, 0x98, 0x00, 0x6B};
    check_tx(0, 0x300, 4, e_stop);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::set_speed(&g_d, 1, 600), zdt::RES_OK);
    const uint8_t e_jog[8] = {0xF6, 0x01, 0x00, 0x00, 0x02, 0x58, 0x00, 0x6B};
    check_tx(0, 0x300, 8, e_jog);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::set_torque(&g_d, 1, 100, 300), zdt::RES_OK);
    const uint8_t e_tq[8] = {0xF5, 0x01, 0x00, 0x64, 0x01, 0x2C, 0x00, 0x6B};
    check_tx(0, 0x300, 8, e_tq);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::move_trap(&g_d, 0, 200, 200, 1200, 36000, 1, 0), zdt::RES_OK);
    CHECK_EQ(mock_tx_count(&g_m), 2);
    check_tx(0, 0x300, 8, TRAP_P0);
    check_tx(1, 0x301, 8, TRAP_P1);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::move_bypass(&g_d, 0, 1200, 36000, 1, 0), zdt::RES_OK);
    const uint8_t e_by0[8] = {0xFB, 0x00, 0x04, 0xB0, 0x00, 0x00, 0x8C, 0xA0};
    const uint8_t e_by1[4] = {0xFB, 0x01, 0x00, 0x6B};
    check_tx(0, 0x300, 8, e_by0);
    check_tx(1, 0x301, 4, e_by1);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::home(&g_d, 0, 0), zdt::RES_OK);
    const uint8_t e_home[4] = {0x9A, 0x00, 0x00, 0x6B};
    check_tx(0, 0x300, 4, e_home);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VEL), zdt::RES_OK);
    const uint8_t e_vel[2] = {0x35, 0x6B};
    check_tx(0, 0x300, 2, e_vel);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::get_conf(&g_d), zdt::RES_OK);
    const uint8_t e_conf[3] = {0x42, 0x6C, 0x6B};
    check_tx(0, 0x300, 3, e_conf);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::get_state(&g_d), zdt::RES_OK);
    const uint8_t e_state[3] = {0x43, 0x7A, 0x6B};
    check_tx(0, 0x300, 3, e_state);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::clear_pos(&g_d), zdt::RES_OK);
    const uint8_t e_clr[3] = {0x0A, 0x6D, 0x6B};
    check_tx(0, 0x300, 3, e_clr);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::unclog(&g_d), zdt::RES_OK);
    const uint8_t e_un[3] = {0x0E, 0x52, 0x6B};
    check_tx(0, 0x300, 3, e_un);

    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 3);
    CHECK_EQ(zdt::home_set(&g_d), zdt::RES_OK);
    const uint8_t e_hs[4] = {0x93, 0x88, 0x01, 0x6B};
    check_tx(0, 0x300, 4, e_hs);
}

// ---- 发送失败 ----
static void test_tx_fail(void)
{
    setup(1);
    g_m.send_fail_after = 0;   // 立即失败
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_TX_FAIL);
    CHECK_EQ(g_d.tx_fail_cnt, 1);
    CHECK_EQ(mock_tx_count(&g_m), 0);

    setup(1);
    g_m.send_fail_after = 1;   // 第一帧成功, 第二帧失败
    CHECK_EQ(zdt::move_trap(&g_d, 0, 200, 200, 1200, 36000, 1, 0), zdt::RES_TX_FAIL);
    CHECK_EQ(g_d.tx_fail_cnt, 1);
    CHECK_EQ(mock_tx_count(&g_m), 1);   // 部分发送后中止
}

// ---- busy 拒绝与空闲 poll ----
static void test_busy_and_idle(void)
{
    setup(1);
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VER), zdt::RES_OK);
    CHECK_EQ(zdt::read_reg(&g_d, zdt::REG_VEL), zdt::RES_TX_BUSY);   // 在途拒绝
    mock_clear(&g_m);
    zdt::init(&g_d, &g_m.hal, test_now, 1);
    CHECK_EQ(zdt::poll(&g_d), zdt::RES_BUSY);   // 无在途事务
}

int main()
{
    test_single_short_early();
    test_write_response();
    test_multipack_out_of_order();
    test_pack0_full_no_early();
    test_deadline_extension();
    test_timeout_no_pack();
    test_timeout_partial();
    test_late_frame_accepted();
    test_other_addr_ignored();
    test_bad_func_echo();
    test_bad_tail();
    test_duplicate_pack();
    test_pack_index_overflow();
    test_helpers_golden();
    test_tx_fail();
    test_busy_and_idle();

    if (g_fail != 0) { printf("test_driver FAILED: %d\n", g_fail); return 1; }
    printf("test_driver ALL PASS\n");
    return 0;
}
