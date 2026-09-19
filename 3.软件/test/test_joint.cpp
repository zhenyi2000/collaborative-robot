// test_joint.cpp —— L3 轴状态机单元测试
// 覆盖: FSM 全路径、超时->FAULT、clear_fault 恢复、单位换算(÷100/÷30/dir=±1/舍入边界)、
// 软限位拒绝(无帧发出)、双轴总线仲裁、总线错误检测。
#include <string.h>
#include "test_util.h"
#include "mock_hal_can.h"
#include "joint_axis.h"

static MockCan g_m;
static jx::Axis g_a;
static uint32_t g_t = 0;   // 测试时间基准

// 驱动层与轴层共用同一时间基准 g_t(与 poll 传入的 now 一致)
static uint32_t test_now(void) { return g_t; }

static void setup(const jx::Config* cfg)
{
    mock_init(&g_m);
    g_t = 0;
    jx::init(&g_a, 0, &g_m.hal, test_now, cfg);
}

static jx::Config cfg_default(void)
{
    jx::Config c;
    c.addr = 1;
    c.ratio = 100;
    c.dir = 1;
    c.soft_min = -3600;
    c.soft_max = 3600;
    c.settle_tol = 0;
    c.home_timeout_ms = 0;
    c.move_timeout_ms = 0;
    return c;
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

// 注入 vel 读响应 [35, 符号, u16 BE, 6B]
static void push_vel(uint16_t addr, int32_t deci)
{
    uint8_t d[5];
    d[0] = 0x35;
    d[1] = deci < 0 ? 1 : 0;
    uint32_t m = deci < 0 ? (uint32_t)(-deci) : (uint32_t)deci;
    d[2] = (uint8_t)(m >> 8);
    d[3] = (uint8_t)m;
    d[4] = 0x6B;
    mock_push(&g_m, (uint32_t)addr << 8, 5, d);
}

// 注入 cpos 读响应 [36, 符号, u32 BE, 6B]
static void push_cpos(uint16_t addr, int32_t deci)
{
    uint8_t d[7];
    d[0] = 0x36;
    d[1] = deci < 0 ? 1 : 0;
    uint32_t m = deci < 0 ? (uint32_t)(-deci) : (uint32_t)deci;
    d[2] = (uint8_t)(m >> 24);
    d[3] = (uint8_t)(m >> 16);
    d[4] = (uint8_t)(m >> 8);
    d[5] = (uint8_t)m;
    d[6] = 0x6B;
    mock_push(&g_m, (uint32_t)addr << 8, 7, d);
}

// 注入 oflag 读响应 [3B, bits, 6B]
static void push_oflag(uint16_t addr, uint8_t bits)
{
    uint8_t d[3];
    d[0] = 0x3B;
    d[1] = bits;
    d[2] = 0x6B;
    mock_push(&g_m, (uint32_t)addr << 8, 3, d);
}

// 驱动到 READY: 使能 -> 回零 -> 轮询 oflag
static void drive_to_ready(jx::Axis* a)
{
    CHECK_EQ(jx::enable(a), jx::OK);
    jx::poll(a, g_t);                      // tx: 使能
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(a, g_t);                      // tx: 回零命令
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(a, g_t);                      // 进入 oflag 轮询(节流 100ms)
    g_t += 100;
    jx::poll(a, g_t);                      // tx: 读 oflag
    push_oflag(1, 0x03);
    jx::poll(a, g_t);                      // READY
    CHECK_EQ(a->state, jx::ST_READY);
}

// ---- FSM 全路径: DISABLED -> HOMING -> READY ----
static void test_homing_success(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(g_a.state, jx::ST_DISABLED);

    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    CHECK_EQ(mock_tx_count(&g_m), 1);
    {
        const uint8_t e[5] = {0xF3, 0xAB, 0x01, 0x00, 0x6B};
        check_tx(0, 0x100, 5, e);
    }

    // 使能响应 OK -> 立即发回零命令
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    CHECK_EQ(mock_tx_count(&g_m), 2);
    {
        const uint8_t e[4] = {0x9A, 0x00, 0x00, 0x6B};
        check_tx(1, 0x100, 4, e);
    }

    // 回零响应 0x12 -> 节流轮询 oflag; 100ms 内不发新事务
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    CHECK_EQ(mock_tx_count(&g_m), 2);
    g_t += 99;
    jx::poll(&g_a, 99);
    CHECK_EQ(mock_tx_count(&g_m), 2);
    g_t += 1;
    jx::poll(&g_a, 100);
    CHECK_EQ(mock_tx_count(&g_m), 3);
    {
        const uint8_t e[2] = {0x3B, 0x6B};
        check_tx(2, 0x100, 2, e);
    }

    // oflag bit2 清零 -> READY, cpos 归零
    push_oflag(1, 0x03);
    jx::poll(&g_a, 100);
    CHECK_EQ(g_a.state, jx::ST_READY);
    CHECK_EQ(g_a.cpos_joint, 0);
}

// ---- 回零仍在进行(bit2=1), 继续轮询 ----
static void test_homing_in_progress(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
    g_t = 100;
    jx::poll(&g_a, 100);                   // tx: oflag
    push_oflag(1, 0x07);                   // bit2=1 正在回零
    jx::poll(&g_a, 100);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    g_t += 100;
    jx::poll(&g_a, 200);                   // tx: oflag
    push_oflag(1, 0x03);
    jx::poll(&g_a, 200);
    CHECK_EQ(g_a.state, jx::ST_READY);
}

// ---- 回零失败(oflag bit3) ----
static void test_home_fail_flag(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
    g_t = 100;
    jx::poll(&g_a, 100);
    push_oflag(1, 0x0B);                   // bit3=1 回零失败
    jx::poll(&g_a, 100);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_HOME_FAIL);
}

// ---- 回零整体超时 ----
static void test_home_timeout(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
    g_t += 15001;                          // 超过默认 15000ms
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_HOME_TIMEOUT);
}

// ---- 使能被拒(E2 条件不满足) ----
static void test_enable_denied(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0xE2);   // 使能 E2 = 已使能 -> 继续回零
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    mock_push_status(&g_m, 1, 0x9A, 0xE2);   // 回零被拒 -> 补设零点重试
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    mock_push_status(&g_m, 1, 0x93, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0xE2);   // 仍被拒(真未使能) -> DENIED
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_DENIED);
}

// ---- 回零 E2(无单圈零点) -> 补设零点后重试成功 ----
static void test_home_set_fallback(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, g_t);                     // tx0: 使能
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, g_t);                     // tx1: 回零
    mock_push_status(&g_m, 1, 0x9A, 0xE2);   // 无零点被拒
    jx::poll(&g_a, g_t);                     // tx2: 设零点 0x93
    {
        const uint8_t e[4] = {0x93, 0x88, 0x01, 0x6B};
        check_tx(2, 0x100, 4, e);
    }
    mock_push_status(&g_m, 1, 0x93, 0x02);
    jx::poll(&g_a, g_t);                     // tx3: 重发回零
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, g_t);                     // 进入 oflag 轮询
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_oflag(1, 0x03);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
}

// ---- 补设零点后回零仍 E2 -> DENIED(真故障不误报) ----
static void test_home_set_then_denied(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0x9A, 0xE2);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0x93, 0x02);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0x9A, 0xE2);   // 仍被拒 -> 真故障
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_DENIED);
}

// ---- 恢复路径: 使能 E2(已使能) 跳使能直接回零成功 ----
static void test_enable_e2_home_ok(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0xE2);
    jx::poll(&g_a, 0);                       // tx: 回零
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);                       // 进入 oflag 轮询
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_oflag(1, 0x03);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
}

// ---- 使能响应状态异常 ----
static void test_enable_bad_status(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF3, 0x55);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_BAD_RESP);
}

// ---- 事务超时 -> FAULT_TIMEOUT ----
static void test_tx_timeout(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    g_t += 101;
    jx::poll(&g_a, g_t);                   // 无响应
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_TIMEOUT);
    CHECK_EQ(g_a.drv.timeout_cnt, 1);
}

// ---- 响应格式错误 -> FAULT_BAD_RESP ----
static void test_bad_frame(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0xF4, 0x02);   // 功能码回显不符
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_BAD_RESP);
}

// ---- 发送失败 -> FAULT_TX ----
static void test_tx_fail(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    g_m.send_fail_after = 0;
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_TX);
}

// ---- 总线错误计数变化 -> FAULT_BUS ----
static void test_bus_error(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);                     // 事务在途
    ++g_m.err_cnt;
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_BUS);
}

// ---- 运动全路径: trap -> 轮询 vel/cpos -> 到位 ----
static void test_move_success(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);
    uint8_t tx0 = mock_tx_count(&g_m);

    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);                   // tx: trap 两帧
    CHECK_EQ(g_a.state, jx::ST_MOVING);
    CHECK_EQ(mock_tx_count(&g_m), tx0 + 2);
    {
        const uint8_t e0[8] = {0xFD, 0x00, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0};
        const uint8_t e1[8] = {0xFD, 0x00, 0x01, 0x5F, 0x90, 0x01, 0x00, 0x6B};
        check_tx(tx0, 0x100, 8, e0);
        check_tx(tx0 + 1, 0x101, 8, e1);
    }

    // trap 响应 OK -> 节流轮询 vel/cpos 交替
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: vel
    push_vel(1, 1200);                     // 运动中 120 RPM
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.vel_rpm, 120);
    CHECK_EQ(g_a.state, jx::ST_MOVING);

    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: cpos
    push_cpos(1, 90000);
    jx::poll(&g_a, g_t);                   // vel 未连续为零 -> 继续

    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: vel
    push_vel(1, 0);                        // vel==0 ×1
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: cpos
    push_cpos(1, 90000);
    jx::poll(&g_a, g_t);                   // vel_zero==1 < 2 -> 继续

    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: vel
    push_vel(1, 0);                        // vel==0 ×2
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);                   // tx: cpos
    push_cpos(1, 90000);
    jx::poll(&g_a, g_t);                   // 到位 -> READY
    CHECK_EQ(g_a.state, jx::ST_READY);
    CHECK_EQ(g_a.cpos_joint, 900);
}

// ---- 到位容差: |cpos - target| <= settle_tol(默认 1.0° 电机侧) ----
static void test_move_tolerance(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);

    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 1200);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90050);                   // 差 5.0° 电机侧(中间位置)
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90050);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);                        // vel_zero==2
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90050);                   // 差 50 > 10 -> 未到位
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_MOVING);

    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90005);                   // 差 5 <= 10 -> 到位
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
    CHECK_EQ(g_a.cpos_joint, 900);
}

// ---- 运动被拒(E2) ----
static void test_move_denied(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);
    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xFD, 0xE2);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_DENIED);
}

// ---- 运动整体超时 ----
static void test_move_timeout(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);
    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    g_t += 30001;                          // 超过默认 30000ms
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(g_a.fault, jx::FAULT_MOVE_TIMEOUT);
}

// ---- 软限位拒绝(不发帧) + 负向运动 dir 位 ----
static void test_soft_limit_and_neg_dir(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);
    uint8_t tx0 = mock_tx_count(&g_m);

    // 越界拒绝且不发帧
    CHECK_EQ(jx::move(&g_a, 3601, 120, 200, 200), jx::ERR_LIMIT);
    CHECK_EQ(jx::move(&g_a, -3601, 120, 200, 200), jx::ERR_LIMIT);
    CHECK_EQ(mock_tx_count(&g_m), tx0);
    CHECK_EQ(g_a.state, jx::ST_READY);

    // 边界值本身允许
    CHECK_EQ(jx::move(&g_a, 3600, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    // 收尾: 让运动完成, 回到 READY 以便下一段
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 360000);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 360000);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);

    // 负向目标 -> dir=1 + 绝对值
    tx0 = mock_tx_count(&g_m);
    CHECK_EQ(jx::move(&g_a, -1800, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    {
        const uint8_t e0[8] = {0xFD, 0x01, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0};
        const uint8_t e1[8] = {0xFD, 0x00, 0x02, 0xBF, 0x20, 0x01, 0x00, 0x6B};
        check_tx(tx0, 0x100, 8, e0);
        check_tx(tx0 + 1, 0x101, 8, e1);
    }
    // 收尾: 完成事务释放总线(g_bus_owner 为模块级全局), 避免在途事务污染后续测试
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_MOVING);
}

// ---- 相对位移从非零位置出发: 目标 = 当前位置 + 位移 ----
// 修复台架实测根因: 原实现把位移当绝对目标, 非零起点时到位判定永远对不上
// -> 30s FAULT_MOVE_TIMEOUT -> 恢复循环重复使能被 E2 拒(FAULT_DENIED)死循环
static void test_move_relative_nonzero(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);

    // 第一段: 从 0 走 +900 -> READY, pos_motor = 90000
    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90000);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 90000);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
    CHECK_EQ(g_a.pos_motor, 90000);

    // 第二段: 从 +90000 走 -900 -> 绝对目标 0, trap dir=1 距离 90000
    uint8_t tx0 = mock_tx_count(&g_m);
    CHECK_EQ(jx::move(&g_a, -900, 120, 200, 200), jx::OK);
    jx::poll(&g_a, g_t);
    {
        const uint8_t e0[8] = {0xFD, 0x01, 0x00, 0xC8, 0x00, 0xC8, 0x04, 0xB0};
        const uint8_t e1[8] = {0xFD, 0x00, 0x01, 0x5F, 0x90, 0x01, 0x00, 0x6B};
        check_tx(tx0, 0x100, 8, e0);
        check_tx(tx0 + 1, 0x101, 8, e1);
    }
    // 到位判定: 绝对 cpos 回到 0 即 READY
    mock_push_status(&g_m, 1, 0xFD, 0x02);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_vel(1, 0);
    jx::poll(&g_a, g_t);
    g_t += 100;
    jx::poll(&g_a, g_t);
    push_cpos(1, 0);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
    CHECK_EQ(g_a.pos_motor, 0);
    CHECK_EQ(g_a.cpos_joint, 0);
}

// ---- 状态不允许 ----
static void test_wrong_state(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::move(&g_a, 900, 120, 200, 200), jx::ERR_STATE);   // DISABLED
    CHECK_EQ(jx::disable(&g_a), jx::ERR_STATE);
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    CHECK_EQ(jx::enable(&g_a), jx::ERR_STATE);   // HOMING 中重复使能
    // 收尾: 完成使能+回零事务, 进入节流轮询(总线空闲), 避免污染后续测试
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
}

// ---- 失能流程 ----
static void test_disable_flow(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    drive_to_ready(&g_a);
    uint8_t tx0 = mock_tx_count(&g_m);

    CHECK_EQ(jx::disable(&g_a), jx::OK);
    jx::poll(&g_a, g_t);
    CHECK_EQ(mock_tx_count(&g_m), tx0 + 1);
    {
        const uint8_t e[5] = {0xF3, 0xAB, 0x00, 0x00, 0x6B};
        check_tx(tx0, 0x100, 5, e);
    }
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_DISABLED);
}

// ---- clear_fault: 清缓冲 + 复位, 可重新使能 ----
static void test_clear_fault_recover(void)
{
    jx::Config c = cfg_default();
    setup(&c);
    CHECK_EQ(jx::bus_free(), 1);             // 初始总线空闲
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    CHECK_EQ(jx::bus_free(), 0);             // 在途事务占住总线
    mock_push_status(&g_m, 1, 0xF4, 0x02);   // 坏响应 -> FAULT
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_FAULT);
    CHECK_EQ(jx::bus_free(), 1);             // fail() 释放总线

    // 故障期间残留帧
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    CHECK_EQ(mock_rx_count(&g_m), 1);

    jx::clear_fault(&g_a);
    CHECK_EQ(g_a.state, jx::ST_DISABLED);
    CHECK_EQ(g_a.fault, 0);
    CHECK_EQ(mock_rx_count(&g_m), 0);        // 接收缓冲已清
    CHECK_EQ(mock_tx_count(&g_m), 1);        // clear_fault 不发帧

    // 重新使能成功
    CHECK_EQ(jx::enable(&g_a), jx::OK);
    jx::poll(&g_a, 0);
    CHECK_EQ(g_a.state, jx::ST_HOMING);
    CHECK_EQ(mock_tx_count(&g_m), 2);
    // 收尾: 完成在途事务, 释放总线(g_bus_owner 为模块级全局)
    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&g_a, 0);
    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&g_a, 0);
}

// ---- 双轴总线仲裁: 单飞 + 空闲窗口 ----
static void test_bus_arbitration(void)
{
    jx::Config c1 = cfg_default();
    jx::Config c2 = cfg_default();
    c2.addr = 2;
    mock_init(&g_m);
    g_t = 0;
    jx::Axis a1;
    jx::init(&a1, 0, &g_m.hal, test_now, &c1);
    jx::init(&g_a, 1, &g_m.hal, test_now, &c2);

    CHECK_EQ(jx::enable(&a1), jx::OK);
    CHECK_EQ(jx::enable(&g_a), jx::OK);

    jx::poll(&a1, 0);                        // 轴0 发起使能(占用总线)
    CHECK_EQ(mock_tx_count(&g_m), 1);
    jx::poll(&g_a, 0);                       // 轴1 排队, 不发帧
    CHECK_EQ(mock_tx_count(&g_m), 1);
    CHECK_EQ(g_a.state, jx::ST_DISABLED);

    mock_push_status(&g_m, 1, 0xF3, 0x02);
    jx::poll(&a1, 0);                        // 轴0 发回零命令
    CHECK_EQ(mock_tx_count(&g_m), 2);
    jx::poll(&g_a, 0);                       // 轴1 仍排队
    CHECK_EQ(mock_tx_count(&g_m), 2);

    mock_push_status(&g_m, 1, 0x9A, 0x12);
    jx::poll(&a1, 0);                        // 轴0 进入节流轮询, 总线空闲
    jx::poll(&g_a, 0);                       // 轴1 抢占空闲窗口发起使能
    CHECK_EQ(mock_tx_count(&g_m), 3);
    {
        const uint8_t e[5] = {0xF3, 0xAB, 0x01, 0x00, 0x6B};
        check_tx(2, 0x200, 5, e);
    }

    mock_push_status(&g_m, 2, 0xF3, 0x02);
    jx::poll(&g_a, 0);                       // 轴1 发回零命令
    CHECK_EQ(mock_tx_count(&g_m), 4);
    mock_push_status(&g_m, 2, 0x9A, 0x12);
    jx::poll(&g_a, 0);                       // 轴1 进入节流轮询

    g_t += 100;
    jx::poll(&a1, g_t);                      // 轴0 节流到期读 oflag
    CHECK_EQ(mock_tx_count(&g_m), 5);
    {
        const uint8_t e[2] = {0x3B, 0x6B};
        check_tx(4, 0x100, 2, e);
    }
    push_oflag(1, 0x03);
    jx::poll(&a1, g_t);
    CHECK_EQ(a1.state, jx::ST_READY);

    jx::poll(&g_a, g_t);                     // 轴1 节流到期读 oflag
    CHECK_EQ(mock_tx_count(&g_m), 6);
    {
        const uint8_t e[2] = {0x3B, 0x6B};
        check_tx(5, 0x200, 2, e);
    }
    push_oflag(2, 0x03);
    jx::poll(&g_a, g_t);
    CHECK_EQ(g_a.state, jx::ST_READY);
}

// ---- 单位换算 ----
static void test_conversions(void)
{
    // ÷100
    CHECK_EQ(jx::motor2joint(36000, 1, 100), 360);
    CHECK_EQ(jx::motor2joint(36000, -1, 100), -360);
    CHECK_EQ(jx::motor2joint(-36000, -1, 100), 360);
    // ÷30
    CHECK_EQ(jx::motor2joint(36000, 1, 30), 1200);
    CHECK_EQ(jx::motor2joint(-36000, 1, 30), -1200);
    // 舍入边界(半值远离零)
    CHECK_EQ(jx::motor2joint(36499, 1, 100), 365);
    CHECK_EQ(jx::motor2joint(36449, 1, 100), 364);
    CHECK_EQ(jx::motor2joint(-36450, 1, 100), -365);
    CHECK_EQ(jx::motor2joint(-36449, 1, 100), -364);
    CHECK_EQ(jx::motor2joint(17, 1, 30), 1);
    CHECK_EQ(jx::motor2joint(-17, 1, 30), -1);
    // ratio=0 防御
    CHECK_EQ(jx::motor2joint(36000, 1, 0), 0);
    // 反向换算(精确, 不舍入)
    CHECK_EQ(jx::joint2motor(360, 1, 100), 36000);
    CHECK_EQ(jx::joint2motor(1200, 1, 30), 36000);
    CHECK_EQ(jx::joint2motor(-360, -1, 100), 36000);
    CHECK_EQ(jx::joint2motor(0, 1, 100), 0);
}

int main()
{
    test_homing_success();
    test_homing_in_progress();
    test_home_fail_flag();
    test_home_timeout();
    test_enable_denied();
    test_enable_e2_home_ok();
    test_home_set_fallback();
    test_home_set_then_denied();
    test_enable_bad_status();
    test_tx_timeout();
    test_bad_frame();
    test_tx_fail();
    test_bus_error();
    test_move_success();
    test_move_tolerance();
    test_move_denied();
    test_move_timeout();
    test_soft_limit_and_neg_dir();
    test_move_relative_nonzero();
    test_wrong_state();
    test_disable_flow();
    test_clear_fault_recover();
    test_bus_arbitration();
    test_conversions();

    if (g_fail != 0) { printf("test_joint FAILED: %d\n", g_fail); return 1; }
    printf("test_joint ALL PASS\n");
    return 0;
}
