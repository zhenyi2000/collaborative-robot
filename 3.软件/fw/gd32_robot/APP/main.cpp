/*!
    \file    main.cpp
    \brief   阶段2 S2 固件演示: 6 轴扫描(LED 指示) -> 轴1 使能/回零/trap 往返

    无 printf, 状态全部通过 LED(PB2)表达, 细节用 SWD 观察:
      g_fault_code —— 故障码(halt_fault 参数, 0x80=CAN 初始化失败)
      g_hal / g_axis1 —— 后端与事务层内部状态

    LED 语义:
      启动扫描: 0/6 常亮(停留, 无轴可演示); 6/6 慢闪; N/6 快闪 N 次(指示 5 秒)
      演示中: 每完成一个往返闪一次(心跳)
      故障: 循环快闪报码(code 次 + 停顿), 数闪烁次数即故障码
*/
#include "gd32f30x.h"
#include "systick.h"
#include "board.h"
#include "delay.h"
#include "zdt_proto.h"
#include "zdt_driver.h"
#include "hal_can_gd32.h"

/* 观察变量放文件作用域(非匿名 namespace): armcc 不 mangle 变量符号名,
   Keil Watch 直接输入 g_fault_code / g_hal / g_axis1 即可见 */
HalCanGd32        g_hal;         /* CAN 后端(静态内存, 零初始化) */
zdt::Driver       g_axis1;       /* 轴1 事务层 */
volatile uint8_t  g_fault_code;  /* SWD 观察故障码 */

namespace {

// ---- LED(PB2 蓝灯, 高有效, WeAct BluePill Plus 原理图) ----
void led_on(void)  { gpio_bit_set(GPIOB, GPIO_PIN_2); }
void led_off(void) { gpio_bit_reset(GPIOB, GPIO_PIN_2); }
/* 亮/灭各 ms 的一拍 */
void led_pulse(uint32_t ms) { led_on(); delay_1ms(ms); led_off(); delay_1ms(ms); }

// ---- 轴1 演示参数(电机侧, 0.1° 单位) ----
const uint32_t DEMO_POS        = 36000U;    /* ±36000 = ±10 圈 */
const uint16_t DEMO_VEL        = 1000U;     /* 100.0 RPM */
const uint16_t DEMO_ACC        = 100U;      /* 100 RPM/s */
const uint32_t ARRIVE_TOL      = 100U;      /* 到位容差 10.0° */
const uint32_t MOVE_TIMEOUT_MS = 60000U;    /* 单程运动超时 */
const uint32_t ARRIVE_MAX_POLLS = 40000U;   /* 兜底: tick 失效时按轮询次数封顶(~100s@2.5ms/轮) */

/* 阻塞等待事务完成(zdt helper 只 begin, 这里补 poll) */
int wait_done(zdt::Driver* d)
{
    for (;;) {
        int r = zdt::poll(d);
        if (r != zdt::RES_BUSY) return r;
    }
}

/* 阻塞读 cpos(电机侧 0.1°, 有符号); ok=0 表示读失败 */
int32_t read_cpos(zdt::Driver* d, int* ok)
{
    if (zdt::RES_OK != zdt::run(d, zdt::REG_CPOS, 0, 0, 0)) {
        *ok = 0;
        return 0;
    }
    uint8_t okv = 0;
    int32_t v = zdt::decode_reg(zdt::REG_CPOS, d->rx_buf, d->rx_len, &okv);
    *ok = okv;
    return v;
}

/* 等待 cpos 到达 target(阻塞); 1=到达, 0=超时 */
int wait_arrive(zdt::Driver* d, uint32_t target, uint32_t timeout_ms)
{
    uint32_t t0 = tick_ms();
    uint32_t polls = 0;
    for (;;) {
        int ok = 0;
        int32_t cpos = read_cpos(d, &ok);
        if (ok) {
            int32_t err = cpos - (int32_t)target;
            if (err < 0) err = -err;
            if ((uint32_t)err <= ARRIVE_TOL) return 1;
        }
        ++polls;
        /* 主超时: 60s(tick_ms); 兜底: tick 失效时按轮询次数封顶 */
        if (((tick_ms() - t0) > timeout_ms) || (polls > ARRIVE_MAX_POLLS)) return 0;
    }
}

/* 扫描地址 1..6 读固件版本寄存器(0x1F), 返回在线轴数 */
uint8_t scan_axes(void)
{
    uint8_t found = 0;
    zdt::Driver d;
    uint16_t addr;
    for (addr = 1; addr <= 6; ++addr) {
        zdt::init(&d, &g_hal.base, tick_ms, addr);
        if (zdt::RES_OK == zdt::run(&d, zdt::REG_VER, 0, 0, 0)) {
            ++found;
        }
    }
    return found;
}

/* LED 指示扫描结果: 0/6 常亮(停留); 其余指示 5 秒后返回继续演示 */
void indicate_scan(uint8_t found)
{
    if (0U == found) {
        led_on();
        for (;;) {
        }
    }
    uint32_t t0 = tick_ms();
    while ((tick_ms() - t0) < 5000U) {
        if (6U == found) {
            led_pulse(500);
        } else {
            uint8_t i;
            for (i = 0; i < found; ++i) {
                led_pulse(150);
            }
            delay_1ms(800);
        }
    }
    led_off();
}

/* 故障: 先 LED 循环报码(code 次快闪), 便于无 SWD 读码; g_fault_code 亦供 SWD 观察 */
void halt_fault(uint8_t code)
{
    g_fault_code = code;
    for (;;) {
        uint8_t i;
        for (i = 0; i < code; ++i) {
            led_pulse(150);
        }
        delay_1ms(800);
    }
}

/* 轴1 演示: 使能 -> 回零 -> trap ±10 圈往返(循环) */
void demo_axis1(void)
{
    zdt::Driver* d = &g_axis1;
    zdt::init(d, &g_hal.base, tick_ms, 1);

    /* 使能(响应状态必须 OK) */
    if (zdt::RES_OK != zdt::set_enable(d, 1)) halt_fault(1);
    if (zdt::RES_OK != wait_done(d))          halt_fault(2);
    if (zdt::ST_OK != zdt::resp_status(d))    halt_fault(3);

    /* 回零(模式 0): 写响应即时返回, 回零运动异步进行; 接受 0x12(已执行)/0x02 */
    if (zdt::RES_OK != zdt::home(d, 0, 0)) halt_fault(4);
    if (zdt::RES_OK != wait_done(d))       halt_fault(5);
    {
        uint8_t s = zdt::resp_status(d);
        if (s != zdt::ST_OK && s != zdt::ST_HOME_DONE) halt_fault(6);
    }
    /* 等待回零运动完成 */
    delay_1ms(5000);

    for (;;) {
        /* 正向 +10 圈(dir 0=正, 1=负; rel=1 相对) */
        if (zdt::RES_OK != zdt::move_trap(d, 0, DEMO_ACC, DEMO_ACC, DEMO_VEL, DEMO_POS, 1, 0)) halt_fault(7);
        if (zdt::RES_OK != wait_done(d)) halt_fault(8);
        if (!wait_arrive(d, DEMO_POS, MOVE_TIMEOUT_MS)) halt_fault(9);
        delay_1ms(500);
        /* 反向回到 0 */
        if (zdt::RES_OK != zdt::move_trap(d, 1, DEMO_ACC, DEMO_ACC, DEMO_VEL, DEMO_POS, 1, 0)) halt_fault(10);
        if (zdt::RES_OK != wait_done(d)) halt_fault(11);
        if (!wait_arrive(d, 0U, MOVE_TIMEOUT_MS)) halt_fault(12);
        delay_1ms(500);
        /* 一个往返 LED 闪一次(心跳) */
        led_pulse(200);
    }
}

}  // namespace

int main(void)
{
    /* 系统节拍(1000Hz) + 板载 LED */
    systick_config();
    board_config();

    /* CAN 后端(PB8/PB9 partial remap, 500kbps, 中断接收) */
    halcan_gd32::init(&g_hal);
    if (0 != g_hal.base.init(&g_hal.base)) halt_fault(0x80);

    /* 6 轴扫描 + LED 指示(0/6 常亮停留, 其余指示 5 秒后继续) */
    indicate_scan(scan_axes());

    /* 轴1 演示(不返回) */
    demo_axis1();
    return 0;
}
