/*!
    \file    main.cpp
    \brief   阶段2 S4 固件演示: 6 轴 JointAxis 状态机集成(使能/回零/软限位/往返/单轴故障隔离)

    LED 语义:
      启动扫描: 0/6 常亮(停留); 6/6 慢闪; N/6 快闪 N 次(指示 5 秒)
      逐轴回零: 每轴 READY 快闪 1 次(200ms 拍)
      软限位拒绝验证: 快闪 2 次(200ms 拍)
      往返演示: 每轮(6 轴去+回)心跳闪 1 次
      故障(非阻塞报码循环, 其余轴照常运行):
        闪(轴号+1)次 -> 停 1.2s -> 闪原因次 -> 停 2s
        原因码 = jx::FAULT_*(1=TX 2=超时 3=坏响应 4=拒绝 5=回零超时 6=回零失败 7=运动超时 8=总线错误)
        特殊码 9 = 软限位拦截失败(演示自检)

    SWD 观察(文件作用域, 符号不 mangle):
      g_axes / g_fault_axis(0xFF=无) / g_fault_kind / g_phase(0=回零 1=限位验证 2=往返) / g_limit_ok / g_hal
*/
#include "gd32f30x.h"
#include "systick.h"
#include "board.h"
#include "delay.h"
#include "joint_axis.h"
#include "zdt_proto.h"
#include "hal_can_gd32.h"

/* ---- 观察变量(文件作用域: armcc 不 mangle 变量符号, Keil Watch 直接可见) ---- */
HalCanGd32        g_hal;          /* CAN 后端 */
jx::Axis          g_axes[6];      /* 6 轴状态机 */
volatile uint8_t  g_fault_axis;   /* 故障轴 idx 0-5, 0xFF=无 */
volatile uint8_t  g_fault_kind;   /* 故障原因 jx::FAULT_*, 特殊 9=限位拦截失败 */
volatile uint8_t  g_phase;        /* 0=逐轴回零 1=软限位拒绝验证 2=六轴往返 */
volatile uint8_t  g_limit_ok;     /* 1=软限位拒绝验证通过 */

namespace {

/* ---- LED(PB2 蓝灯, 高有效, WeAct BluePill Plus 原理图) ---- */
void led_on(void)  { gpio_bit_set(GPIOB, GPIO_PIN_2); }
void led_off(void) { gpio_bit_reset(GPIOB, GPIO_PIN_2); }
/* 阻塞一拍(仅启动阶段用: 无在途事务, 阻塞安全) */
void led_pulse(uint32_t ms) { led_on(); delay_1ms(ms); led_off(); delay_1ms(ms); }

/* ---- 演示参数 ---- */
const int32_t  DEMO_MOTOR = 9000;   /* 往返位移: 电机侧 2.5 圈; 关节侧 = 9000/ratio */
const uint16_t DEMO_VEL   = 60;     /* 60 RPM */
const uint16_t DEMO_ACC   = 50;     /* 50 RPM/s */
const uint32_t RETRY_MS   = 2000;   /* 故障轴恢复重试节流 */
const uint8_t  FAULT_DEMO_LIMIT = 9;/* 特殊报码: 软限位拦截失败 */

/* ---- 6 轴配置: addr/ratio/dir/软限位(±位移×1.2)/容差/超时(0=默认) ----
   J1-J3 ratio=100 -> 关节侧 ±90(±9°); J4-J6 ratio=30 -> ±300(±30°)
   软限位按"相对位移"语义配置(move 为 rel=1 相对运动), 绝对位置限位留轨迹层(阶段3) */
static const jx::Config g_cfgs[6] = {
    {1, 100, +1, -108, +108, 20, 0, 0},
    {2, 100, +1, -108, +108, 20, 0, 0},
    {3, 100, +1, -108, +108, 20, 0, 0},
    {4,  30, +1, -360, +360, 20, 0, 0},
    {5,  30, +1, -360, +360, 20, 0, 0},
    {6,  30, +1, -360, +360, 20, 0, 0},
};

/* 每轴关节侧演示位移(9000/ratio) */
int32_t demo_joint(uint8_t i)
{
    return DEMO_MOTOR / (int32_t)g_cfgs[i].ratio;
}

/* ---- 非阻塞 LED 状态机(主循环周期调用; 报码优先于心跳) ---- */
enum { LED_IDLE = 0, LED_CODE, LED_BEAT };
uint8_t  led_mode;       /* LED_IDLE/LED_CODE/LED_BEAT */
uint8_t  led_seg;        /* 报码: 0=闪段 1=停1.2s 2=闪段 3=停2s */
uint8_t  led_cnt;        /* 段内剩余拍数 */
uint8_t  led_on_off;     /* 拍内相位: 0=亮 1=灭 */
uint8_t  led_beat_cnt;   /* 心跳拍待播数 */
uint32_t led_next;       /* 下一相位切换时刻 */

/* 开始故障报码循环(段1=轴号+1 拍, 段2=原因码拍) */
void led_code_start(void)
{
    led_mode = LED_CODE;
    led_seg = 0;
    led_cnt = (uint8_t)(g_fault_axis + 1U);
    led_on_off = 0;
    led_on();
    led_next = tick_ms() + 150;
}

/* 心跳请求 n 拍(报码中忽略) */
void led_beat_req(uint8_t n)
{
    led_beat_cnt = (uint8_t)(led_beat_cnt + n);
}

void led_tick(uint32_t now)
{
    if ((int32_t)(now - led_next) < 0) return;
    if (led_mode == LED_BEAT) {
        if (led_on_off == 0) { led_off(); led_on_off = 1; led_next = now + 200; }
        else { led_mode = LED_IDLE; }
        return;
    }
    if (led_mode == LED_CODE) {
        if (led_seg == 1 || led_seg == 3) {
            /* 段间停顿结束 -> 下一闪段 */
            led_seg = (led_seg == 1) ? 2 : 0;
            led_cnt = (led_seg == 2) ? g_fault_kind : (uint8_t)(g_fault_axis + 1U);
            led_on_off = 0;
            led_on();
            led_next = now + 150;
            return;
        }
        /* 闪段内一拍 */
        if (led_on_off == 0) {
            led_off(); led_on_off = 1; led_next = now + 150;
        } else if (--led_cnt == 0) {
            led_seg = (led_seg == 0) ? 1 : 3;
            led_next = now + ((led_seg == 1) ? 1200 : 2000);
        } else {
            led_on_off = 0;
            led_on();
            led_next = now + 150;
        }
        return;
    }
    /* IDLE: 播心跳拍 */
    if (led_beat_cnt) {
        --led_beat_cnt;
        led_mode = LED_BEAT;
        led_on_off = 0;
        led_on();
        led_next = now + 200;
    }
}

/* ---- 演示状态 ---- */
uint8_t  demo_sub;      /* 往返子相位: 0=去(+demo) 1=回(-demo) */
uint32_t retry_next[6]; /* 故障恢复重试节流 */
uint8_t  prev_state[6]; /* 上周期状态(检测 READY 沿) */

/* 6 轴全 READY(phase0->1 条件) */
uint8_t all_ready(void)
{
    uint8_t i;
    for (i = 0; i < 6; ++i) {
        if (g_axes[i].state != jx::ST_READY) return 0;
    }
    return 1;
}

/* 非 FAULT 轴全 READY(往返同步条件: 故障轴豁免, 恢复后自动纳入) */
uint8_t ready_except_fault(void)
{
    uint8_t i;
    for (i = 0; i < 6; ++i) {
        if (g_axes[i].state == jx::ST_FAULT) continue;
        if (g_axes[i].state != jx::ST_READY) return 0;
    }
    return 1;
}

/* 对所有 READY 轴下 move(sign*demo_joint) */
void move_all(int32_t sign)
{
    uint8_t i;
    for (i = 0; i < 6; ++i) {
        if (g_axes[i].state != jx::ST_READY) continue;
        (void)jx::move(&g_axes[i], sign * demo_joint(i), DEMO_VEL, DEMO_ACC, DEMO_ACC);
    }
}

void demo_tick(uint32_t now)
{
    uint8_t i;

    /* 故障扫描: 首个 FAULT 轴进入报码; 全部恢复后报码停止 */
    uint8_t f = 0xFF;
    for (i = 0; i < 6; ++i) {
        if (g_axes[i].state == jx::ST_FAULT) { f = i; break; }
    }
    if (f != g_fault_axis) {
        if (f != 0xFF) {
            g_fault_axis = f;
            g_fault_kind = (uint8_t)g_axes[f].fault;
            led_code_start();
        } else {
            g_fault_axis = 0xFF;
            led_mode = LED_IDLE;
            led_off();
        }
    }

    /* 故障轴自动恢复(2s 节流; 总线空闲时 clear_fault, 避免 flush 误伤他轴在途响应) */
    for (i = 0; i < 6; ++i) {
        if (g_axes[i].state == jx::ST_FAULT && (int32_t)(now - retry_next[i]) >= 0) {
            retry_next[i] = now + RETRY_MS;
            if (jx::bus_free()) {
                jx::clear_fault(&g_axes[i]);
                (void)jx::enable(&g_axes[i]);
            }
        }
    }

    /* READY 沿: 心跳一拍(逐轴回零进度/恢复进度指示) */
    for (i = 0; i < 6; ++i) {
        if (prev_state[i] != jx::ST_READY && g_axes[i].state == jx::ST_READY) {
            led_beat_req(1);
        }
        prev_state[i] = g_axes[i].state;
    }

    if (g_phase == 0) {
        /* 逐轴回零: 对空闲 DISABLED 轴逐个 enable(单飞仲裁天然串行推进) */
        for (i = 0; i < 6; ++i) {
            if (g_axes[i].state == jx::ST_DISABLED && g_axes[i].pending == jx::PEND_NONE) {
                (void)jx::enable(&g_axes[i]);
            }
        }
        if (all_ready()) g_phase = 1;
    } else if (g_phase == 1) {
        /* 软限位拒绝验证: move(2×demo) 必须被 ERR_LIMIT 拒绝且不发帧 */
        int r = jx::move(&g_axes[0], 2 * demo_joint(0), DEMO_VEL, DEMO_ACC, DEMO_ACC);
        if (r == jx::ERR_LIMIT) {
            g_limit_ok = 1;
            demo_sub = 0;
            g_phase = 2;
            led_beat_req(2);   /* 快闪 2 次表示验证通过 */
        } else if (r == jx::OK) {
            /* 拦截失败: 软限位没拦住! 报特殊码 9 停留 */
            g_fault_axis = 0;
            g_fault_kind = FAULT_DEMO_LIMIT;
            led_code_start();
            g_phase = 0xFF;    /* 演示停留 */
        }
        /* ERR_STATE: 轴未就绪, 下周期重试 */
    } else if (g_phase == 2) {
        /* 六轴往返: 非故障轴全 READY -> 交替下 +demo / -demo */
        if (ready_except_fault()) {
            if (demo_sub == 0) {
                move_all(+1);
                demo_sub = 1;
            } else {
                move_all(-1);
                demo_sub = 0;
                led_beat_req(1);   /* 一轮往返心跳 */
            }
        }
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

}  // namespace

int main(void)
{
    /* 系统节拍(1000Hz) + 板载 LED */
    systick_config();
    board_config();

    /* CAN 后端(PB8/PB9 partial remap, 500kbps, 中断接收) */
    halcan_gd32::init(&g_hal);
    if (0 != g_hal.base.init(&g_hal.base)) {
        /* 初始化失败: LED 常亮停留(SWD 看 g_hal) */
        led_on();
        for (;;) {
        }
    }

    /* 6 轴状态机初始化 */
    uint8_t i;
    for (i = 0; i < 6; ++i) {
        jx::init(&g_axes[i], i, &g_hal.base, tick_ms, &g_cfgs[i]);
    }
    g_fault_axis = 0xFF;
    g_phase = 0;
    g_limit_ok = 0;
    for (i = 0; i < 6; ++i) {
        retry_next[i] = 0;
    }

    /* 6 轴扫描 + LED 指示(0/6 常亮停留, 其余指示 5 秒后继续) */
    indicate_scan(scan_axes());

    /* 主循环: poll 6 轴(无阻塞) + 演示推进 + 非阻塞 LED 表达 */
    for (;;) {
        uint32_t now = tick_ms();
        for (i = 0; i < 6; ++i) {
            jx::poll(&g_axes[i], now);
        }
        demo_tick(now);
        led_tick(now);
    }
}
