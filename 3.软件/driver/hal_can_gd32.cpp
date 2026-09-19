// hal_can_gd32.cpp —— GD32F303 bxCAN 后端实现(仅 Keil/AC5 编译, 见 hal_can_gd32.h)
//
// 与官方例程(BSP/can.c + board.c)的差异:
//   - ISR 收帧入环形缓冲, 主循环非阻塞取帧(官方为单帧标志位, 会丢帧)
//   - 发送失败可检测: 3 邮箱全忙时中止陈旧帧重试一次, 再失败返回 -1
//     (总线无应答时帧永久挂起, 不清理会毒化恢复后的总线)
//   - err_count = TEC+REC, 总线错误时计数变化, 上层据此判 FAULT_BUS
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#include "hal_can_gd32.h"
#include "gd32f30x.h"

namespace {

enum {
    RX_RING_SIZE = 16,
    RX_RING_MASK = RX_RING_SIZE - 1,   // 16 = 2 的幂
};

// 接收环形缓冲: 静态存储期自动零初始化
CanFrame         g_rx_buf[RX_RING_SIZE];
volatile uint8_t g_rx_head;   // ISR 写入
uint8_t          g_rx_tail;   // 主循环写入

// 入环(ISR 上下文); 满则丢弃, 丢帧由上层事务超时兜底
void push_rx(const CanFrame* f)
{
    uint8_t next = (uint8_t)((g_rx_head + 1U) & RX_RING_MASK);
    if (next != g_rx_tail) {
        g_rx_buf[g_rx_head] = *f;
        g_rx_head = next;
    }
}

// ---- HalCan 后端函数 ----

int32_t hal_init(HalCan* h)
{
    (void)h;
    /* 1. 时钟: GPIOB(CAN 引脚) + CAN0 + AF(重映射) */
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_AF);

    /* 2. 引脚: PB8=CAN0_RX(上拉输入), PB9=CAN0_TX(复用推挽) + partial remap */
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_8);
    gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    gpio_pin_remap_config(GPIO_CAN_PARTIAL_REMAP, ENABLE);

    /* 3. CAN 参数: 500kbps(与官方例程/台架验证一致) */
    can_parameter_struct can_param;
    can_struct_para_init(CAN_INIT_STRUCT, &can_param);
    can_param.time_triggered = DISABLE;
    can_param.auto_bus_off_recovery = DISABLE;
    can_param.auto_wake_up = DISABLE;
    can_param.no_auto_retrans = DISABLE;
    can_param.rec_fifo_overwrite = DISABLE;
    can_param.trans_fifo_order = DISABLE;
    can_param.working_mode = CAN_NORMAL_MODE;
    can_param.resync_jump_width = CAN_BT_SJW_1TQ;
    can_param.time_segment_1 = CAN_BT_BS1_16TQ;
    can_param.time_segment_2 = CAN_BT_BS2_3TQ;
    can_param.prescaler = 6;
    if (ERROR == can_init(CAN0, &can_param)) {
        return -1;
    }

    /* 4. 过滤器: 掩码全 0 -> 全接收, 路由到 FIFO1 */
    can_filter_parameter_struct can_filter;
    can_struct_para_init(CAN_FILTER_STRUCT, &can_filter);
    can_filter.filter_number = 0;
    can_filter.filter_mode = CAN_FILTERMODE_MASK;
    can_filter.filter_bits = CAN_FILTERBITS_32BIT;
    can_filter.filter_list_high = 0x0000;
    can_filter.filter_list_low = 0x0000;
    can_filter.filter_mask_high = 0x0000;
    can_filter.filter_mask_low = 0x0000;
    can_filter.filter_fifo_number = CAN_FIFO1;
    can_filter.filter_enable = ENABLE;
    can_filter_init(&can_filter);

    /* 5. FIFO1 非空中断 */
    nvic_irq_enable(CAN0_RX1_IRQn, 0U, 0U);
    can_interrupt_enable(CAN0, CAN_INT_RFNE1);

    return 0;
}

int32_t hal_send(HalCan* h, const CanFrame* f)
{
    (void)h;
    can_trasnmit_message_struct tx;
    tx.tx_sfid = 0U;
    tx.tx_efid = f->ext_id;
    tx.tx_ff = CAN_FF_EXTENDED;
    tx.tx_ft = CAN_FT_DATA;
    tx.tx_dlen = f->dlc;
    uint8_t i;
    for (i = 0; i < 8; ++i) {
        tx.tx_data[i] = f->data[i];
    }
    if (CAN_NOMAILBOX == can_message_transmit(CAN0, &tx)) {
        /* 3 邮箱全忙(总线无应答时帧永久重发挂起) -> 全部中止后重试一次 */
        can_transmission_stop(CAN0, CAN_MAILBOX0);
        can_transmission_stop(CAN0, CAN_MAILBOX1);
        can_transmission_stop(CAN0, CAN_MAILBOX2);
        if (CAN_NOMAILBOX == can_message_transmit(CAN0, &tx)) {
            return -1;
        }
    }
    return 0;
}

int32_t hal_recv(HalCan* h, CanFrame* out)
{
    (void)h;
    if (g_rx_tail == g_rx_head) {
        return 0;
    }
    *out = g_rx_buf[g_rx_tail];
    g_rx_tail = (uint8_t)((g_rx_tail + 1U) & RX_RING_MASK);
    return 1;
}

void hal_flush(HalCan* h)
{
    (void)h;
    /* tail 主循环私有, head 只读 -> 无竞态, 无需关中断 */
    g_rx_tail = g_rx_head;
}

uint32_t hal_err_count(HalCan* h)
{
    (void)h;
    /* TEC+REC: 总线错误时变化, 恢复后递减; 变化即异常 */
    return (uint32_t)can_transmit_error_number_get(CAN0)
         + (uint32_t)can_receive_error_number_get(CAN0);
}

}  // namespace

// CAN0 FIFO1 接收中断(官方 can.c 中的 ISR 已随该文件移出构建)
extern "C" void CAN0_RX1_IRQHandler(void)
{
    can_receive_message_struct rx;
    can_message_receive(CAN0, CAN_FIFO1, &rx);
    CanFrame f;
    f.ext_id = rx.rx_efid;
    f.dlc = (uint8_t)rx.rx_dlen;
    uint8_t i;
    for (i = 0; i < 8; ++i) {
        f.data[i] = rx.rx_data[i];
    }
    push_rx(&f);
}

namespace halcan_gd32 {

void init(HalCanGd32* h)
{
    h->base.init = hal_init;
    h->base.send = hal_send;
    h->base.recv = hal_recv;
    h->base.flush = hal_flush;
    h->base.err_count = hal_err_count;
    h->base.ctx = h;
}

}  // namespace halcan_gd32
