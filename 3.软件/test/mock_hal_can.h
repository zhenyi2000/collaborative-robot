// mock_hal_can.h —— PC 单测用 CAN 后端: 记录发送帧 + 注入接收帧 + 虚拟时钟
// 测试通过 mock_tick 推进虚拟时钟, 确定性地触发超时/截止延后路径
#ifndef MOCK_HAL_CAN_H
#define MOCK_HAL_CAN_H

#include <stdint.h>
#include "hal_can.h"

struct MockCan {
    HalCan hal;               // 必须是第一个成员(实现内回转型)
    CanFrame tx_log[64];      // 发送帧记录
    uint8_t  tx_n;
    CanFrame rx_q[64];        // 注入的接收帧队列
    uint8_t  rx_h, rx_n;
    uint32_t now_ms;          // 虚拟时钟
    int32_t  send_fail_after; // <0 永不失败; ==0 立即失败; >0 递减(先发 N 帧成功再失败)
    uint32_t err_cnt;         // 总线错误计数(发送失败也累加)
};

void mock_init(MockCan* m);
// 注入一帧到接收队列
void mock_push(MockCan* m, uint32_t ext_id, uint8_t dlc, const uint8_t* data);
// 注入写命令响应 [func, status, 0x6B]
void mock_push_status(MockCan* m, uint16_t addr, uint8_t func, uint8_t status);
// 推进虚拟时钟
void mock_tick(MockCan* m, uint32_t ms);
// 清发送记录与接收队列
void mock_clear(MockCan* m);

const CanFrame* mock_tx_at(const MockCan* m, uint8_t i);
uint8_t mock_tx_count(const MockCan* m);
uint8_t mock_rx_count(const MockCan* m);

#endif  // MOCK_HAL_CAN_H
