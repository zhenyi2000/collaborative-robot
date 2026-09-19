// zdt_driver.h —— L2 事务层: 命令构造 + 请求/响应状态机
//
// txrx 状态机镜像 zdt_probe.py txrx()(行为锚点, 2026-09-19 台架验证):
//   发送全部帧 -> 抽干接收环 -> 过滤 (id>>8)==addr -> 按包序号组包(乱序可到)
//   -> 单包短响应(pack0 且 dlc<8)提前返回 -> 末包以 0x6B 结尾且 0..k 连续齐 -> 完成
//   -> 每收一包截止时间延后 50ms -> 默认超时 100ms
// 与 python 的有意差异(更严格):
//   ① 完成需组齐(超时不返回部分包) ② 校验功能码回显与尾字节 0x6B
//   ③ 已入缓冲的帧即使晚于截止时间仍接收(先抽干后判超时)
//
// 注意: 同一时刻总线上只能有一个在途事务, 由 joint_axis 的模块级总线仲裁保证;
// 单 Driver 场景(PC 单测/单轴调试)直接 begin/poll 即可。
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#ifndef ZDT_DRIVER_H
#define ZDT_DRIVER_H

#include <stdint.h>
#include "hal_can.h"

namespace zdt {

enum {
    TX_TIMEOUT_MS = 100,        // 默认事务超时
    PACK_EXTEND_MS = 50,        // 每收一包延后的截止时间
    MAX_RX_PACKS = 6,           // 响应最多 6 包(conf/state 实测 5 包)
    MAX_RX_BYTES = MAX_RX_PACKS * 8,
};

enum {
    RES_OK       = 0,   // begin: 事务已启动; poll: 事务完成, 响应在 rx_buf/rx_len
    RES_BUSY     = 1,   // 事务进行中(或无在途事务)
    RES_TIMEOUT  = 2,   // 超时(零包或部分包)
    RES_BAD_RESP = 3,   // 响应格式错误(功能码回显/尾字节)
    RES_TX_FAIL  = 4,   // 发送失败
    RES_TX_BUSY  = 5,   // 上一事务未完成, begin 被拒
};

struct Driver {
    HalCan* hal;                     // 底层 CAN(6 轴共享同一实例)
    uint32_t (*now_ms)(void);        // 时间源(ms)
    uint16_t addr;                   // 电机地址(1~32)
    uint8_t  busy;                   // 事务在途
    uint8_t  func;                   // 请求功能码(校验响应回显)
    uint8_t  got_mask;               // 已收包位图
    uint32_t deadline;               // 截止时间(ms)
    CanFrame packs[MAX_RX_PACKS];    // 分包暂存
    uint8_t  rx_buf[MAX_RX_BYTES];   // 拼接后的完整响应(含每包功能码回显与尾 0x6B)
    uint8_t  rx_len;
    uint32_t timeout_cnt;            // 诊断计数
    uint32_t bad_resp_cnt;
    uint32_t tx_fail_cnt;
};

// 初始化(全零复位)
void init(Driver* d, HalCan* hal, uint32_t (*now_ms)(void), uint16_t addr);

// 非阻塞: 编码并发送全部帧, 启动事务; RES_OK=已启动
int begin(Driver* d, uint8_t func, const uint8_t* params, uint8_t n);

// 非阻塞: 主循环逐轴调用; RES_OK 时响应就绪(rx_buf/rx_len)
int poll(Driver* d);

// 阻塞便捷入口(仅初始化等场合; PC 单测虚拟时钟冻结时不可用):
// timeout_ms 非 0 时覆盖默认事务超时
int run(Driver* d, uint8_t func, const uint8_t* params, uint8_t n, uint32_t timeout_ms);

// 中止在途事务(不清诊断计数)
void abort(Driver* d);

// ---- 命令 helper(参数大端打包, 与 zdt_probe.py 台架验证命令逐字节一致) ----
int set_enable(Driver* d, uint8_t on);
int stop(Driver* d, uint8_t sync);
int set_speed(Driver* d, uint8_t dir, uint16_t vel_deci_rpm);
int set_torque(Driver* d, uint8_t neg, uint16_t ramp, uint16_t ma);
int move_trap(Driver* d, uint8_t dir, uint16_t acc, uint16_t dec,
              uint16_t vel_deci_rpm, uint32_t pos_deci, uint8_t rel, uint8_t sync);
int move_bypass(Driver* d, uint8_t dir, uint16_t vel_deci_rpm,
                uint32_t pos_deci, uint8_t rel, uint8_t sync);
int home(Driver* d, uint8_t mode, uint8_t sync);
int read_reg(Driver* d, uint8_t reg);
int get_conf(Driver* d);
int get_state(Driver* d);
int clear_pos(Driver* d);
int unclog(Driver* d);
int home_set(Driver* d);

// 写命令响应状态字节 = rx_buf[1]
uint8_t resp_status(const Driver* d);

}  // namespace zdt

#endif  // ZDT_DRIVER_H
