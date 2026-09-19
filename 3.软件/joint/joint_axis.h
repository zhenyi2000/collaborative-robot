// joint_axis.h —— L3 轴状态机: DISABLED -> HOMING -> READY -> MOVING -> FAULT
//
// 每轴一个 Axis 实例(6 轴共享一个 HalCan); 主循环每周期对每轴调用一次 poll。
// 总线仲裁: 模块级单飞(同一时刻仅一个轴持有事务), 其他轴的请求排队到总线空闲,
// 保证 zdt_driver 的"抽干过滤"语义在多轴下不丢帧; 单轴故障不影响其余轴。
//
// 单位: 位置 0.1°(关节侧/电机侧), 速度 RPM, 加减速 RPM/s
// 方向: cfg.dir = +1/-1(安装方向); 驱动器侧恒传绝对值+dir 位(与 zdt_probe.py 一致)
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#ifndef JOINT_AXIS_H
#define JOINT_AXIS_H

#include <stdint.h>
#include "zdt_driver.h"

namespace jx {

// 状态机
enum {
    ST_DISABLED = 0,  // 未使能
    ST_HOMING,        // 使能+回零中
    ST_READY,         // 就绪(已回零)
    ST_MOVING,        // 运动中
    ST_FAULT,         // 故障(需 clear_fault 恢复)
};

// 接口返回
enum {
    OK = 0,
    ERR_STATE = -1,   // 状态不允许
    ERR_LIMIT = -2,   // 软限位越界(拒绝且不发帧)
};

// 故障原因
enum {
    FAULT_TX = 1,        // 发送失败
    FAULT_TIMEOUT,       // 事务超时
    FAULT_BAD_RESP,      // 响应格式错误
    FAULT_DENIED,        // 驱动器拒绝(E2 条件不满足)
    FAULT_HOME_TIMEOUT,  // 回零超时
    FAULT_HOME_FAIL,     // 回零失败(oflag bit3)
    FAULT_MOVE_TIMEOUT,  // 运动超时
    FAULT_BUS,           // 总线错误计数变化
};

// 待执行动作(总线仲裁排队)
enum {
    PEND_NONE = 0,
    PEND_ENABLE,   // 使能+回零
    PEND_DISABLE,  // 失能
    PEND_MOVE,     // 绝对位置运动
};

struct Config {
    uint16_t addr;             // CAN 地址 1~32
    uint16_t ratio;            // 减速比: J1-J3=100, J4-J6=30
    int8_t   dir;              // 安装方向 +1/-1
    int32_t  soft_min;         // 关节侧软限位 0.1°
    int32_t  soft_max;
    uint16_t settle_tol;       // 到位容差(电机侧 0.1°), 0=默认 10(1.0°)
    uint32_t home_timeout_ms;  // 回零超时, 0=默认 15000
    uint32_t move_timeout_ms;  // 运动超时, 0=默认 30000
};

struct Axis {
    Config cfg;
    zdt::Driver drv;
    uint8_t idx;            // 0~5, 总线仲裁标识
    uint8_t state;          // ST_*
    uint8_t pending;        // PEND_*
    uint8_t op;             // 内部操作
    uint8_t sub;            // 操作子阶段
    uint32_t t_op_start;    // 操作开始时刻(ms)
    uint32_t t_next;        // 下一次轮询读的时刻(节流 100ms)
    int32_t target_joint;   // 目标位移(关节侧 0.1°, 软限位按此判)
    int32_t target_motor;   // 目标绝对位置(电机侧 0.1°, = 下发时 pos_motor + 位移)
    int32_t pos_motor;      // 当前绝对位置(电机侧 0.1°, 原始 cpos 无换算舍入)
    uint16_t move_vel;      // RPM
    uint16_t move_acc;      // RPM/s
    uint16_t move_dec;
    int32_t cpos_joint;     // 最新位置(关节侧 0.1°)
    int16_t vel_rpm;        // 最新转速(RPM)
    uint16_t fault;         // FAULT_*
    uint8_t vel_zero;       // 连续 vel==0 计数(到位判定)
    uint8_t home_set_done;  // 回零 E2 已补设过零点(防重试死循环)
    uint32_t last_err;      // 上次总线错误计数
};

void init(Axis* a, uint8_t idx, HalCan* hal, uint32_t (*now_ms)(void), const Config* cfg);
int  enable(Axis* a);   // 请求使能+回零 (DISABLED -> HOMING -> READY, 由 poll 推进)
int  disable(Axis* a);  // 请求失能 (READY/MOVING -> DISABLED)
int  move(Axis* a, int32_t target_joint, uint16_t vel_rpm, uint16_t acc, uint16_t dec);
void poll(Axis* a, uint32_t now);   // 主循环每周期调用
void clear_fault(Axis* a);          // 清总线缓冲+复位到 DISABLED, 随后重新 enable
uint8_t bus_free(void);             // 总线是否空闲(主循环可在空闲时安全 clear_fault+flush)

// 单位换算(纯函数): 电机侧 0.1° <-> 关节侧 0.1°, 就近舍入(半值远离零)
int32_t motor2joint(int32_t motor_deci, int8_t dir, uint16_t ratio);
int32_t joint2motor(int32_t joint_deci, int8_t dir, uint16_t ratio);

}  // namespace jx

#endif  // JOINT_AXIS_H
