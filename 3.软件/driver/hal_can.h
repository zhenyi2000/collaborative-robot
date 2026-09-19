// hal_can.h —— L0 抽象接口: CAN 帧结构与函数指针后端
//
// 上层(zdt_driver/joint_axis)只依赖本接口, 具体后端:
//   PC 单测   -> test/mock_hal_can.cpp(内存 mock)
//   GD32F303  -> driver/hal_can_gd32.cpp(bxCAN 中断接收, 阶段2 S2 实现)
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#ifndef HAL_CAN_H
#define HAL_CAN_H

#include <stdint.h>

// CAN 帧: 扩展帧 ExtId = (电机地址<<8) | 包序号
typedef struct CanFrame {
    uint32_t ext_id;   // 29 位扩展 ID
    uint8_t  dlc;      // 数据长度 0~8
    uint8_t  data[8];
} CanFrame;

typedef struct HalCan HalCan;

// 后端函数表: 所有函数第一个参数为 HalCan*, ctx 为后端私有数据
struct HalCan {
    // 初始化 CAN 外设(引脚/波特率/过滤器), 0=成功
    int32_t (*init)(HalCan* h);
    // 发送一帧, 0=成功, 非 0=失败
    int32_t (*send)(HalCan* h, const CanFrame* f);
    // 非阻塞接收一帧: 1=取到, 0=缓冲区空
    int32_t (*recv)(HalCan* h, CanFrame* out);
    // 清空接收缓冲
    void (*flush)(HalCan* h);
    // 当前总线错误计数(用于检测总线异常, 变化即异常)
    uint32_t (*err_count)(HalCan* h);
    void* ctx;   // 后端私有数据
};

#endif  // HAL_CAN_H
