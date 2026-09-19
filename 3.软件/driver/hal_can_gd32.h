// hal_can_gd32.h —— GD32F303 bxCAN 后端(阶段2 S2, 仅 Keil/AC5 编译)
//
// 引脚: PB8=CAN0_RX(上拉输入) / PB9=CAN0_TX(复用推挽), partial remap,
//       避开 BluePill Plus USB-C 占用的 PA11/PA12
// 波特率: 500kbps(APB1=60MHz, prescaler=6, BS1=16TQ, BS2=3TQ, SJW=1TQ)
// 接收: CAN0_RX1 中断 -> 16 帧 SPSC 环形缓冲(ISR 写 head, 主循环写 tail)
//
// 用法:
//   HalCanGd32 h;
//   halcan_gd32::init(&h);        // 填充函数表
//   h.base.init(&h.base);         // 初始化外设(时钟/引脚/波特率/过滤器/中断)
//   之后把 &h.base 作为 HalCan* 传给 zdt_driver/joint_axis
//
// 编译约束(AC5 守门): C++03 子集, 无 STL/异常/RTTI/浮点/动态分配
#ifndef HAL_CAN_GD32_H
#define HAL_CAN_GD32_H

#include "hal_can.h"

struct HalCanGd32 {
    HalCan base;
};

namespace halcan_gd32 {

// 填充 base 函数表(base.ctx = h); 不初始化外设
void init(HalCanGd32* h);

}  // namespace halcan_gd32

#endif  // HAL_CAN_GD32_H
