#ifndef __BOARD_H
#define __BOARD_H

#include "gd32f30x.h"

/**********************************************************
*** 阶段2改造: CAN 相关声明(nvic_config/can_config)移至 hal_can_gd32.cpp
*** 原始出处: ZDT_X42_V2.0步进闭环控制例程 board.h
*** 技术支持：张大头闭环伺服 https://zhangdatou.taobao.com
**********************************************************/

#ifdef __cplusplus
extern "C" {
#endif

void led_config(void);
void board_config(void);

#ifdef __cplusplus
}
#endif

#endif
