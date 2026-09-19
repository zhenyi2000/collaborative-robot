#include "board.h"
#include "delay.h"

/**********************************************************
*** 阶段2改造: CAN 引脚/波特率/中断初始化移至 driver/hal_can_gd32.cpp
*** (PB8/PB9 partial remap, 避开 USB-C 占用的 PA11/PA12)
*** 本文件保留: 板载 LED(PB2 蓝灯, WeAct BluePill Plus, 高有效)
*** 原始出处: ZDT_X42_V2.0步进闭环控制例程 board.c
*** 技术支持：张大头闭环伺服 https://zhangdatou.taobao.com
**********************************************************/

void led_config(void)
{
	rcu_periph_clock_enable(RCU_GPIOB);
	gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);
}

/**
	*	@brief	板载初始化(其余外设初始化见 hal_can_gd32.cpp)
	*	@param	无
	*	@retval	无
	*/
void board_config(void)
{
	led_config();
}
