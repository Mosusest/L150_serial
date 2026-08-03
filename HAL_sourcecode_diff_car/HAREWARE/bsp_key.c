/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
官网：wheeltec.net
淘宝店铺：shop114407458.taobao.com 
速卖通: https://minibalance.aliexpress.com/store/4455017
版本：V1.0
修改时间：2023-03-02

Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com 
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version: V1.0
Update：2023-03-02

All rights reserved
***********************************************/
  
#include "bsp_key.h"  

#define KEY_DEBOUNCE_TICKS		5U
#define KEY_LONG_PRESS_TICKS	400U
/**************************************************************************
Function: Key_Scan
Input   : none
Output  : none
函数功能：按键检测
入口参数: 无 
返回  值：无
**************************************************************************/	 
//检测是否单击按下
uint8_t Key_Scan(GPIO_TypeDef* GPIOx,uint16_t GPIO_Pin)
{			
	/*检测是否有按键按下 */
	if(HAL_GPIO_ReadPin(GPIOx,GPIO_Pin) == KEY_ON )  
	{	 
		/*等待按键释放 */
		while(HAL_GPIO_ReadPin(GPIOx,GPIO_Pin) == KEY_ON);   
		return 	KEY_ON;	 
	}
	else
		return KEY_OFF;
}

/**************************************************************************
Function: User_Key_Scan
Input   : none
Output  : Key status
函数功能：用户按键检测（单击,长按或双击）
入口参数: 无 
返回  值：返回按键状态
**************************************************************************/	 
//放在5ms中断中调用
uint8_t User_Key_Scan(void)
{
    static uint16_t press_ticks = 0;
	static u16 count_time = 0;		

    if (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == KEY_ON)
    {
        if (count_time < KEY_DEBOUNCE_TICKS){
			count_time++;
			return No_Action;
		}
            
		if(press_ticks < KEY_LONG_PRESS_TICKS)
			press_ticks++;
    }
    else
    {
        if(count_time > 0){
			count_time--;
			return No_Action;
		}
			

		if (press_ticks >= KEY_LONG_PRESS_TICKS)
        {
            press_ticks = 0;
            return Long_Press;
        }

        press_ticks = 0;
    }

    return No_Action;
}

/**************************************************************************
Function: User_Key_Val
Input   : none
Output  : Key status
函数功能：按键值检测
入口参数: 无 
返回  值：无
**************************************************************************/	 
//放在5ms中断中调用
void Get_KeyVal(void)
{
    if (User_Key_Scan() == Long_Press)
        Flag_Show = !Flag_Show;
}

/************************************END OF FILE*******************************/
