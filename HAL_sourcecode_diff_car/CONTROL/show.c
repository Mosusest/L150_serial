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

#include "show.h"

/**************************************************************************
Function: OLED_Show
Input   : none
Output  : none
函数功能：显示屏显示函数
入口参数: 无 
返回  值：无
**************************************************************************/	 	
void Show(void)
{
	memset(OLED_GRAM,0, 128*8*sizeof(u8));	//GRAM清零但不立即刷新，防止花屏

		//==================第二行显示小车模式方式==================//	
		OLED_ShowString(0,0, "Mode:");	//显示模式
		if(Mode==Normal_Mode)					
		{
			OLED_ShowString(50,0,"Normal ");
		    if(APP_ON_Flag==RC_ON)		OLED_ShowString(0,10,"Bluetooth ");	//蓝牙
			else if(PS2_ON_Flag==RC_ON)	OLED_ShowString(0,10,"PS2       ");	//PS2手柄
		    else if(ROS_ON_Flag==RC_ON) OLED_ShowString(0,10,"ROS       ");	//ROS
			else if(Remote_ON_Flag==RC_ON) OLED_ShowString(0,10,"R-C      ");//航模
			else						OLED_ShowString(0,10,"LINKING...");	//两个都没有连接，显示待连接中
		}

		//================第三行显示速度====================//	
		if(Car_Num == Akm_Car)//阿克曼车型转向速度显示角度
		{
									OLED_ShowString(00,20,"SPEED:");
			if( RC_Velocity<0)		OLED_ShowString(50,20,"-");
			else					OLED_ShowString(50,20,"+");
									OLED_ShowNumber(60,20,myabs(RC_Velocity),4,12);
			
			if(APP_ON_Flag == RC_ON)
				OLED_ShowString(98,20,"Pi/5");
			else if(PS2_ON_Flag == RC_ON)
				OLED_ShowString(98,20,"Pi/4");
		}
		else//其他车型转向速度显示差速转向速度
		{
									OLED_ShowString(00,20,"SPEED:");
			if( (Move_X * 1000.0f)<0)		OLED_ShowString(50,20,"-");
			else					OLED_ShowString(50,20,"+");
									OLED_ShowNumber(60,20,myabs((Move_X * 1000.0f)),4,12);
			if( (Move_Z * 1000.0f)<0)		OLED_ShowString(94,20,"-");
			else					OLED_ShowString(94,20,"+");
									OLED_ShowNumber(100,20,myabs((Move_Z * 1000.0f)),4,12);
			
		}

		//=============第四行显示左电机PWM与速度数据=======================//		
								OLED_ShowString(00,30,"L-P:");
		if(MotorA.Motor_Pwm<0)	{OLED_ShowString(30,30,"-"),
								OLED_ShowNumber(36,30,-MotorA.Motor_Pwm,4,12);}
		if(MotorA.Motor_Pwm>=0)	{OLED_ShowString(30,30,"+"),
								OLED_ShowNumber(36,30,MotorA.Motor_Pwm,4,12);}
										
								OLED_ShowString(66,30,"L-E:");

		if(MotorA.Target_Encoder<0)	  	{OLED_ShowString(94,30,"-");OLED_ShowNumber(104,30,-MotorA.Target_Encoder*1000,4,12);}
		if(MotorA.Target_Encoder>=0)  	{OLED_ShowString(94,30,"+");
									OLED_ShowNumber(104,30,MotorA.Target_Encoder*1000,4,12);}

		//=============第五行显示右电机PWM与速度数据=======================//		
								OLED_ShowString(00,40,"R-P:");
		if(MotorB.Motor_Pwm<0){	OLED_ShowString(30,40,"-"),
								OLED_ShowNumber(36,40,-MotorB.Motor_Pwm,4,12);}
		if(MotorB.Motor_Pwm>=0)	{OLED_ShowString(30,40,"+"),
								OLED_ShowNumber(36,40,MotorB.Motor_Pwm,4,12);}
										
								OLED_ShowString(66,40,"R-E:");
		if(MotorB.Target_Encoder<0)		{OLED_ShowString(94,40,"-");OLED_ShowNumber(104,40,-MotorB.Target_Encoder*1000,4,12);}
		if(MotorB.Target_Encoder>=0)  	{OLED_ShowString(94,40,"+");
									OLED_ShowNumber(104,40,MotorB.Target_Encoder*1000,4,12);}

		//=============第六行显示车型，电压与电机开关=======================//
		if(Car_Num == Akm_Car)				OLED_ShowString(0,50,"AKM  ");
		else if(Car_Num == Diff_Car)		OLED_ShowString(0,50,"DIFF ");
		else if(Car_Num == Small_Tank_Car)	OLED_ShowString(0,50,"STANK");
		else 								OLED_ShowString(0,50,"BTANK");
	
								OLED_ShowString(62,50,".");
								OLED_ShowString(86,50,"V");
								OLED_ShowNumber(48,50,Voltage/100,2,12);
								OLED_ShowNumber(70,50,Voltage/10%10,1,12);//显示电压
								OLED_ShowNumber(78,50,Voltage%10,1,12);
		if(Flag_Stop)          	OLED_ShowString(105,50, "OFF");
		else        	          OLED_ShowString(105,50, "ON ");

	//==================刷新==================//
	OLED_Refresh_Gram();	
}

//上位机示波器
/**************************************************************************
函数功能：虚拟示波器往上位机发送数据 关闭显示屏
入口参数：无
返回  值：无
作    者：平衡小车之家
**************************************************************************/
void DataScope(void)
{   
	u8 i;			//计数变量
	u8 Send_Count;	//串口需要发送的数据个数
	float Vol;		//电压变量
	Vol=(float)Voltage/100;
	DataScope_Get_Channel_Data( MotorA.Current_Encoder * 1000.0f, 1 );     	//显示左轮速度，单位mm/s
	DataScope_Get_Channel_Data( MotorB.Current_Encoder * 1000.0f, 2 );    	//显示右轮速度
//	DataScope_Get_Channel_Data( Vol, 3 );               	//显示电池电压 单位：V
	DataScope_Get_Channel_Data(MotorA.Target_Encoder * 1000.0f, 3 ); //用您要显示的数据替换0就行了
	DataScope_Get_Channel_Data(MotorB.Target_Encoder * 1000.0f, 4 );//用您要显示的数据替换0就行了
//	DataScope_Get_Channel_Data(0, 7 );
//	DataScope_Get_Channel_Data( 0, 8 ); 
//	DataScope_Get_Channel_Data(0, 9 );  
//	DataScope_Get_Channel_Data( 0 , 10);
	Send_Count = DataScope_Data_Generate(CHANNEL_NUMBER);//CHANNEL_NUMBER可改变通道数量，目前是4
	for( i = 0 ; i < Send_Count; i++) 
	{
		while((UART4->SR&0X40)==0);  
		UART4->DR = DataScope_OutPut_Buffer[i]; 
	}
}

/**************************************************************************
函数功能：绝对值函数
入口参数：int
返回  值：uint
作    者：平衡小车之家
**************************************************************************/
u16 myabs(int Input)
{
	int Output;
	if(Input > 0)
		Output = Input;
	else
		Output = -Input;
	return Output;
}

