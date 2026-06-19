/****************************************************************
 * @file: 	DAIL_Task.c
 * @author: 0
 * @date:	2025.10.5
 * @brief:	2026赛季飞镖yaw和行程电机任务
 * @attention:
 ******************************************************************/
#include "DAIL_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "arm_math.h"
#include "Cboard_To_Nuc_usbd_communication.h"
#include "referee.h"
#include "motor.h"
#include "Vofa_send.h"
#include "dart_offset.h"

static void Yaw_Motor_Init(void);
static void Trigger_Motor_Init(void);
static void Yaw_Decision_Function(void);
static void Trigger_Decision_Function(void);
static void Manual_Mode(void);
static void Scan_Mode(void);
static void Pre_Recog_mode(void);
static void Auto_Recog_Mode(void);
static void Trigger_Length_manual_Revise(void);
static void Trigger_Length_Auto_Revise(void);
static void Trigger_Motor_Calculate(void);
static void Trigger_Yaw_Linear_Compensation(void);
static void Route_Init_Function(void);

int16_t route_step = 0;
int8_t route_step_flag = 0;
int8_t route_extra = 0;
static int8_t  route_tweak = 0;
uint8_t is_Lock = 0;
uint8_t is_right = 2;
float offset = 0.0f;
bool_t pitch_init_flag = 1;
uint8_t pc6_state = 1;


void DAIL_Task(void const *argument)
{
	Yaw_Motor_Init();
	Trigger_Motor_Init();
	vTaskDelay(200);

	while (1)
	{
		pc6_state = Read_PC6_Input();
		Yaw_Decision_Function();
		Trigger_Decision_Function();
		send_motor_200_CAN2(0, 0, pitch_motor_data.target_current,yaw_motor_data.target_current);
//    Vofa_Send_Data4(yaw_motor_data.target_total_ecd,yaw_motor_data.total_ecd,yaw_motor_data.target_speed_rpm ,yaw_motor_data.speed_rpm);
//		Vofa_Send_Data4(pitch_motor_data.total_ecd, pitch_motor_data.target_total_ecd, pitch_motor_data.give_current, pitch_motor_data.target_current);
		vTaskDelay(2);
	}
}

static void Yaw_Motor_Init(void)
{
	const static fp32 yaw_speed_pid[3] = {yaw_speed_pid_Kp, yaw_speed_pid_Ki, yaw_speed_pid_Kd};
	const static fp32 yaw_angle_pid[3] = {yaw_angle_pid_Kp, yaw_angle_pid_Ki, yaw_angle_pid_Kd};

	PID_init(&yaw_speed_PID, PID_POSITION, yaw_speed_pid, yaw_speed_pid_max_out, yaw_speed_pid_max_iout);
	PID_init(&yaw_angle_PID, PID_POSITION, yaw_angle_pid, yaw_angle_pid_max_out, yaw_angle_pid_max_iout);
}

static void Trigger_Motor_Init(void)
{
	const static fp32 m3508_lengths[3] = {M3508_SPEED_PID_KP, M3508_SPEED_PID_KI, M3508_SPEED_PID_KD};
	const static fp32 m3508lengthp[3] = {M3508_POSITION_PID_KP, M3508_POSITION_PID_KI, M3508_POSITION_PID_KD};
	PID_init(&M3508_LENGTH_SPEED, PID_POSITION, m3508_lengths, M3508_SPEED_PID_MAX_OUT, M3508_SPEED_PID_MAX_IOUT);
	PID_init(&M3508_LENGTH_POSITION, PID_POSITION, m3508lengthp, M3508_POSITION_PID_MAX_OUT, M3508_POSITION_PID_MAX_IOUT);
}

static void Yaw_Decision_Function(void)
{
	if (rc_ctrl.rc.s[1] == 1)
	{
		if(rc_ctrl.rc.s[0] == 1 )
		{
		  yaw_motor_data.target_current = 0;
		}
		else if (rc_ctrl.rc.s[0] == 2 || rc_ctrl.rc.s[0] == 3)
		{
		  Manual_Mode();
		}
	}
	else if (rc_ctrl.rc.s[1] == 3 || rc_ctrl.rc.s[1] == 2)
	{
		if(Game_Status.game_progress ==Game_Progress_SelfCheck)
		{
			Pre_Recog_mode();
		}
		if(Game_Status.game_progress == Game_Progress_Battle)
		{
			if(Dart_Client_Cmd.dart_launch_opening_status != Dart_State_Close)
			{
				Auto_Recog_Mode();
				if( is_Lock )
				{
					yaw_motor_data.target_current = 0;
				}
					
			}
			else
			{
				yaw_motor_data.target_current = 0;
			}
		}
	}
}

static void Trigger_Decision_Function(void)
{
	if (rc_ctrl.rc.s[1])
	{
		if (rc_ctrl.rc.s[1] == 1)
		{ 
			if (rc_ctrl.rc.s[0] == 2)
			{
				Trigger_Length_manual_Revise();
			}
			if (rc_ctrl.rc.s[0] == 1)
			{
				pitch_motor_data.target_current = 0;
			}
			if (rc_ctrl.rc.s[0] == 3)
			{
				Route_Init_Function();
			}
		}
		else if (rc_ctrl.rc.s[1] == 3 || rc_ctrl.rc.s[1] == 2)
		{
				if(Fire_State)
				{
					pitch_motor_data.target_current = 0;	
				}
				else
				{
					Trigger_Length_Auto_Revise();
					pitch_motor_data.target_total_ecd = -route_step * 38912; 
					Trigger_Motor_Calculate();	
				}
		}
	}	
}

static void Manual_Mode(void)
{
	yaw_motor_data.target_speed_rpm = -rc_ctrl.rc.ch[2] * Remote_Coefficient;
	yaw_motor_data.target_current = PID_calc(&yaw_speed_PID, yaw_motor_data.speed_rpm, yaw_motor_data.target_speed_rpm);
}

static void Scan_Mode(void)
{
	if (is_right == 1)
	{
		yaw_motor_data.target_speed_rpm = -slow_rate;
	}
	else if(is_right == 0)
	{
		yaw_motor_data.target_speed_rpm = slow_rate;
	}
	yaw_motor_data.target_current = PID_calc(&yaw_speed_PID, yaw_motor_data.speed_rpm, yaw_motor_data.target_speed_rpm);   
}

static void Track_Mode(void)
{
	offset = Dart_Offset[Fire_Number].yaw_offset + visible_offset;
	yaw_motor_data.target_speed_rpm = PID_calc(&yaw_angle_PID, Rocket_Data_Receive.pos_x, offset);
	yaw_motor_data.target_current = PID_calc(&yaw_speed_PID, yaw_motor_data.speed_rpm, yaw_motor_data.target_speed_rpm);
}

static void Pre_Recog_mode(void)
{
	if (Rocket_Data_Receive.flag)
		{
			if (Rocket_Data_Receive.pos_x > 400)
			{
				is_right = 0;
				Scan_Mode();
			}
			else if (Rocket_Data_Receive.pos_x < -400)
			{
				is_right = 1;
				Scan_Mode();
			}
			else if (float_abs(Rocket_Data_Receive.pos_x) < 400)
			{
				Track_Mode();
			}
		}
		else
		{
			yaw_motor_data.target_current = 0;
		}
}

static void Auto_Recog_Mode(void)
{
	static uint16_t Lock_Cnt = 0;
	if (!Dart_Offset[Fire_Number].is_controlled)
	{
		if (Rocket_Data_Receive.flag)
		{
			if (Rocket_Data_Receive.pos_x > 400)
			{
				is_right = 0;
				Scan_Mode();
			}
			else if (Rocket_Data_Receive.pos_x < -400)
			{
				is_right = 1;
				Scan_Mode();
			}
			else if (float_abs(Rocket_Data_Receive.pos_x) < 400)
			{
				if (float_abs(Rocket_Data_Receive.pos_x - offset) < 3)
				{
					Lock_Cnt++;
					if (Lock_Cnt > 100)
					{
						is_Lock = 1;
						Lock_Cnt = 0;
					}
				}
				else
				{
					is_Lock = 0;
				}
				Track_Mode();
			}
		}
		else
		{
//			is_Lock = 0;
			yaw_motor_data.target_current = 0;
		}
	}
	else
	{
		is_Lock = 1;
		yaw_motor_data.target_current = 0;
	}
}

static void Route_Init_Function(void)
{
 if(pitch_init_flag)
 {
	 static bool_t pitch_stall_flag = 1;
	 if(pitch_stall_flag)
	 {
			pitch_motor_data.target_speed_rpm = -1000;
			if(!pc6_state)
			{
				pitch_motor_data.target_speed_rpm = 0;
				pitch_motor_data.target_current = 0;
				pitch_stall_flag = 0;
			}
			pitch_motor_data.target_current = PID_calc(&M3508_LENGTH_SPEED, pitch_motor_data.speed_rpm, pitch_motor_data.target_speed_rpm);
	 }

	 else 
	 {
			is_caliberation = 0;
		  total_ecd_zero(&pitch_motor_data);
			pitch_init_flag = 0;
   }
 }
}


static void Trigger_Length_manual_Revise(void)
{
	pitch_motor_data.target_speed_rpm = -rc_ctrl.rc.ch[3] * Remote_Coefficient;
	pitch_motor_data.target_current = PID_calc(&M3508_LENGTH_SPEED, pitch_motor_data.speed_rpm, pitch_motor_data.target_speed_rpm);
}

static void Trigger_Length_Auto_Revise(void)
{
	if(pitch_flag)
	{
		if(Fire_Number > 0)
		{
			route_step += (Dart_Offset[Fire_Number].pitch_offset - Dart_Offset[Fire_Number-1].pitch_offset);
			pitch_flag = 0;
		}
	}

	if(Fire_Number == 4)
	{
		route_step = -10;
	}

	if (Route_Init)
	{
		route_step = route_init + Dart_Offset[0].pitch_offset;
		Route_Init = 0;
	}
}

static void Trigger_Motor_Calculate(void)
{
	if (pitch_motor_data.target_total_ecd >= -30000000 && pitch_motor_data.target_total_ecd <= 300000000)
	{
		pitch_motor_data.target_speed_rpm = PID_calc(&M3508_LENGTH_POSITION, pitch_motor_data.total_ecd, pitch_motor_data.target_total_ecd);
		pitch_motor_data.target_current = PID_calc(&M3508_LENGTH_SPEED, pitch_motor_data.speed_rpm, pitch_motor_data.target_speed_rpm);
	}
	else
	{
		M3508_LENGTH_SPEED.out = 0;
	}
}

/**
 * @brief 读取PC6口输入信号
 * @return uint8_t 0:低电平, 1:高电平
 */
static uint8_t Read_PC6_Input(void)
{
	GPIO_PinState pinState = HAL_GPIO_ReadPin(PC6_INPUT_GPIO_Port, PC6_INPUT_Pin);
	return pinState;
}