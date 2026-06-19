/****************************************************************
 * @file: 	LOAD_Task.h
 * @author: 0
 * @date:	2025.10.5
 * @brief:	2026赛季飞镖上膛电机任务
 * @attention:
 ******************************************************************/
#include "LOAD_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "motor.h"
#include "arm_math.h"
#include "referee.h"
#include "Vofa_send.h"
#include "detect_task.h"
#include "Cboard_To_Nuc_usbd_communication.h"
#include "dart_offset.h"
#include "Shoot_Task.h"

uint8_t Trigger_Fire_Flag = 0;
uint8_t pitch_flag = 0;
uint8_t Load_State = 1;
uint8_t Fire_State = 0;
uint8_t Set_State = 3;
static uint8_t Speed_Ctrl = 0;
static uint8_t Load_Ready_Flag = 0;
uint8_t Load_Slide = 0;
uint8_t Route_Init = 0;
uint8_t Fire_Number = 0;
uint8_t Fire_Times = 0;
uint16_t last_launch_cmd_time = 0;
uint8_t Dart_launch_flag = 0;

static void Load_Dicision_Function(void);
static void Load_Motor_Init(void);
static void Calculate_Load_Motor_Current_with_Target_Angle(void);
static void Manual_Load(void);
static void Auto_Load_with_Filling(void);
static void Reset_All(void);
static void load(void);
static void Dart_Launch(void);
static void Auto_Load_ctrl(void);
static uint8_t Load_WaitMs(uint8_t *active, TickType_t *start_tick, uint32_t delay_ms);
static void Load_WaitReset(uint8_t *active, TickType_t *start_tick);

static uint8_t Load_WaitMs(uint8_t *active, TickType_t *start_tick, uint32_t delay_ms)
{
	if (*active == 0)
	{
		*active = 1;
		*start_tick = xTaskGetTickCount();
		return 0;
	}

	if ((xTaskGetTickCount() - *start_tick) >= pdMS_TO_TICKS(delay_ms))
	{
		*active = 0;
		return 1;
	}

	return 0;
}

static void Load_WaitReset(uint8_t *active, TickType_t *start_tick)
{
	*active = 0;
	*start_tick = 0;
}

void LOAD_Task(void const *argument)
{
	
	Load_Motor_Init();
	vTaskDelay(200);

	while (1)
	{
		Load_Dicision_Function();
		send_motor_200_CAN1(0, 0, load_motor_data[0].target_current, load_motor_data[1].target_current);
//		Vofa_Send_Data4(0,0,load_motor_data[0].target_current,load_motor_data[1].target_current);
		vTaskDelay(2);
	}
}

static void Load_Dicision_Function(void)
{

	if (rc_ctrl.rc.s[1] == 1)
	{
		Speed_Ctrl = 0;
		Trigger_Fire_Flag = 0;
		if (rc_ctrl.rc.s[0] == 1 || rc_ctrl.rc.s[0] == 2)
		{ 
			load_motor_data[1].target_current = 0;
			load_motor_data[0].target_current = 0;
		}
		else if (rc_ctrl.rc.s[0] == 3)
		{
			Manual_Load();
		}
	}
	else if (rc_ctrl.rc.s[1] == 3)
	{
		if (rc_ctrl.rc.s[0] == 1)
		{ 
			Route_Init = 1;
		  Set_State = 1;
		}
		else if (rc_ctrl.rc.s[0] == 3)
		{
      if (Game_Status.game_progress == Game_Progress_Battle)
			{
				Auto_Load_with_Filling();
				Trigger_Fire_Flag = 0;
			}
		}
		else if (rc_ctrl.rc.s[0] == 2)
		{
      if (Game_Status.game_progress == Game_Progress_Battle)
			{
				Auto_Load_with_Filling();
				if(!Dart_Client_Cmd.dart_launch_opening_status)
				{
					Trigger_Fire_Flag = 1;
				}
			}
		}                       
	}
	else if (rc_ctrl.rc.s[1] == 2)
	{
		if (rc_ctrl.rc.s[0] == 1)
		{
			Route_Init = 1;
			Set_State = 1;
		}
		else if (rc_ctrl.rc.s[0] == 3)
		{
			if (Game_Status.game_progress == Game_Progress_Battle)
			{   
			  	Dart_Launch();
				Auto_Load_ctrl();
				Trigger_Fire_Flag = 0;
			}
		}
		else if (rc_ctrl.rc.s[0] == 2)
		{
			if (Game_Status.game_progress == Game_Progress_Battle)
			{
				Dart_Launch();
				Auto_Load_ctrl();
				if(!Dart_Client_Cmd.dart_launch_opening_status)
				{
					Trigger_Fire_Flag = 1;
				}
			}
		}
	}
}

void Update_Dart_Config(uint8_t order, uint8_t dart_id, uint8_t dartflag, float yawoffset, float pitchoffset)
{
	if (order < 1 || order > 4)
		return;

	uint8_t index = order - 1;

	Dart_Offset[index].dart_id = dart_id;
	Dart_Offset[index].is_controlled = dartflag ; // 1=有控镖, 0=无控镖

	if (dartflag == 0)
	{
		Dart_Offset[index].yaw_offset = yawoffset;
		Dart_Offset[index].pitch_offset = pitchoffset;
	}
	else
	{
		Dart_Offset[index].yaw_offset = 0.0f;
		Dart_Offset[index].pitch_offset = pitchoffset;
	}
}

void Process_Dart_Data(DartData_t *data)
{
	Update_Dart_Config(data->order, data->dart_id, data->dartflag,
					   data->yawoffset, data->pitchoffset);
}

static void Reset_All(void)
{
	Fire_State = 0;
	Load_State = 1;
	Load_Slide = 0;
	Fire_Number = 0;
	is_Lock = 0;
	Set_State = 3;
}

static void Load_Motor_Init(void)
{
	const static fp32 m3508l_s_pid[3] = {M3508L_SPEED_KP, M3508L_SPEED_KI, M3508L_SPEED_KD};
	const static fp32 m3508l_p_pid[3] = {M3508L_POSITION_KP, M3508L_POSITION_KI, M3508L_POSITION_KD};

	const static fp32 m3508r_s_pid[3] = {M3508R_SPEED_KP, M3508R_SPEED_KI, M3508R_SPEED_KD};
	const static fp32 m3508r_p_pid[3] = {M3508R_POSITION_KP, M3508R_POSITION_KI, M3508R_POSITION_KD};

	const static fp32 m3508l_s_LOW_pid[3] = {M3508L_SPEED_LOW_KP, M3508L_SPEED_LOW_KI, M3508L_SPEED_LOW_KD};
	const static fp32 m3508l_p_LOW_pid[3] = {M3508L_POSITION_LOW_KP, M3508L_POSITION_LOW_KI, M3508L_POSITION_LOW_KD};

	const static fp32 m3508r_s_LOW_pid[3] = {M3508R_SPEED_LOW_KP, M3508R_SPEED_LOW_KI, M3508R_SPEED_LOW_KD};
	const static fp32 m3508r_p_LOW_pid[3] = {M3508R_POSITION_LOW_KP, M3508R_POSITION_LOW_KI, M3508R_POSITION_LOW_KD};

	/******快速状态pid初始化**********/
	PID_init(&M3508_LEFT_SPEED, PID_POSITION, m3508l_s_pid, M3508L_SPEED_MAX_OUT, M3508L_SPEED_MAX_IOUT);
	PID_init(&M3508_LEFT_POSITION, PID_POSITION, m3508l_p_pid, M3508L_POSITION_MAX_OUT, M3508L_POSITION_MAX_IOUT);

	PID_init(&M3508_RIGHT_SPEED, PID_POSITION, m3508r_s_pid, M3508R_SPEED_MAX_OUT, M3508R_SPEED_MAX_IOUT);
	PID_init(&M3508_RIGHT_POSITION, PID_POSITION, m3508r_p_pid, M3508R_POSITION_MAX_OUT, M3508R_POSITION_MAX_IOUT);

	/******慢速状态pid初始化**********/
	PID_init(&M3508_LEFT_SPEED_LOW, PID_POSITION, m3508l_s_LOW_pid, M3508L_SPEED_LOW_MAX_OUT, M3508L_SPEED_LOW_MAX_IOUT);
	PID_init(&M3508_LEFT_POSITION_LOW, PID_POSITION, m3508l_p_LOW_pid, M3508L_POSITION_LOW_MAX_OUT, M3508L_POSITION_LOW_MAX_IOUT);

	PID_init(&M3508_RIGHT_SPEED_LOW, PID_POSITION, m3508r_s_LOW_pid, M3508R_SPEED_LOW_MAX_OUT, M3508R_SPEED_LOW_MAX_IOUT);
	PID_init(&M3508_RIGHT_POSITION_LOW, PID_POSITION, m3508r_p_LOW_pid, M3508R_POSITION_LOW_MAX_OUT, M3508R_POSITION_LOW_MAX_IOUT);
}

static void Calculate_Load_Motor_Current_with_Target_Angle(void)
{
	/*******快速模式*********/
	if (Speed_Ctrl == 0)
	{
		load_motor_data[0].target_speed_rpm = PID_calc(&M3508_LEFT_POSITION, load_motor_data[0].total_ecd, load_motor_data[0].target_total_ecd);
		load_motor_data[1].target_speed_rpm = PID_calc(&M3508_RIGHT_POSITION, load_motor_data[1].total_ecd, load_motor_data[1].target_total_ecd);
		load_motor_data[0].target_current = PID_calc(&M3508_LEFT_SPEED, load_motor_data[0].speed_rpm, load_motor_data[0].target_speed_rpm);	 // 左上膛电机是3
		load_motor_data[1].target_current = PID_calc(&M3508_RIGHT_SPEED, load_motor_data[1].speed_rpm, load_motor_data[1].target_speed_rpm); // 右上膛电机是4
	}
	/*******慢速模式*********/
	if (Speed_Ctrl == 1)
	{
		load_motor_data[0].target_speed_rpm = PID_calc(&M3508_LEFT_POSITION_LOW, load_motor_data[0].total_ecd, load_motor_data[0].target_total_ecd);
		load_motor_data[1].target_speed_rpm = PID_calc(&M3508_RIGHT_POSITION_LOW, load_motor_data[1].total_ecd, load_motor_data[1].target_total_ecd);
		load_motor_data[0].target_current = PID_calc(&M3508_LEFT_SPEED_LOW, load_motor_data[0].speed_rpm, load_motor_data[0].target_speed_rpm);	 // 左上膛电机是3
		load_motor_data[1].target_current = PID_calc(&M3508_RIGHT_SPEED_LOW, load_motor_data[1].speed_rpm, load_motor_data[1].target_speed_rpm); // 右上膛电机是4
	}
}

// 手动
static void Manual_Load(void)
{
	load_motor_data[0].target_total_ecd = load_motor_data[0].target_total_ecd - (int)(rc_ctrl.rc.ch[1]);
	load_motor_data[1].target_total_ecd = load_motor_data[1].target_total_ecd + (int)(rc_ctrl.rc.ch[1]);
	Calculate_Load_Motor_Current_with_Target_Angle();
}

static void Auto_Load_ctrl(void)
{
	static const uint8_t Load_Slide_Cnt[] = {0, 1, 1};
	static uint8_t pull_head_wait_active = 0;
	static TickType_t pull_head_wait_start_tick = 0;
	static uint8_t fire_hold_wait_active = 0;
	static TickType_t fire_hold_wait_start_tick = 0;
	static uint8_t case_wait_active = 0;
	static TickType_t case_wait_start_tick = 0;
	static uint8_t post_fire_stage = 0;
	static TickType_t post_fire_start_tick = 0;
	static uint8_t post_fire_wait_active = 0;

	switch (Load_State)
	{
		case 1:
		{
			Speed_Ctrl = 0;
			load_motor_data[0].target_total_ecd = PullToEnd_ecd;
			load_motor_data[1].target_total_ecd = -PullToEnd_ecd;
			if (load_motor_data[0].total_ecd > isPullToEnd_ecd || load_motor_data[1].total_ecd < -isPullToEnd_ecd)
			{
				if( Fire_Number >0 )
				{
					Set_State = 2;
					if (Load_WaitMs(&case_wait_active, &case_wait_start_tick, 300))
					{
						Load_State = 2;
						Load_WaitReset(&case_wait_active, &case_wait_start_tick);
					}
				}
				else
				{
					 Load_State = 2;
				}
			}
			break;
		}
		case 2:
		{ 
			Speed_Ctrl = 1;
			load_motor_data[0].target_total_ecd = PullToHead_ecd; 
			load_motor_data[1].target_total_ecd = -PullToHead_ecd;

			if ((load_motor_data[0].target_current < isLeaveTrigger_current && load_motor_data[0].total_ecd < isLeaveTrigger_ecd) || (load_motor_data[1].target_current > -isLeaveTrigger_current && load_motor_data[1].total_ecd > -isLeaveTrigger_ecd)) // 判断是否离开上单位置
			{
				Load_State = 3;
			}
			break;
		}
		case 3:
		{
			if(Fire_Number > 0)
	 	 	{
				Set_State = 0;
	  	}
			Speed_Ctrl = 0;
			load_motor_data[0].target_total_ecd = PullToHead_ecd1; 
			load_motor_data[1].target_total_ecd = -PullToHead_ecd1;

			if (load_motor_data[0].total_ecd < isPullToHead_ecd1 || load_motor_data[1].total_ecd > -isPullToHead_ecd1) 
			{
				Load_State = 4;
			}
			break;
		}
		case 4:
		{
			Speed_Ctrl = 1;
			load_motor_data[0].target_total_ecd = PullToHead_ecd; 
			load_motor_data[1].target_total_ecd = -PullToHead_ecd;

			if (load_motor_data[0].total_ecd < isPullToHead_ecd || load_motor_data[1].total_ecd > -isPullToHead_ecd) 
			{
				if (Load_WaitMs(&pull_head_wait_active, &pull_head_wait_start_tick, 1200))
				{
					Load_State = 5;
					Load_WaitReset(&pull_head_wait_active, &pull_head_wait_start_tick);
				}
			}
			break;
		}
		case 5:
		{
			if(Fire_Number%2 == 0)
			{
				if (is_Lock == 1 && Trigger_Fire_Flag == 1)
				{
					if(post_fire_stage == 0)
					{
						if (!Load_WaitMs(&fire_hold_wait_active, &fire_hold_wait_start_tick, 1600))
						{
							Fire_State = 1;
						}
						else
						{
							Fire_State = 0;
							Load_WaitReset(&fire_hold_wait_active, &fire_hold_wait_start_tick);
							Set_State = 1;
							Fire_Number++;
							pitch_flag = 1;
							post_fire_stage = 1;
						}
					}
					else
					{
						if (post_fire_stage == 1)
						{
							if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 50))
							{
								post_fire_stage = 2;
							}
						}
						else if (post_fire_stage == 2)
						{
							if (Fire_Number <= 3)
							{
								Load_Slide = Load_Slide_Cnt[Fire_Number - 1];
								if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 300))
								{
									Load_State = 1;
									post_fire_stage = 0;
									Load_WaitReset(&post_fire_wait_active, &post_fire_start_tick);
								}
							}
							else
							{
								Load_State = 6;
								post_fire_stage = 0;
							}
						}
					}
				}
			}
			else
			{
				if(Dart_Remaining_Time.dart_remaining_time < 16 && Dart_Remaining_Time.dart_remaining_time > 1)
				{
					if (is_Lock == 1 && Trigger_Fire_Flag == 1)
					{
						if(post_fire_stage == 0)
						{
							if (!Load_WaitMs(&fire_hold_wait_active, &fire_hold_wait_start_tick, 1600))
							{
								Fire_State = 1;
							}
							else
							{
								Fire_State = 0;
								Load_WaitReset(&fire_hold_wait_active, &fire_hold_wait_start_tick);
								Set_State = 1;
								Fire_Number++;
								pitch_flag = 1;
								post_fire_stage = 1;
							}
						}
						else
						{
							if (post_fire_stage == 1)
							{
								if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 50))
								{
									post_fire_stage = 2;
								}
							}
							else if (post_fire_stage == 2)
							{
								if (Fire_Number <= 3)
								{
									Load_Slide = Load_Slide_Cnt[Fire_Number - 1];
									if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 300))
									{
										Load_State = (Fire_Number == 2) ? 7 : 1;
										post_fire_stage = 0;
										Load_WaitReset(&post_fire_wait_active, &post_fire_start_tick);
									}
								}
								else
								{
									Load_State = 6;
									post_fire_stage = 0;
								}
							}
						}
					}
				}
			}
			break;
		}
		case 7:
		{
			if(Dart_launch_flag == 2)
			{
				Load_State = 1;
			}
			break;
		}

		default:
			break;
	}
	Calculate_Load_Motor_Current_with_Target_Angle();
}

static void Auto_Load_with_Filling(void)
{
	static const uint8_t Load_Slide_Cnt[] = {0, 1, 1};
	static uint8_t pull_head_wait_active = 0;
	static TickType_t pull_head_wait_start_tick = 0;
	static uint8_t fire_hold_wait_active = 0;
	static TickType_t fire_hold_wait_start_tick = 0;
	static uint8_t case_wait_active = 0;
	static TickType_t case_wait_start_tick = 0;
	static uint8_t post_fire_stage = 0;
	static TickType_t post_fire_start_tick = 0;
	static uint8_t post_fire_wait_active = 0;

	switch (Load_State)
	{
	case 1:
	{
		Speed_Ctrl = 0;
		load_motor_data[0].target_total_ecd = PullToEnd_ecd;
		load_motor_data[1].target_total_ecd = -PullToEnd_ecd;
		if (load_motor_data[0].total_ecd > isPullToEnd_ecd || load_motor_data[1].total_ecd < -isPullToEnd_ecd)
		{
			if( Fire_Number >0 )
			{
				Set_State = 2;
				if (Load_WaitMs(&case_wait_active, &case_wait_start_tick, 300))
				{
					Load_State = 2;
					Load_WaitReset(&case_wait_active, &case_wait_start_tick);
				}
			}
			else
			{
				Load_State = 2;
			}
		}
		break;
	}
	case 2:
	{
		Speed_Ctrl = 1;
		load_motor_data[0].target_total_ecd = PullToHead_ecd;
		load_motor_data[1].target_total_ecd = -PullToHead_ecd;

		if ((load_motor_data[0].target_current < isLeaveTrigger_current && load_motor_data[0].total_ecd < isLeaveTrigger_ecd) || (load_motor_data[1].target_current > -isLeaveTrigger_current && load_motor_data[1].total_ecd > -isLeaveTrigger_ecd)) // 判断是否离开上单位置
		{
			Load_State = 3;
		}
		break;
	}
    case 3:
	{
		if(Fire_Number > 0)
	 	{
			Set_State = 0;
	  	}
		Speed_Ctrl = 0;
		load_motor_data[0].target_total_ecd = PullToHead_ecd1; 
		load_motor_data[1].target_total_ecd = -PullToHead_ecd1;

		if (load_motor_data[0].total_ecd < isPullToHead_ecd1 || load_motor_data[1].total_ecd > -isPullToHead_ecd1) 
		{
			Load_State = 4;
		}
		break;
	}
	case 4:
	{
		Speed_Ctrl = 1;
		load_motor_data[0].target_total_ecd = PullToHead_ecd; 
		load_motor_data[1].target_total_ecd = -PullToHead_ecd;

		if (load_motor_data[0].total_ecd < isPullToHead_ecd || load_motor_data[1].total_ecd > -isPullToHead_ecd) 
		{
			if (Load_WaitMs(&pull_head_wait_active, &pull_head_wait_start_tick, 400))
			{
				Load_State = 5;
				Load_WaitReset(&pull_head_wait_active, &pull_head_wait_start_tick);
			}
		}
		break;
	}
	case 5:
	{
		if(Dart_Remaining_Time.dart_remaining_time > 1)
		{
			if (is_Lock == 1 && Trigger_Fire_Flag == 1)
			{
				if(post_fire_stage == 0)
				{
					if (!Load_WaitMs(&fire_hold_wait_active, &fire_hold_wait_start_tick, 1600))
					{
						Fire_State = 1;
					}
					else
					{
						Fire_State = 0;
						Load_WaitReset(&fire_hold_wait_active, &fire_hold_wait_start_tick);
						Set_State = 1;
						Fire_Number++;
						pitch_flag = 1;
						post_fire_stage = 1;
					}
				}
				else
				{
					if (post_fire_stage == 1)
					{
						if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 50))
						{
							post_fire_stage = 2;
							Load_WaitReset(&post_fire_wait_active, &post_fire_start_tick);
						}
					}
					else if (post_fire_stage == 2)
					{
						if (Fire_Number <= 3)
						{
							Load_Slide = Load_Slide_Cnt[Fire_Number - 1];
							if (Load_WaitMs(&post_fire_wait_active, &post_fire_start_tick, 300))
							{
								Load_State = 1;
								post_fire_stage = 0;
								Load_WaitReset(&post_fire_wait_active, &post_fire_start_tick);
							}
						}
						else
						{
							Load_State = 6;
							post_fire_stage = 0;
						}
					}
				}
			}
		}
		break;
	}

	default:
		break;
	}
	Calculate_Load_Motor_Current_with_Target_Angle();
}

//static void Dart_Launch(void)
//{
//	static uint8_t Dart_Launch_Cnt = 0;
//	if(Dart_Client_Cmd.operate_launch_cmd_time != last_launch_cmd_time && Dart_Launch_Cnt == 0)
//	{
//		Dart_launch_flag = 1;
//		Dart_Launch_Cnt = 1;
//		last_launch_cmd_time = Dart_Client_Cmd.operate_launch_cmd_time;
//	}
//	else if(Dart_Client_Cmd.dart_launch_opening_status == Dart_State_Close && Dart_Launch_Cnt == 1)
//	{
//		Dart_Launch_Cnt = 2;
//	}
//	else if(Dart_Client_Cmd.operate_launch_cmd_time != last_launch_cmd_time && Dart_Launch_Cnt == 2)
//	{
//		Dart_launch_flag = 2;
//		last_launch_cmd_time = 0;
//	}
//}
//识别飞镖舱门开启次数
static void Dart_Launch(void) 
{
	static uint8_t Dart_Launch_Cnt = 0;
	if(Dart_Client_Cmd.dart_launch_opening_status == Dart_State_Open && Dart_Launch_Cnt == 0)
	{
		Dart_launch_flag = 1;
		Dart_Launch_Cnt = 1;
	}
	else if(Dart_Client_Cmd.dart_launch_opening_status == Dart_State_Close && Dart_Launch_Cnt == 1)
	{
		Dart_Launch_Cnt = 2;
	}
	else if(Dart_Client_Cmd.dart_launch_opening_status == Dart_State_Changing && Dart_Launch_Cnt == 2)
	{
		Dart_launch_flag = 2;
	}
}






