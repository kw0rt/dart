/****************************************************************
 * @file: 	DAIL_Task.h
 * @author: 0
 * @date:	2025.10.5
 * @brief:	2026赛季飞镖yaw和行程电机任务
 * @attention:
 ******************************************************************/
#ifndef _DAIL_TASK
#define _DAIL_TASK
#include "pid.h"
#include "dart_offset.h"

#define yaw_angle_pid_Kp 75.0f 
#define yaw_angle_pid_Ki 0.0f 
#define yaw_angle_pid_Kd 0.0f  
#define yaw_angle_pid_max_out 8000.0f
#define yaw_angle_pid_max_iout 50.0f
pid_type_def yaw_angle_PID;
#define yaw_speed_pid_Kp 15.0f 
#define yaw_speed_pid_Ki 0.0f 
#define yaw_speed_pid_Kd 0.1f
#define yaw_speed_pid_max_out 8000.0f
#define yaw_speed_pid_max_iout 200.0f
pid_type_def yaw_speed_PID;

#define M3508_SPEED_PID_KP 9.0f
#define M3508_SPEED_PID_KI 0.001f
#define M3508_SPEED_PID_KD 0.0f
#define M3508_SPEED_PID_MAX_OUT 10000.0f
#define M3508_SPEED_PID_MAX_IOUT 2000.0f
pid_type_def M3508_LENGTH_SPEED;

#define M3508_POSITION_PID_KP 0.5f
#define M3508_POSITION_PID_KI 0.05f
#define M3508_POSITION_PID_KD 0.0f
#define M3508_POSITION_PID_MAX_OUT 5000.0f
#define M3508_POSITION_PID_MAX_IOUT 1000.0f
pid_type_def M3508_LENGTH_POSITION;

#define route_init -98// +5灯上沿，-5飞过
#define visible_offset -200
#define Remote_Coefficient 18.0f
#define slow_rate 35000

/*函数声明*/
void DAIL_Task(void const *argument);

static uint8_t Read_PC6_Input(void);

extern uint8_t Fire_Number;
extern uint8_t Fire_State;
extern uint8_t Route_Init;
extern uint8_t pitch_flag;
extern bool_t is_caliberation;
#endif
