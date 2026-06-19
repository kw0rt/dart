/****************************************************************
 * @file: 	LOAD_Task.h
 * @author: 0
 * @date:	2025.10.5
 * @brief:	2026赛季飞镖上膛电机任务
 * @attention:
 ******************************************************************/
#ifndef _LOAD_TASK
#define _LOAD_TASK
#include "pid.h"
#include "Cboard_To_Nuc_usbd_communication.h"

/********************电机控制PID参数********************/

/********************上膛电机PID参数 快速模式*********/
#define M3508L_SPEED_KP 1.1f
#define M3508L_SPEED_KI 0.01f
#define M3508L_SPEED_KD 0.01f
#define M3508L_SPEED_MAX_OUT 16000.0f  // 8000//16000(原)
#define M3508L_SPEED_MAX_IOUT 10000.0f // 6000//16000
pid_type_def M3508_LEFT_SPEED;
#define M3508L_POSITION_KP 1.2f//11
#define M3508L_POSITION_KI 0.001f
#define M3508L_POSITION_KD 1.0f		// 110
#define M3508L_POSITION_MAX_OUT 5000.0f //6000// 8000
#define M3508L_POSITION_MAX_IOUT 3000.0f//6000
pid_type_def M3508_LEFT_POSITION;
#define M3508R_SPEED_KP 1.1f
#define M3508R_SPEED_KI 0.01f
#define M3508R_SPEED_KD 0.01f
#define M3508R_SPEED_MAX_OUT 16000.0f
#define M3508R_SPEED_MAX_IOUT 10000.0f
pid_type_def M3508_RIGHT_SPEED;
#define M3508R_POSITION_KP 1.2f
#define M3508R_POSITION_KI 0.001f
#define M3508R_POSITION_KD 1.0f
#define M3508R_POSITION_MAX_OUT 5000.0f // 8000
#define M3508R_POSITION_MAX_IOUT 3000.0f
pid_type_def M3508_RIGHT_POSITION;
/********************上膛电机PID参数 慢速模式*********/
#define M3508L_SPEED_LOW_KP 3.0f
#define M3508L_SPEED_LOW_KI 0.01f
#define M3508L_SPEED_LOW_KD 0.01f
#define M3508L_SPEED_LOW_MAX_OUT 8000.0f  // 8000
#define M3508L_SPEED_LOW_MAX_IOUT 1000.0f // 6000
pid_type_def M3508_LEFT_SPEED_LOW;
#define M3508L_POSITION_LOW_KP 11.0f
#define M3508L_POSITION_LOW_KI 0.5f
#define M3508L_POSITION_LOW_KD 110.0f // 110
#define M3508L_POSITION_LOW_MAX_OUT 100.0f
#define M3508L_POSITION_LOW_MAX_IOUT 150.0f
pid_type_def M3508_LEFT_POSITION_LOW;
#define M3508R_SPEED_LOW_KP 3.0f
#define M3508R_SPEED_LOW_KI 0.01f
#define M3508R_SPEED_LOW_KD 0.01f
#define M3508R_SPEED_LOW_MAX_OUT 8000.0f
#define M3508R_SPEED_LOW_MAX_IOUT 1000.0f
pid_type_def M3508_RIGHT_SPEED_LOW;
#define M3508R_POSITION_LOW_KP 11.0f
#define M3508R_POSITION_LOW_KI 0.5f
#define M3508R_POSITION_LOW_KD 110.0f
#define M3508R_POSITION_LOW_MAX_OUT 100.0f
#define M3508R_POSITION_LOW_MAX_IOUT 150.0f
pid_type_def M3508_RIGHT_POSITION_LOW;
/*****************************流程对应*******************/
#define PullToEnd_ecd 1090000
#define isPullToEnd_ecd 1085000
#define isLeaveTrigger_ecd 1025000// 1055000
#define isLeaveTrigger_current 800
#define PullToHead_ecd1 7000
#define isPullToHead_ecd1 8000
#define PullToHead_ecd 2000
#define isPullToHead_ecd 2500

/*函数声明*/
void LOAD_Task(void const * argument);
void Process_Dart_Data(DartData_t *data);
void Update_Dart_Config(uint8_t order, uint8_t dart_id, uint8_t dartflag, float yawoffset, float pitchoffset);
extern uint8_t is_Lock;
extern uint8_t pitch_flag;
#endif
