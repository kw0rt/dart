/***************************************************************************************************
 * @file: motor.c
 * @author: 0
 * @date: 2025.9.17
 * @brief: 飞镖电机库
 * @attention:
 ***************************************************************************************************/

#ifndef MOTOR_H
#define MOTOR_H

#include "struct_typedef.h"
#include "pid.h"

#define get_motor_measure(ptr, data)                                   \
    {                                                                  \
        (ptr)->last_ecd = (ptr)->ecd;                                  \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);           \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);     \
        (ptr)->give_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
        (ptr)->temperature = (data)[6];                                  \
    }

/*typedef enum
{
    MIT = 1,
    VEL_POS = 2,
    VEL = 3
} DM_CTRL_MODE; // 达秒电机控制模式结构体，一般用MIT模式
*/
		
typedef struct // 大疆电机结构体
{
	/*实时变量*/
	uint16_t ecd;
	int16_t speed_rpm;
	int16_t give_current;
	uint8_t temperature;
	int16_t last_ecd;
	int32_t total_ecd;
	
	/*目标变量*/
	uint16_t target_ecd;
	int32_t  target_total_ecd;
	int16_t  target_speed_rpm;
	int16_t  target_current;

	/*辅助计算累计编码器变量*/
	int32_t round_cnt;
	int16_t offset_ecd;
	uint8_t offset_flag;
	
	/*速度环和位置环PID变量*/
	pid_type_def speed_pid;
	pid_type_def angle_pid;
	
} motor_data_t;


/*typedef struct // 达妙电机结构体,大yaw 6006
{
    int id;
    int state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float toq;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;

    uint16_t target_pos;
    int16_t target_vel;
    float target_current;
    fp32 INS_speed_now;
    fp32 INS_speed_set;
    fp32 INS_speed_set_last;
    fp32 INS_angle_now;
    fp32 INS_angle_set;
    fp32 INS_angle_set_last;

    pid_type_def speed_pid;
    pid_type_def angle_pid;
    pid_type_def auto_aim_pid;

} DM_motor_data_t; 
*/

/*******************电机结构体***********************/
extern motor_data_t load_motor_data[2];  
extern motor_data_t yaw_motor_data;
extern motor_data_t pitch_motor_data;

#endif