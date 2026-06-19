/****************************************************************
 * @file: 	Shoot_Task.h
 * @brief: 	飞镖发射任务头文件
 ******************************************************************/
#ifndef _SHOOT_TASK
#define _SHOOT_TASK

#include "main.h"

void Shoot_Task(void const *argument);
void Fire(void);
void Tension(void);
// void Filling_device_Down(void);
// void Filling_device_Up(void);
// void Filling_device_Middle(void);

extern uint8_t Trigger_Fire_Flag; 
extern uint8_t Load_Slide;      
extern uint8_t Fire_State;       
extern uint8_t Set_State;        

#endif
