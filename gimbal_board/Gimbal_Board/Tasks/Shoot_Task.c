/****************************************************************
 * @file: 	Shoot_Task.c
 * @brief: 	?????FreeRTOS ????????????????????
 * 
 ******************************************************************/
#include "Shoot_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "bsp_tim.h"
#include "referee.h"
#include "arm_math.h"
#include "detect_task.h"
#include "bsp_delay.h"
#include "tim.h"

static void Trigger_Fire(void);
static void Dart_Glide(void);
static void Trigger_Glide(void);
static void Trigger_Reset(void);
static void Dart_Set(void);

typedef struct
{
    uint16_t fire_pwm;
    uint16_t tension_pwm;

    uint16_t filling_down_ch1_pwm;
    uint16_t filling_down_ch2_pwm;

    uint16_t filling_up_ch1_pwm;
    uint16_t filling_up_ch2_pwm;

    uint16_t filling_mid_ch1_pwm;
    uint16_t filling_mid_ch2_pwm;

    uint16_t glide_pwm;
    uint16_t glide_reset_pwm;
} shoot_pwm_config_t;

shoot_pwm_config_t shoot_pwm_config = {
    .fire_pwm = 1200,
    .tension_pwm = 2000,
    .filling_down_ch1_pwm = 1100,
    .filling_down_ch2_pwm = 1900,
    .filling_up_ch1_pwm = 2400,
    .filling_up_ch2_pwm = 530,
    .filling_mid_ch1_pwm = 1150,
    .filling_mid_ch2_pwm = 1800,
    .glide_pwm = 1300,
    .glide_reset_pwm = 2100
};

void Shoot_Task(void const *argument)
{
	while (1)
	{
		if (Trigger_Fire_Flag == 1)
		{
			Trigger_Fire();
		}
		Dart_Set();
		Dart_Glide();
		vTaskDelay(2);
	}
}

static void Trigger_Fire(void)
{
	if (Fire_State == 1)
	{
		Fire();
	}
	else
	{
		Tension();
	}
}

static void Dart_Set(void)
{
    if (Set_State == 1)
    {
        Filling_device_Up();
    }
    else if (Set_State == 0)
    {
        Filling_device_Down();
    }
    else if (Set_State == 2)
    {
        Filling_device_Middle();
    }
}

void Fire(void)
{
	TIM1->CCR4 = shoot_pwm_config.fire_pwm;
}

void Tension(void)
{
	TIM1->CCR4 = shoot_pwm_config.tension_pwm;
}

void Filling_device_Down(void)
{
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, shoot_pwm_config.filling_down_ch1_pwm);
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, shoot_pwm_config.filling_down_ch2_pwm);
}


void Filling_device_Up(void)
{
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, shoot_pwm_config.filling_up_ch1_pwm);
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, shoot_pwm_config.filling_up_ch2_pwm);
}

void Filling_device_Middle(void)
{
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, shoot_pwm_config.filling_mid_ch1_pwm);
  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, shoot_pwm_config.filling_mid_ch2_pwm);
}

static void Dart_Glide(void)
{
    static uint8_t glide_active = 0;
    static TickType_t glide_start_tick = 0;

    TickType_t now = xTaskGetTickCount();

    if (Load_Slide == 1 && glide_active == 0)
    {
        Trigger_Glide();
        glide_active = 1;
        glide_start_tick = now;
    }

    if (glide_active == 1)
    {
        if ((now - glide_start_tick) >= pdMS_TO_TICKS(300))
        {
            Trigger_Reset();
            Load_Slide = 0;
            glide_active = 0;
        }
    }
}

static void Trigger_Glide(void)
{
	TIM1->CCR3 = shoot_pwm_config.glide_pwm;
}

static void Trigger_Reset(void)
{
	TIM1->CCR3 = shoot_pwm_config.glide_reset_pwm; 
}
