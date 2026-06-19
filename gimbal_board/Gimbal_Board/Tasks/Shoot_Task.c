/****************************************************************
 * @file: 	Shoot_Task.c
 * @brief: 	飞镖发射任务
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
static inline void Set_Filling_Device_PWM(uint16_t ch1_pwm, uint16_t ch2_pwm);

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

/**
 * @brief PWM设置函数
 * @param tim: TIM实例
 * @param ch1_pwm: 通道1 PWM值
 * @param ch2_pwm: 通道2 PWM值
 */
static inline void Set_Filling_Device_PWM(uint16_t ch1_pwm, uint16_t ch2_pwm)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, ch1_pwm);
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, ch2_pwm);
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

/**
 * @brief 装填设置 
 * 根据Set_State的值设置装填设备的位置
 */
static void Dart_Set(void)
{
    // 使用指针指向配置结构体
    const shoot_pwm_config_t *cfg = &shoot_pwm_config;
    
    switch(Set_State)
    {
        case 0:  // 装填设备向下
            Set_Filling_Device_PWM(cfg->filling_down_ch1_pwm, cfg->filling_down_ch2_pwm);
            break;
        case 1:  // 装填设备向上
            Set_Filling_Device_PWM(cfg->filling_up_ch1_pwm, cfg->filling_up_ch2_pwm);
            break;
        case 2:  // 装填设备中间
            Set_Filling_Device_PWM(cfg->filling_mid_ch1_pwm, cfg->filling_mid_ch2_pwm);
            break;
        default:
            break;
    }
}

/**
 * @brief 开火函数
 */
void Fire(void)
{
	const shoot_pwm_config_t *cfg = &shoot_pwm_config;
	TIM1->CCR4 = cfg->fire_pwm;
}

/**
 * @brief 张力函数
 */
void Tension(void)
{
	const shoot_pwm_config_t *cfg = &shoot_pwm_config;
	TIM1->CCR4 = cfg->tension_pwm;
}

/**
 * @brief 装填设备向下函数
 */
void Filling_device_Down(void)
{
	Set_Filling_Device_PWM(shoot_pwm_config.filling_down_ch1_pwm, 
                          shoot_pwm_config.filling_down_ch2_pwm);
}

/**
 * @brief 装填设备向上函数
 */
void Filling_device_Up(void)
{
	Set_Filling_Device_PWM(shoot_pwm_config.filling_up_ch1_pwm, 
                          shoot_pwm_config.filling_up_ch2_pwm);
}

/**
 * @brief 装填设备中间函数
 */
void Filling_device_Middle(void)
{
	Set_Filling_Device_PWM(shoot_pwm_config.filling_mid_ch1_pwm, 
                          shoot_pwm_config.filling_mid_ch2_pwm);
}

/**
 * @brief 飞镖滑行控制
 * 用于控制飞镖的滑行状态，包括触发滑行和重置滑行
 */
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

/**
 * @brief 触发滑行函数
 */
static void Trigger_Glide(void)
{
	const shoot_pwm_config_t *cfg = &shoot_pwm_config;
	TIM1->CCR3 = cfg->glide_pwm;
}

/**
 * @brief 触发重置函数
 */
static void Trigger_Reset(void)
{
	const shoot_pwm_config_t *cfg = &shoot_pwm_config;
	TIM1->CCR3 = cfg->glide_reset_pwm;
}
