/********************************************************************************************************************************************
 * @file: bsp_can.c
 * @author: Shiki
 * @date: 2025.9.23
 * @brief:	哨兵2026赛季CAN总线支持包，此为云台C板相关的CAN接收和发送代码
 * *******************************************************************************************************************************************
 * @attention: 1.哨兵can报文发送的流程是在各个task计算出需要向电机或其他设备（超电，另一块C板）需要发送的数据后，在xxx_task.c中调用
 *             Allocate_Can_Buffer（）或者Ctrl_DM_Motor()。调用规则为如果是向达秒电机发送can报文，则调用Ctrl_DM_Motor()，其他直接
 *             调用Allocate_Can_Buffer()。这两个函数的最终目的是将各个task要发送的can报文填充入对应的can报文缓冲区（CanTxMsgTypeDef类型的全局结构体变量)，
 * 			   最后can报文会在定时器中断函数中统一发送。
 *
 *             2.如果要控制某一种can报文的发送频率，可以在定时器中断回调函数修改频率。
 *
 *			   3.如果can报文因为没有空闲邮箱而发送失败，会送入基于freertos创建的队列在有空闲邮箱时尝试重新发送。
 **********************************************************************************************************************************************/
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "main.h"
// #include "motor.h"
#include "detect_task.h"
#include "user_common_lib.h"
#include "string.h"

#define P_MIN -3.1415926f
#define P_MAX 3.1415926f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

///************************达秒电机控制参数**********************************/
// #define KP_MIN 0.0f
// #define KP_MAX 500.0f
// #define KD_MIN 0.0f
// #define KD_MAX 5.0f
// #define V_MIN -45.0f
// #define V_MAX 45.0f
// #define T_MIN -15.0f
// #define T_MAX 15.0f
// #define P_MIN -12.56637f
// #define P_MAX 12.56637f

/*********************************CAN接收ID*******************************************/
#define M3508_L_ID 0x203 // 左上膛电机
#define M3508_R_ID 0x204 // 右上膛电机
#define M3508_pitch_ID 0x203
#define M3508_yaw_ID 0x204

bool_t is_caliberation = 1;
/*********************************CAN发送ID*******************************************/
// #define RC_TO_CHASSIS_FIRST_ID 0x102  // CAN2,向下板发送遥控器数据
// #define RC_TO_CHASSIS_SECOND_ID 0x100 // CAN2,发什么待定
// #define BIG_YAW_DM6006_TransID 0x01	  // CAN2,DM6006

// #define SMALL_YAW_AND_PITCH_TransID 0x1FF // CAN1,两个6020一起发
// #define FRIC_M3508_TransID 0x200		  // CAN1,两个3508一起发
// #define DIAL_TransID 0x312				  // CAN1,暂未确定电机型号，待定

/*******************************CAN发送时的外设实例映射********************************/
// #define RC_TO_CHASSIS_FIRST_CAN hcan2
// #define RC_TO_CHASSIS_SECOND_CAN hcan2
// #define BIG_YAW_DM6006_TransCAN hcan2

// #define SMALL_YAW_AND_PITCH_TransCAN hcan1
// #define FRIC_M3508_TransCAN hcan1
// #define DIAL_TransCAN hcan1
/*******************************CAN发送相关宏定义********************************/
// #define CAN_TX_TIM_DIV2 2
// #define CAN_TX_TIM_DIV3 3
// #define CAN_TX_TIM_DIV4 4
// #define CAN_TX_TIM_DIV5 5
// #define CAN_TX_QUEUE_LENGTH 64
/*******************************************************************************/
CAN_RxHeaderTypeDef rx_header; // debug用，看can接收正不正常
// int32_t trans_freq = 0; // can发送定时器的中断回调函数每秒执行次数，配合dwt使用
/*********************************************CAN发送队列*********************************************************************/
QueueHandle_t CAN1_resend_queue; // CAN1消息队列句柄,此队列用于储存CAN1第一次发送失败的消息
QueueHandle_t CAN2_resend_queue; // CAN2消息队列句柄，此队列用于储存CAN2第一次发送失败的消息

// #define RC_TO_CHASSIS_FIRST_RESEND_QUEUE CAN2_resend_queue
// #define RC_TO_CHASSIS_SECOND_RESEND_QUEUE CAN2_resend_queue
// #define BIG_YAW_DM6006_RESEND_QUEUE CAN2_resend_queue
// #define SMALL_YAW_AND_PITCH_RESEND_QUEUE CAN1_resend_queue
// #define FRIC_M3508_RESEND_QUEUE CAN1_resend_queue
// #define DIAL_RESEND_QUEUE CAN1_resend_queue
///*********************************************CAN发送缓冲区*********************************************************************/
// CanTxMsgTypeDef rc_to_chassis_first_send_buffer;  // 传rc_ctrl.rc.ch数组的前四个元素的can报文全局缓冲区
// CanTxMsgTypeDef rc_to_chassis_second_send_buffer; // 传rc_ctrl.rc.ch数组的第五个元素和rc_ctrl.rc.s数组的can报文全局缓冲区
// CanTxMsgTypeDef big_yaw_send_buffer;			  // 大yaw轴达妙6006 can报文全局缓冲区
// CanTxMsgTypeDef small_yaw_and_pitch_send_buffer;  // pitch轴，小yaw轴6020 can报文全局缓冲区
// CanTxMsgTypeDef fric_send_buffer;				  // 摩擦轮3508can报文全局缓冲区
// CanTxMsgTypeDef dial_send_buffer;				  // 拨弹盘can报文全局缓冲区

/**
 * @description: 配置can过滤器，开启can外设以及需要的中断
 * @return 无
 */
void Can_Filter_Init(void)
{
	CAN_FilterTypeDef can_filter_st;
	can_filter_st.FilterActivation = ENABLE;
	can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
	can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
	can_filter_st.FilterIdHigh = 0x0000;
	can_filter_st.FilterIdLow = 0x0000;
	can_filter_st.FilterMaskIdHigh = 0x0000;
	can_filter_st.FilterMaskIdLow = 0x0000;
	can_filter_st.FilterBank = 0;
	can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
	HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
	HAL_CAN_Start(&hcan1);
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

	can_filter_st.SlaveStartFilterBank = 14;
	can_filter_st.FilterBank = 14;
	HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
	HAL_CAN_Start(&hcan2);
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

///**
// * @description: CAN缓冲区初始化
// * @return {*} 无
// */
// void Can_Buffer_Init(void)
//{
//	// 定义缓冲区与对应StdId的映射关系（数组批量处理）
//	struct
//	{
//		CanTxMsgTypeDef *buffer;
//		uint32_t stdId;
//	} buffer_list[] = {
//		{&rc_to_chassis_first_send_buffer, RC_TO_CHASSIS_FIRST_ID},
//		{&rc_to_chassis_second_send_buffer, RC_TO_CHASSIS_SECOND_ID},
//		{&big_yaw_send_buffer, BIG_YAW_DM6006_TransID},
//		{&small_yaw_and_pitch_send_buffer, SMALL_YAW_AND_PITCH_TransID},
//		{&fric_send_buffer, FRIC_M3508_TransID},
//		{&dial_send_buffer, DIAL_TransID}};

//	// 遍历数组，批量初始化所有缓冲区。需要注意初始化的值应保证目标电流为0，防止电机疯转。
//	// 对于dm以外的电机，初始化为0。对于dm电机需要经过dm协议转换，不能直接赋0！！！！！！！！
//	for (size_t i = 0; i < sizeof(buffer_list) / sizeof(buffer_list[0]); i++)
//	{
//		buffer_list[i].buffer->tx_header.IDE = CAN_ID_STD;			   // 标准帧
//		buffer_list[i].buffer->tx_header.RTR = CAN_RTR_DATA;		   // 数据帧
//		buffer_list[i].buffer->tx_header.DLC = 0x08;				   // 数据长度8字节
//		buffer_list[i].buffer->tx_header.StdId = buffer_list[i].stdId; // CAN Id

//		if (buffer_list[i].stdId == BIG_YAW_DM6006_TransID)
//		{
//			uint16_t pos_init, vel_init, kp_init, kd_init, tor_init;
//			pos_init = float_to_uint(0, P_MIN, P_MAX, 16);
//			vel_init = float_to_uint(0, V_MIN, V_MAX, 12);
//			kp_init = float_to_uint(0, KP_MIN, KP_MAX, 12);
//			kd_init = float_to_uint(0, KD_MIN, KD_MAX, 12);
//			tor_init = float_to_uint(0, T_MIN, T_MAX, 12);
//			buffer_list[i].buffer->data[0] = (pos_init >> 8);
//			buffer_list[i].buffer->data[1] = pos_init;
//			buffer_list[i].buffer->data[2] = (vel_init >> 4);
//			buffer_list[i].buffer->data[3] = ((vel_init & 0xF) << 4) | (kp_init >> 8);
//			buffer_list[i].buffer->data[4] = kp_init;
//			buffer_list[i].buffer->data[5] = (kd_init >> 4);
//			buffer_list[i].buffer->data[6] = ((kd_init & 0xF) << 4) | (tor_init >> 8);
//			buffer_list[i].buffer->data[7] = tor_init;
//		}
//		else
//		{
//			memset(buffer_list[i].buffer->data, 0, sizeof(buffer_list[i].buffer->data));
//		}
//	}
//}

///**
// * @description: 基于freertos创建CAN发送队列
// * @return 无
// */
// void Create_Can_Send_Queues()
//{
//	taskENTER_CRITICAL(); // 进入临界区

//	CAN1_resend_queue = xQueueCreate(CAN_TX_QUEUE_LENGTH, sizeof(CanTxMsgTypeDef));
//	CAN2_resend_queue = xQueueCreate(CAN_TX_QUEUE_LENGTH, sizeof(CanTxMsgTypeDef));

//	taskEXIT_CRITICAL(); // 退出临界区

//	if (CAN1_resend_queue == NULL || CAN2_resend_queue == NULL)

//		Error_Handler();
//}

/*********************************************CAN接收函数*********************************************************************/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	uint8_t rx_data[8];
	if (hcan == &hcan1)
	{
		HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

		switch (rx_header.StdId)
		{
		case M3508_L_ID:
		{
			get_motor_measure(&load_motor_data[0], rx_data);
			calculate_motor3508_total_angle(&load_motor_data[0]);
			break;
		}

		case M3508_R_ID:
		{
			get_motor_measure(&load_motor_data[1], rx_data);
			calculate_motor3508_total_angle(&load_motor_data[1]);
			break;
		}
		default:
		{
			break;
		}
		}
	}
	if (hcan == &hcan2)
	{
		HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
		switch (rx_header.StdId)
		{
		case M3508_pitch_ID:
		{
			get_motor_measure(&pitch_motor_data, rx_data);
			calculate_motor3508_total_angle(&pitch_motor_data);
			break;
		}
		case M3508_yaw_ID:
		{
			get_motor_measure(&yaw_motor_data, rx_data);
			calculate_motor3508_total_angle(&yaw_motor_data);
			/*int16_t temp1 = yaw_motor_data.ecd - yaw_motor_data.last_ecd;
			int16_t temp2 = temp1 + (temp1 < 0 ? 8192 : -8192);
			//				yaw_motor_data.total_ecd+=abs(temp2)<abs(temp1)?temp2:temp1;

			if ((abs(temp1) > 8) || abs(yaw_motor_data.last_ecd - yaw_motor_data.ecd) > 8)
			{
				if (yaw_motor_data.last_ecd < 4096 && yaw_motor_data.ecd > 4096 && yaw_motor_data.speed_rpm < 0) //
					yaw_motor_data.target_total_ecd += (temp1)-8192;
				else if (yaw_motor_data.ecd < 4096 && yaw_motor_data.last_ecd > 4096 && yaw_motor_data.speed_rpm > 0) //
					yaw_motor_data.total_ecd += 8192 + (temp1);
				else
					yaw_motor_data.total_ecd += yaw_motor_data.ecd - yaw_motor_data.last_ecd;
			}
			// 高精度场合使用该代码和上一个代码互补*/
			break;
		}
		default:
		{
			break;
		}
		}
	}
}


/*****************************************can发送函数*****************************************************************/

/**	注意			   1FF控制报文的电机有id5-8的3508和2006以及	id1-4的6020
							   200控制报文的电机有id1-4的3508和2006
							   2FF控制报文的电机有id5-8的6020



**						     设置电机电流
  * brief	  	     向电机电调发送目标电流值
  * param[in]      motor_current[0]:ID=
	*
	* postscript		 通信：CAN1 	控制报文为1FF 3508 2006  id  5-8
													   6020  id 1-4	*/

void send_motor_1FF_CAN1(int16_t motor1_current, int16_t motor2_current, int16_t motor3_current, int16_t motor4_current)
{
	CAN_TxHeaderTypeDef motor3508_current_setting_tx_message;
	uint8_t motor3508_current_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor3508_current_setting_tx_message.StdId = 0x1FF;
	motor3508_current_setting_tx_message.RTR = CAN_RTR_DATA;
	motor3508_current_setting_tx_message.IDE = CAN_ID_STD;
	motor3508_current_setting_tx_message.DLC = 0x08;

	motor3508_current_setting_can_send_data[0] = motor1_current >> 8;
	motor3508_current_setting_can_send_data[1] = motor1_current & 0xff;
	motor3508_current_setting_can_send_data[2] = motor2_current >> 8;
	motor3508_current_setting_can_send_data[3] = motor2_current & 0xff;
	motor3508_current_setting_can_send_data[4] = motor3_current >> 8;
	motor3508_current_setting_can_send_data[5] = motor3_current & 0xff;
	motor3508_current_setting_can_send_data[6] = motor4_current >> 8;
	motor3508_current_setting_can_send_data[7] = motor4_current & 0xff;

	HAL_CAN_AddTxMessage(&hcan1, &motor3508_current_setting_tx_message, motor3508_current_setting_can_send_data, &send_mail_box);
}

void send_motor_1FF_CAN2(int16_t motor1_current, int16_t motor2_current, int16_t motor3_current, int16_t motor4_current)
{
	CAN_TxHeaderTypeDef motor3508_current_setting_tx_message;
	uint8_t motor3508_current_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor3508_current_setting_tx_message.StdId = 0x1FF; // ID从1到4
	motor3508_current_setting_tx_message.RTR = CAN_RTR_DATA;
	motor3508_current_setting_tx_message.IDE = CAN_ID_STD;
	motor3508_current_setting_tx_message.DLC = 0x08;

	motor3508_current_setting_can_send_data[0] = motor1_current >> 8;
	motor3508_current_setting_can_send_data[1] = motor1_current & 0xff;
	motor3508_current_setting_can_send_data[2] = motor2_current >> 8;
	motor3508_current_setting_can_send_data[3] = motor2_current & 0xff;
	motor3508_current_setting_can_send_data[4] = motor3_current >> 8;
	motor3508_current_setting_can_send_data[5] = motor3_current & 0xff;
	motor3508_current_setting_can_send_data[6] = motor4_current >> 8;
	motor3508_current_setting_can_send_data[7] = motor4_current & 0xff;

	HAL_CAN_AddTxMessage(&hcan2, &motor3508_current_setting_tx_message, motor3508_current_setting_can_send_data, &send_mail_box);
}

void send_motor_200_CAN1(int16_t motor1_current_or_voltage, int16_t motor2_current_or_voltage, int16_t motor3_current_or_voltage, int16_t motor4_current_or_voltage)
{
	CAN_TxHeaderTypeDef motor_3508current_or_6020voltage_setting_tx_message;
	uint8_t motor_3508current_or_6020voltage_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor_3508current_or_6020voltage_setting_tx_message.StdId = 0x200;
	motor_3508current_or_6020voltage_setting_tx_message.RTR = CAN_RTR_DATA;
	motor_3508current_or_6020voltage_setting_tx_message.IDE = CAN_ID_STD;
	motor_3508current_or_6020voltage_setting_tx_message.DLC = 0x08;

	motor_3508current_or_6020voltage_setting_can_send_data[0] = motor1_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[1] = motor1_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[2] = motor2_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[3] = motor2_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[4] = motor3_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[5] = motor3_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[6] = motor4_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[7] = motor4_current_or_voltage & 0xff;

	HAL_CAN_AddTxMessage(&hcan1, &motor_3508current_or_6020voltage_setting_tx_message, motor_3508current_or_6020voltage_setting_can_send_data, &send_mail_box);
}

void send_motor_200_CAN2(int16_t motor1_current_or_voltage, int16_t motor2_current_or_voltage, int16_t motor3_current_or_voltage, int16_t motor4_current_or_voltage)
{
	CAN_TxHeaderTypeDef motor_3508current_or_6020voltage_setting_tx_message;
	uint8_t motor_3508current_or_6020voltage_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor_3508current_or_6020voltage_setting_tx_message.StdId = 0x200;
	motor_3508current_or_6020voltage_setting_tx_message.RTR = CAN_RTR_DATA;
	motor_3508current_or_6020voltage_setting_tx_message.IDE = CAN_ID_STD;
	motor_3508current_or_6020voltage_setting_tx_message.DLC = 0x08;

	motor_3508current_or_6020voltage_setting_can_send_data[0] = motor1_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[1] = motor1_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[2] = motor2_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[3] = motor2_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[4] = motor3_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[5] = motor3_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[6] = motor4_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[7] = motor4_current_or_voltage & 0xff;

	HAL_CAN_AddTxMessage(&hcan2, &motor_3508current_or_6020voltage_setting_tx_message, motor_3508current_or_6020voltage_setting_can_send_data, &send_mail_box);
}

void send_motor_2FF_CAN1(int16_t motor1_current_or_voltage, int16_t motor2_current_or_voltage, int16_t motor3_current_or_voltage, int16_t motor4_current_or_voltage)
{
	CAN_TxHeaderTypeDef motor_3508current_or_6020voltage_setting_tx_message;
	uint8_t motor_3508current_or_6020voltage_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor_3508current_or_6020voltage_setting_tx_message.StdId = 0x2FF;
	motor_3508current_or_6020voltage_setting_tx_message.RTR = CAN_RTR_DATA;
	motor_3508current_or_6020voltage_setting_tx_message.IDE = CAN_ID_STD;
	motor_3508current_or_6020voltage_setting_tx_message.DLC = 0x08;

	motor_3508current_or_6020voltage_setting_can_send_data[0] = motor1_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[1] = motor1_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[2] = motor2_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[3] = motor2_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[4] = motor3_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[5] = motor3_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[6] = motor4_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[7] = motor4_current_or_voltage & 0xff;

	HAL_CAN_AddTxMessage(&hcan1, &motor_3508current_or_6020voltage_setting_tx_message, motor_3508current_or_6020voltage_setting_can_send_data, &send_mail_box);
}

void send_motor_2FF_CAN2(int16_t motor1_current_or_voltage, int16_t motor2_current_or_voltage, int16_t motor3_current_or_voltage, int16_t motor4_current_or_voltage)
{
	CAN_TxHeaderTypeDef motor_3508current_or_6020voltage_setting_tx_message;
	uint8_t motor_3508current_or_6020voltage_setting_can_send_data[8];
	uint32_t send_mail_box;

	motor_3508current_or_6020voltage_setting_tx_message.StdId = 0x2FF;
	motor_3508current_or_6020voltage_setting_tx_message.RTR = CAN_RTR_DATA;
	motor_3508current_or_6020voltage_setting_tx_message.IDE = CAN_ID_STD;
	motor_3508current_or_6020voltage_setting_tx_message.DLC = 0x08;

	motor_3508current_or_6020voltage_setting_can_send_data[0] = motor1_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[1] = motor1_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[2] = motor2_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[3] = motor2_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[4] = motor3_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[5] = motor3_current_or_voltage & 0xff;
	motor_3508current_or_6020voltage_setting_can_send_data[6] = motor4_current_or_voltage >> 8;
	motor_3508current_or_6020voltage_setting_can_send_data[7] = motor4_current_or_voltage & 0xff;

	HAL_CAN_AddTxMessage(&hcan2, &motor_3508current_or_6020voltage_setting_tx_message, motor_3508current_or_6020voltage_setting_can_send_data, &send_mail_box);
}

/*****************************************电机数据处理*****************************************************************/
/**	[1]
 * brief					根据获取的3508编码器数据，设法计算出它总的转动的编码器角度
 *	param[out]		总角度结构体变量指针(因为要给结构体赋值)
 *	param[in]			从can接收电机数据的结构体，用值传递
 * postscript		只要转一圈编码器改变8192的都适用				*/
void calculate_motor3508_total_angle(motor_data_t *motor_data)
{
	if(is_caliberation)
	{
	if (motor_data->offset_flag == 0)
	{
		motor_data->offset_ecd = motor_data->ecd;
		motor_data->round_cnt = 0;
		motor_data->offset_flag = 1;
	}
	else
	{
		if (motor_data->ecd - motor_data->last_ecd > 4096)
			motor_data->round_cnt--;
		if (motor_data->ecd - motor_data->last_ecd < -4096)
			motor_data->round_cnt++;
	}
	motor_data->total_ecd = motor_data->round_cnt * (int64_t)8192 + motor_data->ecd - motor_data->offset_ecd;
	}
}

void total_ecd_zero(motor_data_t *motor_data)
{
	if(!is_caliberation)
	{
		motor_data->offset_flag = 0;
		motor_data->target_current = 0;
		is_caliberation = 1;
	}
}

/** [2]
/*******绝对值函数********/
int64_t int64_abs(int64_t x)
{
	if (x >= 0)
		return x;
	else
		return -x;
}

float float_abs(float x)
{
	if (x >= 0)
		return x;
	else
		return -x;
}

///*********************************************************填充CAN消息缓冲区************************************************************************/
///**
// * @description: 将待发送的can报文送入对应的缓冲区，在CAN_TX_TimerIRQHandler()函数中将缓冲区中的can报文统一定时发送
// * @return 无
// * @param {int16_t} data1/2/3/4  标准can数据帧的数据域，一共八个字节，这边用int16_t接收是考虑兼容大疆系列电机can数据发送协议，对于别的can报文需要做一些类型转换处理
// * @param {CAN_TX_ID} can_id can报文id
// * @attention 将DM电机can数据帧送入缓冲区需调用Ctrl_DM_Motor（）函数，原因是达秒电机的can数据帧传输的数据有五个，需要先在Ctrl_DM_Motor（）进行处理后再在其内部调用Allocate_Can_Buffer（）
// */
// void Allocate_Can_Buffer(int16_t data1, int16_t data2, int16_t data3, int16_t data4, CAN_CMD_ID can_cmd_id)
//{
//	CanTxMsgTypeDef *pTxMsg = NULL;						  // 声明缓冲区指针
//	int16_t data_array[4] = {data1, data2, data3, data4}; // 数据打包成数组，方便循环处理

//	// 根据命令ID，让指针指向对应的缓冲区
//	switch (can_cmd_id)
//	{
//	case CAN_RC_TO_CHASSIS_FIRST_CMD:
//		pTxMsg = &rc_to_chassis_first_send_buffer;
//		break;
//	case CAN_RC_TO_CHASSIS_SECOND_CMD:
//		pTxMsg = &rc_to_chassis_second_send_buffer;
//		break;
//	case CAN_BIG_YAW_CMD:
//		pTxMsg = &big_yaw_send_buffer;
//		break;
//	case CAN_SMALL_YAW_AND_PITCH_CMD:
//		pTxMsg = &small_yaw_and_pitch_send_buffer;
//		break;
//	case CAN_FRIC_CMD:
//		pTxMsg = &fric_send_buffer;
//		break;
//	case CAN_DIAL_CMD:
//		pTxMsg = &dial_send_buffer;
//		break;
//	default:
//		return; // 无效命令，直接返回
//	}

//	// 统一处理数据填充
//	for (int i = 0; i < 4; i++)
//	{
//		pTxMsg->data[2 * i] = (data_array[i] >> 8) & 0xFF; // 高8位
//		pTxMsg->data[2 * i + 1] = data_array[i] & 0xFF;	   // 低8位
//	}
//}

// void Ctrl_DM_Motor(float _pos, float _vel, float _KP, float _KD, float _torq) // can2
//{
//	uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
//	pos_tmp = float_to_uint(_pos, -12.5, 12.5, 16);
//	vel_tmp = float_to_uint(_vel, -45, 45, 12);
//	kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
//	kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
//	tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);

//	uint16_t data1, data2, data3, data4;
//	data1 = pos_tmp;
//	data2 = ((vel_tmp >> 4) << 8) | ((vel_tmp & 0x0F) << 4 | (kp_tmp >> 8));
//	data3 = ((kp_tmp & 0xFF) << 8) | (kd_tmp >> 4);
//	data4 = ((kd_tmp & 0x0F) << 12) | tor_tmp;

//	Allocate_Can_Buffer(data1, data2, data3, data4, CAN_BIG_YAW_CMD);
//}

///*********************************************定时发送CAN报文的中断回调函数***********************************************************/
///**
// * @description: tim5定时器计数溢出中断回调函数，用于以固定频率发送can报文，函数体每2ms执行一次
// * @return {*}
// */
// void CAN_TX_TimerIRQHandler()
//{
//	// static int flag = 0;
//	// static float start_time = 0;

//	// if (flag == 0)
//	// {
//	// 	start_time = DWT_GetTimeline_ms();
//	// 	flag = 1;
//	// }
//	// if (flag == 1)
//	// {
//	// 	if (DWT_GetTimeline_ms() - start_time <= 1000)
//	// 	{
//	// 		trans_freq++;
//	// 	}
//	// 	else
//	// 	{
//	// 		flag = 0;
//	// 		trans_freq = 0;
//	// 	}
//	// }

//	static uint8_t div = 1; // 在函数整体执行频率（500hz）的基础上分频，使不同can报文适配相应的不同频率
//	uint32_t send_mail_box;
//	BaseType_t xHigherPriorityTaskWoken = pdFALSE; // 调度标志
//	// 500hz 发送can报文
//	if (HAL_CAN_AddTxMessage(&SMALL_YAW_AND_PITCH_TransCAN, &small_yaw_and_pitch_send_buffer.tx_header, small_yaw_and_pitch_send_buffer.data, &send_mail_box) != HAL_OK)
//	{
//		xQueueSendFromISR(SMALL_YAW_AND_PITCH_RESEND_QUEUE, &small_yaw_and_pitch_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//	}
//	if (HAL_CAN_AddTxMessage(&FRIC_M3508_TransCAN, &fric_send_buffer.tx_header, fric_send_buffer.data, &send_mail_box) != HAL_OK)
//	{
//		xQueueSendFromISR(FRIC_M3508_RESEND_QUEUE, &fric_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//	}
//	if (HAL_CAN_AddTxMessage(&DIAL_TransCAN, &dial_send_buffer.tx_header, dial_send_buffer.data, &send_mail_box) != HAL_OK)
//	{
//		xQueueSendFromISR(DIAL_RESEND_QUEUE, &dial_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//	}
//	if (HAL_CAN_AddTxMessage(&BIG_YAW_DM6006_TransCAN, &big_yaw_send_buffer.tx_header, big_yaw_send_buffer.data, &send_mail_box) != HAL_OK)
//	{
//		xQueueSendFromISR(BIG_YAW_DM6006_RESEND_QUEUE, &big_yaw_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//	}
//	// 166hz 发送can报文
//	if (div % CAN_TX_TIM_DIV3 == 0)
//	{
//		if (HAL_CAN_AddTxMessage(&RC_TO_CHASSIS_SECOND_CAN, &rc_to_chassis_second_send_buffer.tx_header, rc_to_chassis_second_send_buffer.data, &send_mail_box) != HAL_OK)
//		{
//			xQueueSendFromISR(RC_TO_CHASSIS_SECOND_RESEND_QUEUE, &rc_to_chassis_second_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//		}
//		if (HAL_CAN_AddTxMessage(&RC_TO_CHASSIS_FIRST_CAN, &rc_to_chassis_first_send_buffer.tx_header, rc_to_chassis_first_send_buffer.data, &send_mail_box) != HAL_OK)
//		{
//			xQueueSendFromISR(RC_TO_CHASSIS_FIRST_RESEND_QUEUE, &rc_to_chassis_first_send_buffer, &xHigherPriorityTaskWoken); // 如果发送失败送入队列等待重新发送
//		}
//	}

//	div == 120 ? div = 1 : div++; // div等于2,3,4,5的最小公倍数时重置

//	if (xHigherPriorityTaskWoken == pdTRUE)
//	{
//		portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // 触发任务切换
//	}
//}
///*********************************************定时检测需要重新发送的CAN消息的中断回调函数***********************************************************/

///**
// * @description: tim3定时器计数溢出中断回调函数，用于检测CAN1和CAN2有无第一次发送失败的消息，如有尝试重发。每10ms执行一次
// * @return {*}
// */
// void CAN_Resend_Timer_IRQHandler()
//{
//	CanTxMsgTypeDef resend_msg;
//	uint32_t send_mail_box;
//	BaseType_t xHigherPriorityTaskWoken = pdFALSE; // 调度标志

//	// 尝试发送队列中的消息
//	while ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0 && uxQueueMessagesWaitingFromISR(CAN1_resend_queue) > 0) || (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0 && uxQueueMessagesWaitingFromISR(CAN2_resend_queue) > 0))
//	{
//		if ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0 && uxQueueMessagesWaitingFromISR(CAN1_resend_queue) > 0))
//		{
//			xQueueReceiveFromISR(CAN1_resend_queue, &resend_msg, &xHigherPriorityTaskWoken);
//			HAL_CAN_AddTxMessage(&hcan1, &resend_msg.tx_header, resend_msg.data, &send_mail_box);
//		}

//		if ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0 && uxQueueMessagesWaitingFromISR(CAN2_resend_queue) > 0))
//		{
//			xQueueReceiveFromISR(CAN2_resend_queue, &resend_msg, &xHigherPriorityTaskWoken);
//			HAL_CAN_AddTxMessage(&hcan2, &resend_msg.tx_header, resend_msg.data, &send_mail_box);
//		}
//	}

//	if (xHigherPriorityTaskWoken == pdTRUE)
//	{
//		portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // 触发任务切换
//	}
//}

///*********************************************DM使能和失能函数***********************************************************/
// void enable_DM(uint8_t id, DM_CTRL_MODE ctrl_mode)
//{
//	uint8_t TX_Data[8];
//	uint32_t send_mail_box;
//	CAN_TxHeaderTypeDef Tx_Msg;

//	if (ctrl_mode == MIT)
//		Tx_Msg.StdId = 0x000 + id;
//	else if (ctrl_mode == VEL_POS)
//		Tx_Msg.StdId = 0x100 + id;
//	else if (ctrl_mode == VEL)
//		Tx_Msg.StdId = 0x200 + id;
//	Tx_Msg.IDE = CAN_ID_STD;
//	Tx_Msg.RTR = CAN_RTR_DATA;
//	Tx_Msg.DLC = 8;

//	TX_Data[0] = 0xff;
//	TX_Data[1] = 0xff;
//	TX_Data[2] = 0xff;
//	TX_Data[3] = 0xff;
//	TX_Data[4] = 0xff;
//	TX_Data[5] = 0xff;
//	TX_Data[6] = 0xff;
//	TX_Data[7] = 0xfc;

//	HAL_CAN_AddTxMessage(&hcan2, &Tx_Msg, TX_Data, &send_mail_box);
//}

// void disable_DM(uint8_t id, DM_CTRL_MODE ctrl_mode)
//{
//	uint8_t TX_Data[8];
//	uint32_t send_mail_box;
//	CAN_TxHeaderTypeDef Tx_Msg;

//	if (ctrl_mode == MIT)
//		Tx_Msg.StdId = 0x000 + id;
//	else if (ctrl_mode == VEL_POS)
//		Tx_Msg.StdId = 0x100 + id;
//	else if (ctrl_mode == VEL)
//		Tx_Msg.StdId = 0x200 + id;

//	Tx_Msg.IDE = CAN_ID_STD;
//	Tx_Msg.RTR = CAN_RTR_DATA;
//	Tx_Msg.DLC = 8;

//	TX_Data[0] = 0xff;
//	TX_Data[1] = 0xff;
//	TX_Data[2] = 0xff;
//	TX_Data[3] = 0xff;
//	TX_Data[4] = 0xff;
//	TX_Data[5] = 0xff;
//	TX_Data[6] = 0xff;
//	TX_Data[7] = 0xfd;

//	HAL_CAN_AddTxMessage(&hcan2, &Tx_Msg, TX_Data, &send_mail_box);
//}
