#include "dart_offset.h"
#include "string.h"
#include "usart.h"

Dart_Offset_t Dart_Offset[4] = {0};

void Send_Voice_Data(const uint8_t cmd)
{
	HAL_UART_Transmit_IT(&huart1, &cmd, 1);   
}