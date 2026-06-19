#ifndef DART_OFFSET_H
#define DART_OFFSET_H
#include "struct_typedef.h"

//定义结构体类型
typedef struct
{
	float yaw_offset;
	float pitch_offset;
	uint8_t is_controlled; // 1=有控镖, 0=无控镖
	uint8_t dart_id;	// 飞镖ID

} Dart_Offset_t;

void Send_Voice_Data(const uint8_t cmd);

extern Dart_Offset_t Dart_Offset[4];

#endif  