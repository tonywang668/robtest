#ifndef SHOOT_TASK_2_H
#define SHOOT_TASK_2_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"

void shoot_task_2(void const *pvParameters);
extern fp32* rub_speed_point_get(void);
extern uint16_t* rub_on_off_point_get(void);
extern fp32* trigger_frequence_point_get(void);
extern uint16_t* trigger_bullet_num_point_get(void);

#define MOTOR_ECD_TO_ANGLE    0.000021305288720633905968306772076277f
#define MOTOR_RPM_TO_SPEED    0.00290888208665721596153948461415f

#define RUB_MOTOR_OFF 0
#define RUB_MOTOR_ON 1
typedef struct
{
	const motor_measure_t *motor_measure;   				//电机反馈数据指针
  fp32 speed_set;																	//设定电机转速
	fp32 speed;																			//电机速度
	int16_t give_current;														//控制电流
}motor_3508_shoot_t;

typedef struct
{
		const motor_measure_t *motor_measure;
		fp32 angle_set;
		fp32 angle;
		fp32 speed_set;
		fp32 speed;
		int16_t turns_count;                            //记圈数用于算角度
		int16_t give_current;														//控制电流
		int16_t last_ecd;
}trigger_motor_t;

typedef struct
{
		motor_3508_shoot_t rub_motor[2];
		trigger_motor_t trigger_motor;
		pid_type_def motor_rub_pid[2];
		pid_type_def trigger_speed_pid;
		pid_type_def trigger_angle_pid;
		fp32 rub_motor_speed;
		uint16_t RUB_ON_OFF;
		uint32_t last_shoot_time;
		uint32_t last_set_time;
		uint32_t last_back_time;
		fp32 trigger_frequence;
		uint16_t back_flag;
		uint16_t bullet_num;
		fp32 trigger_error;
}shoot_control_t;
#endif
