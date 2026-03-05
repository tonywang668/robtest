#ifndef CHASSIS_TASK_2_H
#define CHASSIS_TASK_2_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"

//m3508转化成底盘速度(m/s)的比例.
#define M3508_MOTOR_RPM_TO_VECTOR 0.000415809748903494517209f
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR
//底盘模式:底盘跟随和小陀螺
#define CHASSIS_FOLLOW_YAW 0
#define CHASSIS_ROTATE 1

void Chassis_task(void const *pvParameters);
//fp32* get_gimbal_vx_set_p(void);
//fp32* get_gimbal_vy_set_p(void);
//fp32* get_chassis_wz_set_p(void);
extern uint16_t* get_fight_mode(void);
void control_point_transit_chassis(void);

typedef struct
{
	const motor_measure_t *chassis_motor_measure;   //电机反馈数据指针
  fp32 speed_set;																	//设定电机转速
	fp32 speed;																			//电机速度
	int16_t give_current;														//控制电流
}motor_3508_t;

typedef struct
{
	motor_3508_t cahssis_motor[4];		//底盘电机数组
	pid_type_def motor_3508_pid[4];   //电机PID结构体数组
	pid_type_def chassis_follow_pid;
	
	fp32 yaw_relative_angle;          //云台与底盘轴夹角  -pi ~ pi
	fp32 vx;                          //底盘速度 前进方向 前为正，单位 m/s
  fp32 vy;                          //底盘速度 左右方向 左为正  单位 m/s
  fp32 wz;                          //底盘旋转角速度，逆时针为正 单位 rad/s
  fp32 vx_set;                      //底盘设定速度 前进方向 前为正，单位 m/s
  fp32 vy_set;                      //底盘设定速度 左右方向 左为正，单位 m/s
  fp32 wz_set;                      //底盘设定旋转角速度，逆时针为正 单位 rad/s
	fp32 vx_last_set;									//用于滤波
	fp32 vy_last_set;
	fp32 wz_last_set;
	fp32 gimbal_vx_set;               //以云台指向为x轴
	fp32 gimbal_vy_set;
	uint16_t chassis_move_mode;
	uint16_t rotate_flag;
	uint32_t raotae_last_flag_time;
}Chassis_move_t;

#endif
