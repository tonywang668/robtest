#ifndef CHASSIS_GIMBAL_2_H
#define CHASSIS_GIMBAL_2_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "user_lib.h"

//电机编码值转化成角度值
#define MOTOR_ECD_TO_RAD 0.000766990394f    //   2*PI  /8192
//转速转变成角速度
#define	MOTOR_RPM_TO_GYRO 0.10472  //  rad/s

#define YAW_MIDDLE_ecd    2520
#define PITCH_MIDDLE_ecd  910
#define PITCH_MIN_ecd     210
#define PITCH_MAX_exd			1780

#define PITCH_ABSOLUTE_calculate 1

fp32 yaw_relative_angle_ecd(void);
void Gimbal_task(void const *pvParameters);
void control_point_transit_gimbal(void);

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;
    fp32 get;
    fp32 err;

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;
} gimbal_PID_t_2;


typedef struct
{
		const motor_measure_t *gimbal_motor_measure;   		//电机反馈数据指针
		fp32 absolute_angle;															//姿态角
		fp32 absolute_angle_set;													
		fp32 relative_angle;															//编码值角
	  fp32 relative_angle_set;													
		fp32 motor_gyro;         													//姿态角速度
	  fp32 motor_gyro_set;         											
		int16_t give_current;															//控制电流
		gimbal_PID_t_2 gimbal_motor_absolute_angle_pid;
    gimbal_PID_t_2 gimbal_motor_relative_angle_pid;
}motor_6020_t;

typedef struct
{
	const fp32 *gimbal_INS_angle_point;
  const fp32 *gimbal_INS_gyro_point;
	motor_6020_t gimbal_yaw_motor;				//底盘电机数组
	motor_6020_t gimbal_pitch_motor;	
	pid_type_def motor_yaw_speed_pid;     //电机速度PID
	pid_type_def motor_pitch_speed_pid;   
	
	fp32 yaw_change;                         //yaw轴转动 	 单位 rad
  fp32 pitch_change;                       //pitch轴转动 单位 rad
}Gimbal_control_t;

#endif
