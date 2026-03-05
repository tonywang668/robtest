#ifndef TOTAL_CONTROL
#define TOTAL_CONTROL

#include "remote_control.h"
#include "struct_typedef.h"

#define CHASSIS_VX_RC_SEN 0.004f
#define GIMBAL_YAW_RC_SEN  0.00001f
#define GIMBAL_PITCH_RC_SEN  0.000003f

#define OffSet 0
#define Single 1
#define Continue 2

//RC控制任务函数
extern void total_control(void const *pvParameters);
//NUC射击控制函数
/*
mode: Offset 停止射击； Continue 连续射击； Single 单次射击n颗子弹
bullet_num：子弹数目(用于Single模式)
frequence： 射击频率  单位：发/秒
*/
extern uint16_t NUC_trigger_control_set(uint16_t mode, uint16_t bullet_num, fp32 frequence);
//控制指针中间存储
extern fp32** get_control_point_p_chassis(void);
extern fp32** get_control_point_p_gimbal(void);

typedef struct
{
		fp32 gimbal_vx_set;
		fp32 gimbal_vy_set;
		fp32 chassis_wz_set;
}chassis_total_control;

typedef struct
{
		fp32 yaw_change;
		fp32 pitch_change;
		fp32 yaw_set;
		fp32 pitch_set;
}gimbal_total_control;

typedef struct
{
		fp32 rub_speed_set;
		uint16_t rub_on_off_set;
		fp32 trigger_frequence_set;
		uint16_t bullet_num_set;
}shoot_total_control;

typedef struct
{
		fp32 *gimbal_vx_set;
		fp32 *gimbal_vy_set;
		fp32 *chassis_wz_set;
		fp32 *gimbal_yaw_change;
		fp32 *gimbal_pitch_change;
		fp32 *gimbal_yaw_absoulute_set;
		fp32 *gimbal_pitch_absoulute_set;
		uint16_t *chassis_move_mode;
		fp32 *rub_speed_set;
		uint16_t *rub_on_off_set;
		fp32 *trigger_frequence_set;
		uint16_t *bullet_num_set;
}control_set_point;

typedef struct
{
		const RC_ctrl_t *chassis_RC;      //遥控器指针
		chassis_total_control chassis_control_set;
		gimbal_total_control gimbal_control_set;
		shoot_total_control shoot_control_set;
		control_set_point set_point_save;
		uint16_t chassis_move_mode;
		fp32* chassis_control_point[5];
		fp32* gimbal_control_point[5];
		uint16_t NUC_trigger_flag[2];
		uint8_t auto_status;
}robot_total_control;


#endif
