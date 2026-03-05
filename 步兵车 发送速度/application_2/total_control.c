#include "total_control.h"
#include "chassis_task_2.h"
#include "gimbal_task_2.h"
#include "shoot_task_2.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "detect_task.h"
#include "usb_task.h"
#include "bsp_servo_pwm.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;
extern Gimbal_control_t Gimbal_control;

void chassis_set_transit(fp32 vx, fp32 vy, uint16_t mode);
void gimbal_change_transit(fp32 yaw_change, fp32 pitch_change);
void gimbal_set_transit(fp32 yaw_set, fp32 pitch_set);
void rub_transit(fp32 rub, uint16_t trigger);
void trigger_transit(uint16_t num, fp32 frequence);
void NUC_trigger_num(uint16_t bullet_num);
void NUC_trigger_fre(fp32 frequence);
void total_control_init(void);
void control_data_get(void);
void chassis_control_set(void);
void gimbal_change_control_set(void);
void rc_shoot_control_set(void);
void auto_shoot_on_off(void);
int16_t CHASSIS_FLLOW_FLAG;

//总变量
robot_total_control control_head;
extern NUC_terminal_control_set_t NUC_terminal_control_set;
//控制中使用的标志位
int16_t TRIGGER_FREQUENCE_FLAG;
int16_t TRIGGER_FREQUENCE_CASE;
int16_t CHASSIS_MODE_FLAG;
int16_t SINGLE_SHOOT_FLAG;
int16_t RUB_FLAG;
//rc三档射击频率
fp32 FREQUENCE[3] = {1.5f, 3.0f, 4.9f};

fp32 pitch_c = 0.025;
fp32 yaw_c = 0.009;
fp32 pitch_xi_c = 0.34;
fp32 pitch_set;

//总循环
void total_control(void const *pvParameters)
{
		vTaskDelay(2000);
		total_control_init();
		__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_2, 2540);
		while(toe_is_error(DBUS_TOE) || control_head.chassis_RC->rc.s[0] != 3 || control_head.chassis_RC->rc.s[1] != 3)
		{
				vTaskDelay(2);
		}
		control_head.shoot_control_set.rub_on_off_set = 1;
		while(1)
		{
				control_data_get();
				//chassis_control_set();
				auto_shoot_on_off();
				rub_transit(control_head.shoot_control_set.rub_speed_set, control_head.shoot_control_set.rub_on_off_set);
				if(control_head.auto_status == 0)
				{
					control_head.chassis_move_mode = 0;	
					rc_shoot_control_set();
					gimbal_change_control_set();
					chassis_control_set();
					NUC_terminal_control_set.absolute_yaw_set = Gimbal_control.gimbal_yaw_motor.absolute_angle_set;
//						if(CHASSIS_FLLOW_FLAG == 0)
//						{
//							control_head.chassis_move_mode = 0;
//							CHASSIS_FLLOW_FLAG = 1;
//						}
				}
				if(control_head.auto_status == 1)
				{
						if(NUC_terminal_control_set.absolute_pitch_set < -0.35)
						{
							pitch_set =  NUC_terminal_control_set.absolute_pitch_set + pitch_c - pitch_xi_c*(NUC_terminal_control_set.absolute_pitch_set + 0.35);
						}
						else
						{
							pitch_set = NUC_terminal_control_set.absolute_pitch_set + 0.023;
						}
						gimbal_set_transit(NUC_terminal_control_set.absolute_yaw_set + yaw_c, pitch_set);
						rc_shoot_control_set();
						//NUC_trigger_control_set(NUC_terminal_control_set.shoot_state, NUC_terminal_control_set.bullets_num, NUC_terminal_control_set.frequency);
						control_head.chassis_move_mode = 1;
						chassis_set_transit(0.0f, 0.0f, control_head.chassis_move_mode);
						CHASSIS_FLLOW_FLAG = 0;
				}
				vTaskDelay(2);
		}
}

void auto_shoot_on_off(void)
{
		if(control_head.chassis_RC->rc.s[0] == 3) CHASSIS_MODE_FLAG = 0;
		if(control_head.chassis_RC->rc.s[0] == 2) CHASSIS_MODE_FLAG--; if(CHASSIS_MODE_FLAG < -1) CHASSIS_MODE_FLAG = -2;
		if(CHASSIS_MODE_FLAG == -1) control_head.auto_status++; if(control_head.auto_status == 2) control_head.auto_status = 0;
		if(control_head.chassis_RC->rc.s[0] == 3) CHASSIS_MODE_FLAG = 0;
}

//用户控制量输入
void chassis_control_set(void)
{
		//小陀螺和底盘跟随切换
		if(control_head.chassis_RC->rc.s[0] == 3) CHASSIS_MODE_FLAG = 0;
		if(control_head.chassis_RC->rc.s[0] == 1) CHASSIS_MODE_FLAG++; if(CHASSIS_MODE_FLAG > 1) CHASSIS_MODE_FLAG = 2;
		if(CHASSIS_MODE_FLAG == 1) control_head.chassis_move_mode++; if(control_head.chassis_move_mode == 2) control_head.chassis_move_mode = 0;
		if(control_head.chassis_RC->rc.s[0] == 3) CHASSIS_MODE_FLAG = 0;
		
		chassis_set_transit(control_head.chassis_control_set.gimbal_vx_set, control_head.chassis_control_set.gimbal_vy_set,control_head.chassis_move_mode);
}

void gimbal_change_control_set(void)
{
		gimbal_change_transit(control_head.gimbal_control_set.yaw_change, control_head.gimbal_control_set.pitch_change);
}

void rc_shoot_control_set(void)
{
		//单发n颗子弹
		if(control_head.chassis_RC->rc.s[1] == 3) SINGLE_SHOOT_FLAG = 0;
		if(control_head.chassis_RC->rc.s[1] == 1) SINGLE_SHOOT_FLAG++; if(SINGLE_SHOOT_FLAG > 1) SINGLE_SHOOT_FLAG = 2;
		if(SINGLE_SHOOT_FLAG == 1) trigger_transit(3, 14.0f);
		if(control_head.chassis_RC->rc.s[1] == 3) SINGLE_SHOOT_FLAG = 0;
		//连发与关闭
		if(control_head.chassis_RC->rc.s[1] == 2) trigger_transit(1, control_head.shoot_control_set.trigger_frequence_set);
		if(control_head.chassis_RC->rc.s[1] == 3) trigger_transit(0, control_head.shoot_control_set.trigger_frequence_set);
		
		//滚轮调节射击频率
		if(control_head.chassis_RC->rc.ch[4] == 0) TRIGGER_FREQUENCE_FLAG = RUB_FLAG = 0;
		if(control_head.chassis_RC->rc.ch[4] > 250) TRIGGER_FREQUENCE_FLAG++;
		else if(control_head.chassis_RC->rc.ch[4] < -250) TRIGGER_FREQUENCE_FLAG--;
		if(TRIGGER_FREQUENCE_FLAG == 1) TRIGGER_FREQUENCE_CASE--;
		if(TRIGGER_FREQUENCE_FLAG == -1) TRIGGER_FREQUENCE_CASE++;
		if(TRIGGER_FREQUENCE_CASE < 0) TRIGGER_FREQUENCE_CASE = 0;if(TRIGGER_FREQUENCE_CASE > 1) TRIGGER_FREQUENCE_CASE = 1;
		if(control_head.chassis_RC->rc.ch[4] == 0) TRIGGER_FREQUENCE_FLAG = RUB_FLAG = 0;
		//下拨滚轮两秒开，关摩擦轮
		if(TRIGGER_FREQUENCE_FLAG > 800 && RUB_FLAG == 0)
		{
				control_head.shoot_control_set.rub_on_off_set++;
				TRIGGER_FREQUENCE_CASE = 1;RUB_FLAG = 1;
				if(control_head.shoot_control_set.rub_on_off_set > 1) control_head.shoot_control_set.rub_on_off_set = 0;
				rub_transit(control_head.shoot_control_set.rub_speed_set, control_head.shoot_control_set.rub_on_off_set);
		}
		switch(TRIGGER_FREQUENCE_CASE)
		{
			//case 0:control_head.shoot_control_set.trigger_frequence_set = FREQUENCE[0]; break;
			//case 1:control_head.shoot_control_set.trigger_frequence_set = FREQUENCE[1]; break;
			case 1:__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_2, 620); break;
			case 0:__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_2, 2540); break;
			//case 1:__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 550); break;
			//case 0:__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 2400); break;
			
			
			//case 2:control_head.shoot_control_set.trigger_frequence_set = FREQUENCE[2]; break;
		}
}
//控制量发送到终端
void chassis_set_transit(fp32 vx, fp32 vy,uint16_t mode)
{
		*control_head.set_point_save.gimbal_vx_set = vx;
		*control_head.set_point_save.gimbal_vy_set = vy;
	  *control_head.set_point_save.chassis_move_mode = mode;
}
void gimbal_change_transit(fp32 yaw_change, fp32 pitch_change)
{
		//左右旋转90
//		if(toe_is_error(DBUS_TOE) || control_head.chassis_RC->rc.ch[4] == 0) CHANGE_90_lr = 0;
//		if(control_head.chassis_RC->rc.ch[4] > 200) CHANGE_90_lr++;
//		else if(control_head.chassis_RC->rc.ch[4] < -200) CHANGE_90_lr--;
//		if(CHANGE_90_lr > 1) CHANGE_90_lr = 2; if(CHANGE_90_lr < -1) CHANGE_90_lr = -2;
//		if(CHANGE_90_lr == 1) *control_head.set_point_save.gimbal_yaw_absoulute_set += 1.5708f;
//		if(CHANGE_90_lr == -1) *control_head.set_point_save.gimbal_yaw_absoulute_set -= 1.5708f;
//		if(toe_is_error(DBUS_TOE) || control_head.chassis_RC->rc.ch[4] == 0) CHANGE_90_lr = 0;
		
		*control_head.set_point_save.gimbal_yaw_change = yaw_change;
		*control_head.set_point_save.gimbal_pitch_change = pitch_change;
}

void gimbal_set_transit(fp32 yaw_set, fp32 pitch_set)
{
		*control_head.set_point_save.gimbal_yaw_absoulute_set = yaw_set;
		*control_head.set_point_save.gimbal_pitch_absoulute_set = pitch_set;
}

void rub_transit(fp32 rub_speed, uint16_t on_off)
{
		*control_head.set_point_save.rub_speed_set = rub_speed;
		*control_head.set_point_save.rub_on_off_set = on_off;
}

void trigger_transit(uint16_t num, fp32 frequence)
{
		*control_head.set_point_save.bullet_num_set = num;
		*control_head.set_point_save.trigger_frequence_set = (1000.0f / frequence);
}

//初始化赋值，获取指针
void total_control_init(void)
{
		uint16_t i;
		control_head.chassis_RC = get_remote_control_point();//遥控指针
		control_point_transit_chassis();
		control_point_transit_gimbal();
		//底盘云台操作控制指针
	  for(i=0; ; )
		{
			control_head.set_point_save.gimbal_vx_set = control_head.chassis_control_point[i++];
			control_head.set_point_save.gimbal_vy_set = control_head.chassis_control_point[i++];
			control_head.set_point_save.chassis_wz_set = control_head.chassis_control_point[i++];
			break;
		}
		for(i=0; ; )
		{
			control_head.set_point_save.gimbal_yaw_change = control_head.gimbal_control_point[i++];
			control_head.set_point_save.gimbal_pitch_change = control_head.gimbal_control_point[i++];
			control_head.set_point_save.gimbal_yaw_absoulute_set = control_head.gimbal_control_point[i++];
			control_head.set_point_save.gimbal_pitch_absoulute_set = control_head.gimbal_control_point[i++];
			break;
		}
			control_head.set_point_save.chassis_move_mode = get_fight_mode();
			control_head.set_point_save.rub_speed_set = rub_speed_point_get();
			control_head.set_point_save.rub_on_off_set = rub_on_off_point_get();
			control_head.set_point_save.trigger_frequence_set = trigger_frequence_point_get();
			control_head.set_point_save.bullet_num_set = trigger_bullet_num_point_get();
		
		//控制量初始化
		control_head.chassis_control_set.gimbal_vx_set = 0.0f;
		control_head.chassis_control_set.gimbal_vy_set = 0.0f;
		control_head.chassis_control_set.chassis_wz_set = 0.0f;
		control_head.gimbal_control_set.yaw_change = 0.0f;
		control_head.gimbal_control_set.pitch_change = 0.0f;
		control_head.chassis_move_mode = CHASSIS_FOLLOW_YAW;
		RUB_FLAG = TRIGGER_FREQUENCE_FLAG = CHASSIS_MODE_FLAG = SINGLE_SHOOT_FLAG = 0;
		TRIGGER_FREQUENCE_CASE = 0;
		control_head.shoot_control_set.rub_speed_set = 1.8f;
		control_head.shoot_control_set.rub_on_off_set = RUB_MOTOR_ON;
		control_head.shoot_control_set.bullet_num_set = 0;
		control_head.shoot_control_set.trigger_frequence_set = 5.0f;
		control_head.NUC_trigger_flag[0] = 0;
		control_head.NUC_trigger_flag[1] = 0;
		control_head.auto_status = 0;
}
//遥控数据读取
void control_data_get(void)
{
		control_head.chassis_control_set.gimbal_vx_set = CHASSIS_VX_RC_SEN* control_head.chassis_RC->rc.ch[1];
		control_head.chassis_control_set.gimbal_vy_set = -CHASSIS_VX_RC_SEN*control_head.chassis_RC->rc.ch[0];
	  control_head.gimbal_control_set.yaw_change = -GIMBAL_YAW_RC_SEN* control_head.chassis_RC->rc.ch[2];
		control_head.gimbal_control_set.pitch_change = -GIMBAL_PITCH_RC_SEN*control_head. chassis_RC->rc.ch[3];
}
//电脑射击控制
uint16_t NUC_trigger_control_set(uint16_t mode, uint16_t bullet_num, fp32 frequence)
{
		control_head.NUC_trigger_flag[1] = 0;
		NUC_trigger_fre(frequence);
		if(mode == OffSet)
		{
				NUC_trigger_num(0);
				control_head.NUC_trigger_flag[0] = 0;
				control_head.NUC_trigger_flag[1] = 1;
		}
		if(mode == Continue && control_head.NUC_trigger_flag[0] == 0)
		{
				NUC_trigger_num(1);
				control_head.NUC_trigger_flag[1] = 1;
		}
		if(mode == Single && control_head.NUC_trigger_flag[0] == 0)
		{
				NUC_trigger_num(bullet_num);
				control_head.NUC_trigger_flag[0] = 1;
				control_head.NUC_trigger_flag[1] = 1;
		}
		if((mode == Single || mode == Continue) && *control_head.set_point_save.bullet_num_set == 0) control_head.NUC_trigger_flag[0] = 0;
		return control_head.NUC_trigger_flag[1];
}

void NUC_trigger_num(uint16_t bullet_num)
{
		*control_head.set_point_save.bullet_num_set = bullet_num;
}

void NUC_trigger_fre(fp32 frequence)
{
		*control_head.set_point_save.trigger_frequence_set = (1000.0f / frequence);
}

fp32** get_control_point_p_chassis(void)
{
	return control_head.chassis_control_point;
}

fp32** get_control_point_p_gimbal(void)
{
	return control_head.gimbal_control_point;
}
