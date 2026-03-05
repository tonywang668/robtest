#include "shoot_task_2.h"
#include "cmsis_os.h"
#include "chassis_task_2.h"
#include "detect_task.h"
#include "main.h"
#include "arm_math.h"

#define pi 3.14159265358979f

void shoot_task_init_2(shoot_control_t* shoot_init);
void shoot_control_feedback_2(shoot_control_t* shoot_feedback);
void shoot_control_loop_2(shoot_control_t* shoot_loop);

#define handle_jump_change(cur, tar)  		 \
{																					 \
		if(tar - cur > pi) cur += pi*2; 		 \
		else if(tar - cur < -pi)  cur-=pi*2; \
}

#define Rad_angle_constrain(angle)				  				\
				{																	  				\
						if(angle > pi) angle -= pi*2; 			\
						else if(angle < -pi) angle += pi*2; \
				}

shoot_control_t shoot_control_2;

void shoot_task_2(void const *pvParameters)
{
		vTaskDelay(1200);
		shoot_task_init_2(&shoot_control_2);
		while(1)
		{
				shoot_control_feedback_2(&shoot_control_2);
				shoot_control_loop_2(&shoot_control_2);
				CAN_cmd_shoot(shoot_control_2.rub_motor[0].give_current, shoot_control_2.rub_motor[1].give_current);
				if(toe_is_error(DBUS_TOE)) CAN_cmd_trigger(0);
				else CAN_cmd_trigger(shoot_control_2.trigger_motor.give_current);
				
				vTaskDelay(2);
		}
}

void shoot_task_init_2(shoot_control_t* shoot_init)
{
		const static fp32 motor_rub_pid[3] = {16000.0f, 10.0f, 1000.0f};
		const static fp32 trigger_speed_pid[3] = {3000.0f, 10.0f, 5000.0f};
		const static fp32 trigger_angle_pid[3] = {40.0f, 0.0f, 20.0f};
		PID_init(&shoot_init->motor_rub_pid[0], PID_POSITION,  motor_rub_pid, 16000.0f, 2000.0f);
		PID_init(&shoot_init->motor_rub_pid[1], PID_POSITION,  motor_rub_pid, 16000.0f, 2000.0f);
		PID_init(&shoot_init->trigger_speed_pid, PID_POSITION,  trigger_speed_pid, 10000.0f, 600.0f);
		PID_init(&shoot_init->trigger_angle_pid, PID_POSITION,  trigger_angle_pid, 18.0f, 0.0f);
		
		shoot_init->rub_motor[0].motor_measure =  get_shoot_rub_1_motor_measure_point();
		shoot_init->rub_motor[1].motor_measure =  get_shoot_rub_2_motor_measure_point();
		shoot_init->trigger_motor.motor_measure = get_trigger_motor_measure_point();
		shoot_init->trigger_motor.turns_count = 0;
		shoot_init->trigger_motor.angle_set = 0.0f;
		
		shoot_init->RUB_ON_OFF = RUB_MOTOR_ON;
		shoot_init->last_back_time = shoot_init->last_set_time = shoot_init->last_shoot_time = HAL_GetTick();
		//shoot_init->trigger_frequence = 333.3f;
		shoot_init->back_flag = 0;
		shoot_init->bullet_num = 0;
}

void shoot_control_feedback_2(shoot_control_t* shoot_feedback)
{
		//拨弹轮角度，速度
	if (shoot_feedback->trigger_motor.motor_measure->ecd - shoot_feedback->trigger_motor.last_ecd > 4096)
    {
        shoot_feedback->trigger_motor.turns_count--;
    }
    else if (shoot_feedback->trigger_motor.motor_measure->ecd - shoot_feedback->trigger_motor.last_ecd < -4096)
    {
        shoot_feedback->trigger_motor.turns_count++;
    }

    if (shoot_feedback->trigger_motor.turns_count == 18)
    {
        shoot_feedback->trigger_motor.turns_count = -18;
    }
    else if (shoot_feedback->trigger_motor.turns_count == -19)
    {
        shoot_feedback->trigger_motor.turns_count = 17;
    }
		shoot_feedback->trigger_motor.last_ecd = shoot_feedback->trigger_motor.motor_measure->ecd;
		shoot_feedback->trigger_motor.angle = (shoot_feedback->trigger_motor.turns_count * 8192.0f + shoot_feedback->trigger_motor.motor_measure->ecd) * MOTOR_ECD_TO_ANGLE;
		shoot_feedback->trigger_motor.speed = MOTOR_RPM_TO_SPEED * shoot_feedback->trigger_motor.motor_measure->speed_rpm;
		//摩擦轮速度
		shoot_feedback->rub_motor[0].speed = M3508_MOTOR_RPM_TO_VECTOR * shoot_feedback->rub_motor[0].motor_measure->speed_rpm;
		shoot_feedback->rub_motor[1].speed = M3508_MOTOR_RPM_TO_VECTOR * shoot_feedback->rub_motor[1].motor_measure->speed_rpm;
		//用户控制量处理成对电机的控制，自行防堵转回转(不影响用户命令执行
		if(HAL_GetTick() - shoot_feedback->last_set_time > 80.0f)
		{
				//差值跳变
				shoot_feedback->trigger_error = shoot_feedback->trigger_motor.angle_set - shoot_feedback->trigger_motor.angle;
				if(shoot_feedback->trigger_error > pi) shoot_feedback->trigger_error -= pi*2;
				if(shoot_feedback->trigger_error < -pi) shoot_feedback->trigger_error += pi*2;
				//防止反转卡死，强行正转
				if(HAL_GetTick() - shoot_feedback->last_back_time > 1000 && shoot_feedback->back_flag == 1) shoot_feedback->trigger_error = 0.0f;
				
				if(fabs(shoot_feedback->trigger_error) < 0.15f)												//一层判断堵转
				{
						if(HAL_GetTick() - shoot_feedback->last_shoot_time > shoot_feedback->trigger_frequence && shoot_feedback->bullet_num > 0) //二层控制射击子弹数，频率
						{
								shoot_feedback->last_set_time = shoot_feedback->last_shoot_time = HAL_GetTick();
								shoot_feedback->trigger_motor.angle_set -= pi/7;
								shoot_feedback->bullet_num--;
								shoot_feedback->back_flag = 0;
						}
						else;
				}
				//堵转，反转处理
				else if(shoot_feedback->back_flag == 0)
				{
					shoot_feedback->last_set_time = HAL_GetTick();
					shoot_feedback->trigger_motor.angle_set = shoot_feedback->trigger_motor.angle + 0.4543f;
					shoot_feedback->bullet_num++;
					shoot_feedback->back_flag = 1;
					shoot_feedback->last_back_time = HAL_GetTick();
				}
		}		
}

void shoot_control_loop_2(shoot_control_t* shoot_loop)
{
		//两个摩擦轮速度设定
		shoot_loop->rub_motor[0].speed_set = - shoot_loop->rub_motor_speed;
		shoot_loop->rub_motor[1].speed_set =  shoot_loop->rub_motor_speed;
		//遥控断线摩擦轮关
		if(toe_is_error(DBUS_TOE)) shoot_loop->rub_motor[0].speed_set = shoot_loop->rub_motor[1].speed_set = 0.0f;
		//滚轮下拨量秒控制摩擦轮，开关
		if(shoot_loop->RUB_ON_OFF == RUB_MOTOR_OFF) shoot_loop->rub_motor[0].speed_set = shoot_loop->rub_motor[1].speed_set = 0.0f;
		//摩擦轮PID计算
		shoot_loop->rub_motor[0].give_current = (int16_t)PID_calc(&shoot_loop->motor_rub_pid[0], shoot_loop->rub_motor[0].speed, shoot_loop->rub_motor[0].speed_set);
		shoot_loop->rub_motor[1].give_current = (int16_t)PID_calc(&shoot_loop->motor_rub_pid[1], shoot_loop->rub_motor[1].speed, shoot_loop->rub_motor[1].speed_set);
		//拨弹轮
		Rad_angle_constrain(shoot_loop->trigger_motor.angle_set);//限幅
		handle_jump_change(shoot_loop->trigger_motor.angle, shoot_loop->trigger_motor.angle_set);//跳变
		//拨弹轮PID计算
	    shoot_loop->trigger_motor.speed_set = PID_calc(&shoot_loop->trigger_angle_pid, shoot_loop->trigger_motor.angle, shoot_loop->trigger_motor.angle_set);
		shoot_loop->trigger_motor.give_current = (int16_t)PID_calc(&shoot_loop->trigger_speed_pid, shoot_loop->trigger_motor.speed, shoot_loop->trigger_motor.speed_set);
}

fp32* rub_speed_point_get(void)
{
		return &shoot_control_2.rub_motor_speed;
}

uint16_t* rub_on_off_point_get(void)
{
		return &shoot_control_2.RUB_ON_OFF;
}

fp32* trigger_frequence_point_get(void)
{
		return &shoot_control_2.trigger_frequence;
}

uint16_t* trigger_bullet_num_point_get(void)
{
		return &shoot_control_2.bullet_num;
}
