#include "chassis_task_2.h"
#include "gimbal_task_2.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "detect_task.h"
#include "total_control.h"
#include "main.h"
#include "chassis_power_control.h"

//滤波计算(filter: 滤波系数，tar：目标设置值， cur：当前值)
#define first_order_filter(filter,tar,cur)		(filter * tar + (1-filter) * cur )
#define NO_JUDGE_TOTAL_CURRENT_LIMIT    64000.0f    //16000 * 4, 
#define BUFFER_TOTAL_CURRENT_LIMIT      16000.0f
#define POWER_TOTAL_CURRENT_LIMIT       20000.0f

//函数申明
static void Chassis_init(Chassis_move_t *Chassis_move_init);
static void Chassis_feedback_update(Chassis_move_t *Chassis_move_update);
static void chassis_control_set_get(Chassis_move_t *Chassis_move_control);
static void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4]);
static void Chassis_control_loop(Chassis_move_t *Chassis_move_control_loop);
//总变量
Chassis_move_t Chassis_move;

void Chassis_task(void const *pvParameters)
{
    //等待陀螺仪
    vTaskDelay(1401);
    //底盘初始化
    Chassis_init(&Chassis_move);
    while (1)
    {		
				//获取底盘控制指令
        chassis_control_set_get(&Chassis_move);
				//获取底盘速度状态
        Chassis_feedback_update(&Chassis_move);
				//计算PID，发送控制电流
        Chassis_control_loop(&Chassis_move);
				//发送控制电流
				if(toe_is_error(DBUS_TOE)) CAN_cmd_chassis(0, 0, 0, 0);
				else CAN_cmd_chassis(Chassis_move.cahssis_motor[0].give_current, Chassis_move.cahssis_motor[1].give_current,
															Chassis_move.cahssis_motor[2].give_current, Chassis_move.cahssis_motor[3].give_current);
        //系统延时
        vTaskDelay(2);
    }
}

static void Chassis_init(Chassis_move_t *Chassis_move_init)
{
		if (Chassis_move_init == NULL)
			{
					return;
			}
		
		uint8_t i;
		const static fp32 motor_speed_pid[3] = {15000.0f, 50.0f, 0.0f};
		const static fp32 chassis_follow_pid[3] = {5.0f, 0.0f, 0.3f};
		//获取电机数据指针，PID初始化
		for (i = 0; i < 4; i++)
		{
				Chassis_move_init->cahssis_motor[i].chassis_motor_measure = get_chassis_motor_measure_point(i);
				PID_init(&Chassis_move_init->motor_3508_pid[i], PID_POSITION, motor_speed_pid, 16000.0f, 2000.0f);
		}
		
		PID_init(&Chassis_move_init->chassis_follow_pid, PID_POSITION, chassis_follow_pid, 4.0f,0.1f);
		//控制量初始化为0
		Chassis_move_init->vx_set = Chassis_move_init->vx_last_set = Chassis_move_init->gimbal_vx_set = 0.0f;
		Chassis_move_init->vy_set = Chassis_move_init->vy_last_set = Chassis_move_init->gimbal_vy_set = 0.0f;
		Chassis_move_init->wz_set = Chassis_move_init->wz_last_set = Chassis_move_init->wz_set = 0.0f;
		Chassis_move_init->chassis_move_mode = CHASSIS_FOLLOW_YAW;
		Chassis_move_init->rotate_flag = 0;
		Chassis_move_init->raotae_last_flag_time = HAL_GetTick();
		
		Chassis_feedback_update(Chassis_move_init);
}

static void Chassis_feedback_update(Chassis_move_t *Chassis_move_update)
{
    if (Chassis_move_update == NULL)
    {
        return;
    }

    uint8_t i = 0;
    for (i = 0; i < 4; i++)
    {
        //update motor speed, accel is differential of speed PID
        //更新电机速度，加速度是速度的PID微分
        Chassis_move_update->cahssis_motor[i].speed = CHASSIS_MOTOR_RPM_TO_VECTOR_SEN * Chassis_move_update->cahssis_motor[i].chassis_motor_measure->speed_rpm;
    }

    //更新底盘纵向速度 x， 平移速度y，旋转速度wz，坐标系为右手系
    Chassis_move_update->vx = (-Chassis_move_update->cahssis_motor[0].speed + Chassis_move_update->cahssis_motor[1].speed \
												+ Chassis_move_update->cahssis_motor[2].speed - Chassis_move_update->cahssis_motor[3].speed) * 0.25f;
    Chassis_move_update->vy = (-Chassis_move_update->cahssis_motor[0].speed - Chassis_move_update->cahssis_motor[1].speed \
												+ Chassis_move_update->cahssis_motor[2].speed + Chassis_move_update->cahssis_motor[3].speed) * 0.25f;
    Chassis_move_update->wz = (-Chassis_move_update->cahssis_motor[0].speed - Chassis_move_update->cahssis_motor[1].speed \
												- Chassis_move_update->cahssis_motor[2].speed - Chassis_move_update->cahssis_motor[3].speed) * 1.25f;
		//获取yaw_x轴与chassis_x轴的夹角
		Chassis_move_update->yaw_relative_angle = yaw_relative_angle_ecd();
		Chassis_move_update->yaw_relative_angle -= 0.0452f*Chassis_move_update->wz;
}

static void chassis_control_set_get(Chassis_move_t *Chassis_move_control)
{	
		Chassis_move_control->vx_set = arm_cos_f32(Chassis_move_control->yaw_relative_angle) * Chassis_move_control->gimbal_vx_set\
									- arm_sin_f32(Chassis_move_control->yaw_relative_angle) * Chassis_move_control->gimbal_vy_set;
		Chassis_move_control->vy_set = arm_sin_f32(Chassis_move_control->yaw_relative_angle) * Chassis_move_control->gimbal_vx_set\
									+ arm_cos_f32(Chassis_move_control->yaw_relative_angle) * Chassis_move_control->gimbal_vy_set;
		//底盘跟随云台模式
	if(Chassis_move_control->chassis_move_mode == CHASSIS_FOLLOW_YAW)
		{
		  Chassis_move_control->wz_set = -PID_calc(&Chassis_move_control->chassis_follow_pid, Chassis_move_control->yaw_relative_angle, 0.0f);
				Chassis_move_control->rotate_flag = 0;
		}
		//变速小陀螺模式
		if(Chassis_move_control->chassis_move_mode == CHASSIS_ROTATE)
		{
				if(HAL_GetTick() - Chassis_move_control->raotae_last_flag_time>500 && (Chassis_move_control->rotate_flag==0||Chassis_move_control->rotate_flag==2)) 
				{
					Chassis_move_control->raotae_last_flag_time = HAL_GetTick();
					Chassis_move_control->rotate_flag++;
				}
				if(HAL_GetTick() - Chassis_move_control->raotae_last_flag_time>500 && (Chassis_move_control->rotate_flag==1||Chassis_move_control->rotate_flag==3)) 
				{
					Chassis_move_control->raotae_last_flag_time = HAL_GetTick();
					Chassis_move_control->rotate_flag++;
					if(Chassis_move_control->rotate_flag == 4) Chassis_move_control->rotate_flag = 0;
				}
			  switch(Chassis_move_control->rotate_flag)
				{
					case 0:Chassis_move_control->wz_set = 0.0; break;
					case 1:Chassis_move_control->wz_set = 0.0; break;
					case 2:Chassis_move_control->wz_set = 0.0; break;
					case 3:Chassis_move_control->wz_set = 0.0; break;
				}
		}
		//急刹处理
		if(Chassis_move_control->gimbal_vx_set==0 && Chassis_move_control->gimbal_vy_set==0 && (fabs(Chassis_move_control->vx) > 1.5f || fabs(Chassis_move_control->vy) > 1.5f))
		{		
				Chassis_move_control->vx_last_set = Chassis_move_control->vx_set = first_order_filter(0.002f ,Chassis_move_control->vx_set, Chassis_move_control->vx_last_set);
				Chassis_move_control->vy_last_set = Chassis_move_control->vy_set = first_order_filter(0.002f ,Chassis_move_control->vy_set, Chassis_move_control->vy_last_set);
		}
		else
		{
		//滤波输入
		Chassis_move_control->vx_last_set = Chassis_move_control->vx_set = first_order_filter(0.03f, Chassis_move_control->vx_set, Chassis_move_control->vx_last_set);
		Chassis_move_control->vy_last_set = Chassis_move_control->vy_set = first_order_filter(0.03f, Chassis_move_control->vy_set, Chassis_move_control->vy_last_set);
		}
		if(Chassis_move_control->gimbal_vx_set==0 && Chassis_move_control->gimbal_vy_set==0 && (fabs(Chassis_move_control->vx) < 1.5f || fabs(Chassis_move_control->vy) < 1.5f))
		{
				Chassis_move_control->vx_last_set = Chassis_move_control->vx_set = 0.0f;
				Chassis_move_control->vy_last_set = Chassis_move_control->vy_set = 0.0f;
		}
}
//底盘速度分解到轮子
static void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4])
{
    wheel_speed[0] = -vx_set - vy_set - 0.38f * wz_set;
    wheel_speed[1] =  vx_set - vy_set - 0.38f * wz_set;
    wheel_speed[2] =  vx_set + vy_set - 0.40f * wz_set;
    wheel_speed[3] = -vx_set + vy_set - 0.40f * wz_set;
}

static void Chassis_control_loop(Chassis_move_t *Chassis_move_control_loop)
{
    fp32 wheel_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    uint8_t i = 0;

    //底盘速度分解到轮子上
    chassis_vector_to_mecanum_wheel_speed(Chassis_move_control_loop->vx_set,
                                          Chassis_move_control_loop->vy_set, Chassis_move_control_loop->wz_set, wheel_speed);

		for (i = 0; i < 4; i++)
    {
        Chassis_move_control_loop->cahssis_motor[i].speed_set = (wheel_speed[i]);
    }
    //计算pid
    for (i = 0; i < 4; i++)
    {
        PID_calc(&Chassis_move_control_loop->motor_3508_pid[i], Chassis_move_control_loop->cahssis_motor[i].speed, Chassis_move_control_loop->cahssis_motor[i].speed_set);
    }
	
	//chassis_power_control(Chassis_move_control_loop);
	
	fp32 total_current_limit = 0.0f;
	fp32 total_current = 0.0f;
	//total_current_limit = BUFFER_TOTAL_CURRENT_LIMIT + POWER_TOTAL_CURRENT_LIMIT;
	total_current_limit = 30000.0f;
	total_current = 0.0f;
    //calculate the original motor current set
    //计算原本电机电流设定
    for(uint8_t i = 0; i < 4; i++)
    {	
		if(fabs(Chassis_move_control_loop->motor_3508_pid[i].out) <9000)
		{
			total_current += fabs(Chassis_move_control_loop->motor_3508_pid[i].out);
		}
		else total_current += 9000;
    }
    

    if(total_current > total_current_limit)
    {
        fp32 current_scale = total_current_limit / total_current;
        Chassis_move_control_loop->motor_3508_pid[0].out*=current_scale;
        Chassis_move_control_loop->motor_3508_pid[1].out*=current_scale;
        Chassis_move_control_loop->motor_3508_pid[2].out*=current_scale;
        Chassis_move_control_loop->motor_3508_pid[3].out*=current_scale;
	}
	
    //赋值电流值
    for (i = 0; i < 4; i++)
    {
        Chassis_move_control_loop->cahssis_motor[i].give_current = (int16_t)(Chassis_move_control_loop->motor_3508_pid[i].out);
    }
}

//控制量指针传递
uint16_t* get_fight_mode(void)
{
	return &Chassis_move.chassis_move_mode;
}

void control_point_transit_chassis(void)
{
	fp32 **point;
	uint16_t i;
	
	point = get_control_point_p_chassis();
	for(i=0; ; )
	{
		*(point+(i++)) = &Chassis_move.gimbal_vx_set;
		*(point+(i++)) = &Chassis_move.gimbal_vy_set;
		*(point+(i++)) = &Chassis_move.wz_set;
		break;
	}
}
