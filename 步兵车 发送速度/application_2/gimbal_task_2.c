#include "gimbal_task_2.h"

#include "cmsis_os.h"
#include "arm_math.h"
#include "INS_task.h"
#include "detect_task.h"
#include "total_control.h"

//gimbal_x轴与chassis_x轴夹角计算（-pi ~ pi）
#define Relative_angle_cal(ecd,middle)  					 	    \
				{                           			         	\
					  ecd -= middle;                          		\
						if(ecd > 4096)   			                \
								ecd = MOTOR_ECD_TO_RAD*(ecd-8192); 	\
						else if(ecd < -4096)						\
								ecd = MOTOR_ECD_TO_RAD*(ecd+8192);	\
						else										\
							  ecd = MOTOR_ECD_TO_RAD*ecd ;			\
				}

//yaw循环限幅
#define Rad_angle_constrain(angle)				  				    \
				{													\
						if(angle > 3.12f) angle -= 6.24f; 			\
						else if(angle < -3.12f) angle += 6.24f;     \
				}
//pitch限幅
#define Pitch_max_min_constrain(pitch)								\
				{   												\
						if(pitch < -0.647f) pitch = -0.647f;		\
					  else if(pitch > 0.5069f) pitch = 0.5069f;     \
				}

#define handle_jump_change(cur, tar)  						 		\
{																	\
		if(tar - cur > 3.1f) cur += 6.2f; 							\
		else if(tar - cur < -3.1f)  cur-=6.2f; 						\
}
//函数申明
static void Gimbal_init(Gimbal_control_t *Gimbal_control_init);
static void Gimbal_control_set_get(Gimbal_control_t *Gimbal_set_get);
static void Gimbal_feedback_update(Gimbal_control_t *feedback_update);
static void Gimbal_control_loop(Gimbal_control_t *control_loop);
static void Gimbal_PID_init_2(gimbal_PID_t_2 *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd);
static fp32 Gimbal_PID_calc_2(gimbal_PID_t_2 *pid, fp32 get, fp32 set, fp32 error_delta);
//总变量
Gimbal_control_t Gimbal_control;

void Gimbal_task(void const *pvParameters)
{
		vTaskDelay(1401);
	
	Gimbal_init(&Gimbal_control);
	
	while (1)
    {
				Gimbal_control_set_get(&Gimbal_control);
        Gimbal_feedback_update(&Gimbal_control);             //云台数据反馈
        Gimbal_control_loop(&Gimbal_control);                //云台控制PID计算
			//发送控制电流
				if(toe_is_error(DBUS_TOE))
						CAN_cmd_gimbal(0, 0, 0, 0);
				else
							CAN_cmd_gimbal(Gimbal_control.gimbal_yaw_motor.give_current, Gimbal_control.gimbal_pitch_motor.give_current, 0, 0);
//							CAN_cmd_gimbal(0, 0, 0, 0);
					vTaskDelay(2);
		}
}	

static void Gimbal_init(Gimbal_control_t *Gimbal_control_init)
{
		if (Gimbal_control_init == NULL)
			{
					return;
			}
			
		const static fp32 yaw_speed_pid[3] = {8000.0f, 0.0f, 120000.0f};
		const static fp32 pitch_speed_pid[3] = {10000.0f, 2.0f, 200000.0f};
		//获取电机数据指针
		Gimbal_control_init->gimbal_yaw_motor.gimbal_motor_measure = get_yaw_gimbal_motor_measure_point();
		Gimbal_control_init->gimbal_pitch_motor.gimbal_motor_measure = get_pitch_gimbal_motor_measure_point();
		//获取姿态角，角速度指针
		Gimbal_control_init->gimbal_INS_angle_point = get_INS_angle_point();
		Gimbal_control_init->gimbal_INS_gyro_point = get_gyro_data_point();
		//初始化yaw电机pid
		Gimbal_PID_init_2(&Gimbal_control_init->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, 10.0f, 0.0f, 50.0f, 0.0f, 1.0f);
		Gimbal_PID_init_2(&Gimbal_control_init->gimbal_yaw_motor.gimbal_motor_relative_angle_pid, 10.0f, 0.0f, 8.0f,  0.0f, 0.0f);
		PID_init(&Gimbal_control_init->motor_yaw_speed_pid, PID_POSITION, yaw_speed_pid, 30000.0f, 5000.0f);
		//初始化pitch电机pid
		Gimbal_PID_init_2(&Gimbal_control_init->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, 10.0f, 0.0f, 20.0f, 0.0f, 0.5f);
		Gimbal_PID_init_2(&Gimbal_control_init->gimbal_pitch_motor.gimbal_motor_relative_angle_pid, 10.0f, 0.0f, 15.0f,  0.0f, 0.0f);
		PID_init(&Gimbal_control_init->motor_pitch_speed_pid, PID_POSITION, pitch_speed_pid, 30000.0f, 10000.0f);
		
		Gimbal_control_init->gimbal_yaw_motor.absolute_angle_set = 0.0f;
		Gimbal_control_init->gimbal_pitch_motor.absolute_angle_set = 0.0f;
		Gimbal_control_init->yaw_change = 0.0f;	
		Gimbal_control_init->pitch_change = 0.0f;
}

//控制量更新
static void Gimbal_control_set_get(Gimbal_control_t *Gimbal_set_get)
{
		Gimbal_set_get->gimbal_yaw_motor.absolute_angle_set += Gimbal_set_get->yaw_change;
		Rad_angle_constrain(Gimbal_set_get->gimbal_yaw_motor.absolute_angle_set);

#if PITCH_ABSOLUTE_calculate
		Gimbal_set_get->gimbal_pitch_motor.absolute_angle_set += Gimbal_set_get->pitch_change;
		Pitch_max_min_constrain(Gimbal_set_get->gimbal_pitch_motor.absolute_angle_set);
#else
	  Gimbal_set_get->gimbal_pitch_motor.relative_angle_set += Gimbal_set_get->pitch_change;
		Pitch_max_min_constrain(Gimbal_set_get->gimbal_pitch_motor.relative_angle_set);
#endif
}

//云台数据更新
static void Gimbal_feedback_update(Gimbal_control_t *feedback_update)
{
    if (feedback_update == NULL)
    {
        return;
    }
		//绝对角度（陀螺仪角）
		feedback_update->gimbal_yaw_motor.absolute_angle = *(feedback_update->gimbal_INS_angle_point + INS_YAW_ADDRESS_OFFSET);
		feedback_update->gimbal_pitch_motor.absolute_angle = *(feedback_update->gimbal_INS_angle_point + INS_PITCH_ADDRESS_OFFSET);
		//相对角度（编码器角）
		feedback_update->gimbal_pitch_motor.relative_angle =feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd;
		Relative_angle_cal(Gimbal_control.gimbal_pitch_motor.relative_angle, PITCH_MIDDLE_ecd);
		feedback_update->gimbal_pitch_motor.relative_angle = -feedback_update->gimbal_pitch_motor.relative_angle;//pitch取反
		feedback_update->gimbal_yaw_motor.relative_angle = feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd;
		Relative_angle_cal(Gimbal_control.gimbal_yaw_motor.relative_angle, YAW_MIDDLE_ecd);
		//角速度
		feedback_update->gimbal_yaw_motor.motor_gyro =  arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INS_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET))
                                                        - arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INS_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));
}

static void Gimbal_control_loop(Gimbal_control_t *control_loop)
{
		//yaw串级pid
		handle_jump_change(control_loop->gimbal_yaw_motor.absolute_angle,control_loop->gimbal_yaw_motor.absolute_angle_set);
		control_loop->gimbal_yaw_motor.motor_gyro_set = Gimbal_PID_calc_2(&control_loop->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, 						\
								control_loop->gimbal_yaw_motor.absolute_angle, control_loop->gimbal_yaw_motor.absolute_angle_set, control_loop->gimbal_yaw_motor.motor_gyro);
    control_loop->gimbal_yaw_motor.give_current = PID_calc(&control_loop->motor_yaw_speed_pid, control_loop->gimbal_yaw_motor.motor_gyro, control_loop->gimbal_yaw_motor.motor_gyro_set);
		//pitch串级pid
#if PITCH_ABSOLUTE_calculate
		handle_jump_change(control_loop->gimbal_pitch_motor.absolute_angle,control_loop->gimbal_pitch_motor.absolute_angle_set);
		control_loop->gimbal_pitch_motor.motor_gyro_set = Gimbal_PID_calc_2(&control_loop->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, 						\
								control_loop->gimbal_pitch_motor.absolute_angle, control_loop->gimbal_pitch_motor.absolute_angle_set, control_loop->gimbal_pitch_motor.motor_gyro);
		control_loop->gimbal_pitch_motor.give_current = -PID_calc(&control_loop->motor_pitch_speed_pid, control_loop->gimbal_pitch_motor.motor_gyro, control_loop->gimbal_pitch_motor.motor_gyro_set);
#else
		control_loop->gimbal_pitch_motor.motor_gyro_set = Gimbal_PID_calc_2(&control_loop->gimbal_pitch_motor.gimbal_motor_relative_angle_pid, 						\
								control_loop->gimbal_pitch_motor.relative_angle, control_loop->gimbal_pitch_motor.relative_angle_set, control_loop->gimbal_pitch_motor.motor_gyro);
		control_loop->gimbal_pitch_motor.give_current = -PID_calc(&control_loop->motor_pitch_speed_pid, control_loop->gimbal_pitch_motor.motor_gyro, control_loop->gimbal_pitch_motor.motor_gyro_set);
#endif	
}

static void Gimbal_PID_init_2(gimbal_PID_t_2 *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->err = 0.0f;
    pid->get = 0.0f;

    pid->max_iout = max_iout;
    pid->max_out = maxout;
}

static fp32 Gimbal_PID_calc_2(gimbal_PID_t_2 *pid, fp32 get, fp32 set, fp32 error_delta)
{
    fp32 err;
    if (pid == NULL)
    {
        return 0.0f;
    }
    pid->get = get;
    pid->set = set;

    err = set - get;
    pid->err = rad_format(err);
    pid->Pout = pid->kp * pid->err;
    pid->Iout += pid->ki * pid->err;
    pid->Dout = pid->kd * error_delta;
    abs_limit(&pid->Iout, pid->max_iout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    abs_limit(&pid->out, pid->max_out);
    return pid->out;
}
//向底盘提供云台yaw轴与底盘x轴夹角
fp32 yaw_relative_angle_ecd(void)
{
	Gimbal_control.gimbal_yaw_motor.relative_angle = Gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
	Relative_angle_cal(Gimbal_control.gimbal_yaw_motor.relative_angle, YAW_MIDDLE_ecd);
	return Gimbal_control.gimbal_yaw_motor.relative_angle;
}

//发送控制量地址
void control_point_transit_gimbal(void)
{
	fp32 **point;
	uint16_t i;
	
	point = get_control_point_p_gimbal();
	for(i=0; ; )
	{
		*(point+(i++)) = &Gimbal_control.yaw_change;
		*(point+(i++)) = &Gimbal_control.pitch_change;
		*(point+(i++)) = &Gimbal_control.gimbal_yaw_motor.absolute_angle_set;
		*(point+(i++)) = &Gimbal_control.gimbal_pitch_motor.absolute_angle_set;
		break;
	}
}
