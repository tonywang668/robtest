#include "usb_task.h"

#include "cmsis_os.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <stdarg.h>
#include "string.h"
#include <stdbool.h>
#include "chassis_task.h"
#include "main.h"

#include "total_control.h"
#include "gimbal_task_2.h"
#include "chassis_task_2.h"
#include "shoot_task_2.h"
typedef struct
{
	uint8_t header;
	outgoing_msg_t msg; //payload 
	uint8_t crc8;
} __attribute__((packed)) USB_tx_packet_t; // USB transmit packet

typedef struct
{
	uint8_t header;
	outgoing_msg_t_my msg; //payload 
	uint8_t crc8;
} __attribute__((packed)) USB_tx_packet_t_my; // USB transmit packet

void usb_get_transmit_value_my(void);


USB_control_t USB_control; //USB communication struct
USB_control_t_my USB_control_my; //USB communication struct
NUC_terminal_control_set_t NUC_terminal_control_set;

extern robot_total_control control_head;
extern Gimbal_control_t Gimbal_control;
extern shoot_control_t shoot_control_2;
extern chassis_move_t chassis_move;
extern Chassis_move_t Chassis_move;

fp32 middle_yaw;
unsigned char send_array[14]={0};

void floatToByteArray(float floatNum,unsigned char* byteArry)
{
    char* pchar=(char*)&floatNum;    //用char类型指针指向当前浮点数
    for(int i=0;i<sizeof(float);i++)
    {
        *byteArry=*pchar;						 //float长度为四位
        pchar++;										 //用char数组依次保存每一位
        byteArry++;
    }
}

void usb_task(void const * argument)
{
	MX_USB_DEVICE_Init();
	USB_tx_packet_t_my packet;
	packet.header = 0x55;
		
	while(1)
	{
		usb_connection_judge();
		usb_get_transmit_value_my();
		packet.msg = USB_control_my.speed_data;
		packet.crc8 = crc8(&USB_control_my.speed_data, sizeof(outgoing_msg_t_my));		
		send_array[0]=packet.header;
		floatToByteArray(packet.msg.vx,&send_array[1]);
		floatToByteArray(packet.msg.vy,&send_array[5]);
		floatToByteArray(packet.msg.vz,&send_array[9]);
		CDC_Transmit_FS((void *)&send_array, sizeof(send_array));
		
		send_array[13]=packet.crc8;
		osDelay(2);
	}
	
}

void usb_get_transmit_value(void)
{
	//TODO: set actual_value accroding to gimbal and shoot status
	USB_control.gimbal_feedback_data.gimbol_yaw = Gimbal_control.gimbal_yaw_motor.absolute_angle * 1000000;
	USB_control.gimbal_feedback_data.gimbol_pitch = Gimbal_control.gimbal_pitch_motor.absolute_angle * 1000000;
	USB_control.gimbal_feedback_data.gimbol_camera_angle = yaw_relative_angle_ecd() * 1000000;
	USB_control.gimbal_feedback_data.shoot_status.state = 0;
	USB_control.gimbal_feedback_data.shoot_status.bullets_count = shoot_control_2.bullet_num;
	USB_control.gimbal_feedback_data.shoot_status.frequency = (1000/shoot_control_2.trigger_frequence) * 1000000;
	USB_control.gimbal_feedback_data.auto_status = control_head.auto_status;
}

void usb_get_transmit_value_my(void)
{
	//TODO: set actual_value accroding to gimbal and shoot status
	USB_control_my.speed_data.vx = Chassis_move.vx;
	USB_control_my.speed_data.vy = Chassis_move.vy;
	USB_control_my.speed_data.vz = Chassis_move.wz;
}

uint8_t crc8(const void *vptr, int len)
{
	const uint8_t *data = (const uint8_t *)vptr;
	unsigned crc = 0;
	int i, j;
	for (j = len; j; j--, data++) 
	{
		crc ^= (*data << 8);
		for (i = 8; i; i--) 
		{
			if (crc & 0x8000)
				crc ^= (0x1070 << 3);
			crc <<= 1;
		}
	}
	return (uint8_t)(crc >> 8);
}

// returval: whether received a complete packet, 0 = fail, 1 = succeed
bool usb_receive_byte(uint8_t data_byte)
{
	uint8_t *msg_ptr = (uint8_t*)((void *)&(USB_control.gimbal_control_data));
	USB_control.receive_header = 0;
	USB_control.receive_payload= 0;
	USB_control.checksum_mismatch = 0;
	USB_control.checksum_matches = 0;
	if(USB_control.msg_len == -1)
	{
		if(MSG_HEADER == data_byte)
		{
			// received frame header
			USB_control.receive_header = 1;
			// start to receive payload
			USB_control.msg_len = 0; 
			return false;
		}
		else
		{
			// frame header not received, skipping
				return false;
		}
	}
	else					if(USB_control.msg_len < sizeof(incoming_msg_t))
								{
									// receiving payload
									USB_control.receive_payload= 1;
									msg_ptr[USB_control.msg_len++] = data_byte;
									return false;
								}
								else
																		{
																			// received crc8 checksum
																			uint8_t actual_crc8 = crc8(&USB_control.gimbal_control_data, sizeof(incoming_msg_t));
																			if (actual_crc8 == data_byte)
																			{
																				// checksum matches
																				USB_control.checksum_matches = 1;
																				// prepare for next frame
																				USB_control.msg_len = -1;
																				return true;
																			}
																			else
																			{
																				USB_control.checksum_mismatch = 1;
																				// checksum mismatch
																				for (size_t i = 0; i < sizeof(incoming_msg_t); i++)
																				{
																					if (msg_ptr[i] == MSG_HEADER)
																					{
																						USB_control.msg_len = sizeof(incoming_msg_t) - (i + 1);
																						memmove(msg_ptr, msg_ptr + (i + 1), USB_control.msg_len);
																						msg_ptr[USB_control.msg_len++] = data_byte;
																						return false;
																					}
																				}
																				if (data_byte == MSG_HEADER)
																				{
																					USB_control.msg_len = 0;
																					return false;
																				}
																				else
																				{
																					USB_control.msg_len = -1;
																					return false;
																			}
																			
																		}
																	}
}

void usb_connection_judge(void)
{
	if(USB_control.usb_watch_dog > 0)
		USB_control.usb_watch_dog--;
	
	if(USB_control.usb_watch_dog == 0)
		USB_control.USB_received = 0;
	else if(USB_control.usb_watch_dog > 0)
		USB_control.USB_received = 1;
}


void usb_instruction_handler(void)
{
	middle_yaw = USB_control.gimbal_control_data.gimbol_yaw / 1000000.0;
	if(middle_yaw > 1.5) middle_yaw = 1.5;
	if(middle_yaw < -1.5) middle_yaw = -1.5;
	NUC_terminal_control_set.absolute_yaw_set = middle_yaw + Gimbal_control.gimbal_yaw_motor.absolute_angle - yaw_relative_angle_ecd();
	NUC_terminal_control_set.absolute_pitch_set = USB_control.gimbal_control_data.gimbol_pitch / 1000000.0;
	NUC_terminal_control_set.frequency = USB_control.gimbal_control_data.shoot_status.frequency / 1000000.0;
	NUC_terminal_control_set.shoot_state = USB_control.gimbal_control_data.shoot_status.state;
	NUC_terminal_control_set.bullets_num = USB_control.gimbal_control_data.shoot_status.bullets_count;
}

