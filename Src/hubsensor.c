/*
 * hubsensor.c
 *
 *  Created on: 18.09.2022
 *      Author: gaswerke
 */


#include "hubsensor.h"
#include "stm32f1xx_hal.h"
#include <string.h> //for memcopy function
#include "main.h"
#define BYTES7
//#define BYTES8

//Hub sends blocks of 8 bytes, one complete message must be within 16 bytes.
uint8_t HubMessage[16];
//char buffer[64];
//extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;

uint8_t torque_offset = 145;
uint16_t torque_max = 1024;
uint16_t torque_cumulated = 0;
uint16_t torque_recent;


//#ifdef BYTES8
static uint8_t UART3_RxBuff[32];
void Hubsensor_Init (Hubsensor_t* HS_data){
    if (HAL_UART_Receive_DMA(&huart3, (uint8_t *)UART3_RxBuff,16) != HAL_OK)
     {
 	   Error_Handler();
     }
}

void Hubsensor_Service (Hubsensor_t* HS_data){
	// still don't know if there is any temperature information in the Byte stream :-(
	uint8_t i;
	uint8_t checksum=0;
	i=0;
	while (i<8&& UART3_RxBuff[i]!=0xFF){ //assuming 0xFF is the EndOfMessage Byte and the first byte has no information in the upper 3 bits.
		i++;
	}
	if(UART3_RxBuff[i+8]==0xFF)HS_data->HS_Protocol=8;
	else if(UART3_RxBuff[i+7]==0xFF)HS_data->HS_Protocol=7;
	else HS_data->HS_Protocol=0;

	switch (HS_data->HS_Protocol){
	case 8:
		memcpy(HubMessage,UART3_RxBuff+i,8);
		//HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&HubMessage, 8);
		checksum=0;
		for (i = 0; i < 7; i++) {checksum+=HubMessage[i];}
		//printf_("%d\n",DMA1_Channel6->CNDTR);
		//printf_("%d , %d,\n ",checksum,HubMessage[7] );
		if (checksum==HubMessage[7]){
			HS_data->HS_UARTFail = 0;
			HS_data->HS_Temperature = HubMessage[1]-30; //Byte 2: 0~210 represents -30 C~180 C, for example: 30 0 C
			HS_data->HS_Pedalposition = HubMessage[3]&127;
			HS_data->HS_Pedals_turning = HubMessage[3]>>7;
			//filter torque value
			torque_recent =(((HubMessage[4]>>6)<<8)+HubMessage[2])-torque_offset;
			torque_cumulated-=torque_cumulated>>4;
			if(torque_recent>0&&torque_recent<torque_max-torque_offset){ //only cumulate torque, if value is in plausible range
				torque_cumulated+=torque_recent;
				}
			else{
				if(torque_cumulated>0)torque_cumulated--;
				}
			HS_data->HS_Torque = torque_cumulated>>4;
			HS_data->HS_Wheel_turning = (HubMessage[4]>>5)&1;
			int temp= ((HubMessage[4]&31)<<8)+HubMessage[5];
			if(temp&&temp<4501){ //safety reason, filter non plausible values, avoid division by zero
				HS_data->HS_Wheeltime = temp;

			}
//			HubMessage[1]=HS_data->HS_Fake_Temperature;
//			i=0;
//			checksum=0;
//			for (i = 0; i < 7; i++) {checksum+=HubMessage[i];}
//			HubMessage[7]=checksum;
//			HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&HubMessage, 8);
		}
		else {
			//printf_("F\n");
			HS_data->HS_UARTFail = 1;


		}
		break;



	case 7:
		memcpy(HubMessage,UART3_RxBuff+i,7);
		//HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&HubMessage, 8);
		checksum=0;
		for (i = 0; i < 6; i++) {checksum+=HubMessage[i];}
		//printf_("%d\n",DMA1_Channel6->CNDTR);
		//printf_("%d , %d,\n ",checksum,HubMessage[7] );
		if (checksum==HubMessage[6]){
			HS_data->HS_UARTFail = 0;
			HS_data->HS_Pedalposition = HubMessage[3]&127;
			HS_data->HS_Pedals_turning = HubMessage[3]>>7;
			//filter torque value
			torque_cumulated-=torque_cumulated>>6;
			if(torque_offset<((HubMessage[1]&0x03)<<8)+HubMessage[2]&&(((HubMessage[1]&0x03)<<8)+HubMessage[2])<torque_max){ //only cumulate torque, if value is in plausible range
				torque_cumulated+=((HubMessage[1]<<8)+HubMessage[2])-torque_offset;
				}
			else{
				if(torque_cumulated>0)torque_cumulated--;
				}
			HS_data->HS_Torque = torque_cumulated>>6;
			HS_data->HS_Wheel_turning = HubMessage[4]>>7;
			int temp= ((HubMessage[4]&31)<<8)+HubMessage[5];
			if(temp&&temp<4501){ //safety reason, filter non plausible values, avoid division by zero
				HS_data->HS_Wheeltime = temp;

			}
			HS_data->HS_Temperature=(HubMessage[1]>>2)+71; //71 is not correct for cold conditions but not more information in the 7Byte protocol.
//			if(HS_data->HS_Fake_Temperature>71){
//				HubMessage[1]=((HS_data->HS_Fake_Temperature)-71)|(HubMessage[1]&0x03);
//			}
//			i=0;
//			checksum=0;
//			for (i = 0; i < 6; i++) {checksum+=HubMessage[i];}
//			HubMessage[6]=checksum;
//			HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&HubMessage, 7);

		}
		else {
			//printf_("F\n");
			HS_data->HS_UARTFail = 2;
	//	       CLEAR_BIT(DMA1_Channel6->CCR, DMA_CCR_EN);
	//		   DMA1_Channel6->CNDTR=14;
	//		   SET_BIT(DMA1_Channel6->CCR, DMA_CCR_EN);

		}
		break;
		default: HS_data->HS_UARTFail = 3;
	}
}
//#endif
