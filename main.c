
/*
 * STM32F446 based data Receiver
 * File : main.c
 * Author: MD. Faridul Islam
 * faridmdislam@gmail.com
 * Add device drivers from 
 * https://github.com/STMicroelectronics/cmsis-device-f4
 * Or use STM32CubeMX for automatic file loading
 */



#include "stm32f446xx.h"
#include "datahandler.h"
#include "config.h"
#include "comm.h"

static uint64_t allowed_addr[70] ={
	0x0000000000000001,
	0x0000000000000020,
};

uint32_t loop_cnt = 0;

int main(void){
	
	COMM_Init(38400);
	DataHandler_Init();
	
	DataHandler_Send_Allowed_Addresses(allowed_addr, 0, 70);
	
	while(1){
		
		
		loop_cnt++;
		if(loop_cnt > 16000000){
			loop_cnt = 0;
			DataHandler_Send_Allowed_Addresses(allowed_addr, 0, 70);
		}
/*
		if(COMM_New_Packet_Available()){
		  for(uint8_t i=0; i<DataHandler_Total_Devices_Get(); i++){
				COMM_Tx_Number_Hex_SP(DataHandler_Src_Address_Get(i));
			  COMM_Tx_Number_Hex_SP(DataHandler_Dest_Address_Get(i));
			  COMM_Tx_Number_SP((int32_t)DataHandler_UpTime_Get(i));
			  COMM_Tx_Number_SP(DataHandler_Temperature_Get(i));
				COMM_Tx_Number_SP(DataHandler_VCap_Get(i));
				COMM_Tx_Number_SP(DataHandler_Charge_Sts_Get(i));
				COMM_Tx_Number_SP(DataHandler_Interval_Get(i));
				COMM_Tx_NL();
		  }
		}
*/
	}
}

