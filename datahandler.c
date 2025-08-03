

#include "stm32f446xx.h"
#include "datahandler.h"
#include "config.h"
#include "comm.h"


typedef struct datahandler_t{
	uint64_t SrcAddress;
	uint64_t DestAddress;
	uint32_t UpTime;
	int16_t  Temperature;
	int16_t  VCap;
	int16_t  ChargeSts;
	uint16_t Interval;
	uint16_t Reserved0;
	uint16_t Reserved1;
}datahandler_t;

typedef struct datahandler_cmd_t{
	uint8_t Buf[20];
}datahandler_cmd_t;

typedef struct datahandler_ack_t{
	volatile uint8_t Buf[20];
	volatile uint8_t BufIndex;
}datahandler_ack_t;

datahandler_t     DataHandler[NUMBER_OF_NODES_TO_CONNECT];
datahandler_t     DataHandlerTempData;
datahandler_cmd_t DataHandlerCmd;
datahandler_ack_t DataHandlerAck;

void DataHandler_Struct_Init(void){
	for(uint8_t i=0; i<NUMBER_OF_NODES_TO_CONNECT; i++){
		DataHandler[i].SrcAddress = 0;
		DataHandler[i].DestAddress = 0;
		DataHandler[i].UpTime = 0;
		DataHandler[i].Temperature = 0;
		DataHandler[i].VCap = 0;
		DataHandler[i].ChargeSts = 0;
		DataHandler[i].Interval = 0;
	}
	
	//Used this variable to count total active devices
	DataHandlerTempData.Reserved0 = 0;
	
	DataHandlerCmd.Buf[0] = 0xA5; //Header
	DataHandlerCmd.Buf[1] = 0x0E; //Length
	DataHandlerCmd.Buf[2] = 0x00; //WriteOP
	
	DataHandlerAck.BufIndex = 0;
	DataHandlerAck.Buf[0] = 0xA5; //Header
	DataHandlerAck.Buf[1] = 0x07; //Len
	DataHandlerAck.Buf[2] = 0x02; //Sts Ack Pkt
	DataHandlerAck.Buf[4] = 0x00; //Data	
}

void DataHandler_Classify_Data(volatile uint8_t *buf){
	uint8_t offset, size;
	  //Update Souce Address
	  offset = 6;
	  size   = 8;
	  DataHandlerTempData.SrcAddress = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.SrcAddress <<= 8;
		  DataHandlerTempData.SrcAddress  |= buf[i];
	  }
	
	  //Update Destination Address
	  offset = 14;
	  size   = 8;
	  DataHandlerTempData.DestAddress = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.DestAddress <<= 8;
		  DataHandlerTempData.DestAddress  |= buf[i];
	  }
	
	  //Update UpTime Field
	  offset = 24;
	  size   = 4;
	  DataHandlerTempData.UpTime = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.UpTime <<= 8;
		  DataHandlerTempData.UpTime  |= buf[i];
	  }
	
	  //Update Temperature Field
	  offset = 28;
	  size   = 2;
	  DataHandlerTempData.Temperature = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.Temperature <<= 8;
		  DataHandlerTempData.Temperature  |= buf[i];
	  }
	
	  //Update Capacitor Voltage Field
	  offset = 30;
	  size   = 2;
	  DataHandlerTempData.VCap = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.VCap <<= 8;
		  DataHandlerTempData.VCap  |= buf[i];
	  }
	
	  //Update Vin/Capacitor Charge Status Field
	  offset = 32;
	  size   = 2;
	  DataHandlerTempData.ChargeSts = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.ChargeSts <<= 8;
		  DataHandlerTempData.ChargeSts  |= buf[i];
	  }
	
	  //Update Data Interval Field
	  offset = 34;
	  size   = 2;
	  DataHandlerTempData.Interval = 0;
	  for(uint8_t i=offset; i<(offset+size); i++){
		  DataHandlerTempData.Interval <<= 8;
		  DataHandlerTempData.Interval  |= buf[i];
	  }
}

void DataHandler_Register_Or_Enlist_Data(void){
	  for(uint8_t i=0; i<NUMBER_OF_NODES_TO_CONNECT; i++){
		  if( (DataHandler[i].SrcAddress == 0) || (DataHandlerTempData.SrcAddress == DataHandler[i].SrcAddress) ){
			  DataHandler[i].SrcAddress  = DataHandlerTempData.SrcAddress;
			  DataHandler[i].DestAddress = DataHandlerTempData.DestAddress;
			  DataHandler[i].UpTime      = DataHandlerTempData.UpTime;
			  DataHandler[i].Temperature = DataHandlerTempData.Temperature;
			  DataHandler[i].VCap        = DataHandlerTempData.VCap;
			  DataHandler[i].ChargeSts   = DataHandlerTempData.ChargeSts;
			  DataHandler[i].Interval    = DataHandlerTempData.Interval;
			  DataHandlerTempData.Reserved0 = i + 1;
			  break;
		  }
	  }
}



void DataHandler_Send_Cmd_Disassemble_Data(uint64_t val){
	DataHandlerCmd.Buf[4]  = (val >> 56) & 0xFF;
	DataHandlerCmd.Buf[5]  = (val >> 48) & 0xFF;
	DataHandlerCmd.Buf[6]  = (val >> 40) & 0xFF;
	DataHandlerCmd.Buf[7]  = (val >> 32) & 0xFF;
	DataHandlerCmd.Buf[8]  = (val >> 24) & 0xFF;
	DataHandlerCmd.Buf[9]  = (val >> 16) & 0xFF;
	DataHandlerCmd.Buf[10] = (val >>  8) & 0xFF;
	DataHandlerCmd.Buf[11] = (val >>  0) & 0xFF;
}

uint8_t DataHandler_Send_Cmd_Radio_Disable(void){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = 0x00;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(0x00);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf, DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)( COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Cmd_Radio_Enable(void){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = 0x00;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(0x01);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf,DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)(COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Cmd_Uart_Tx_Disable(void){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = 0x00;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(0x03);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf,DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)(COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Cmd_Uart_Tx_Enable(void){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = 0x00;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(0x04);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf,DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)(COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Cmd_Set_Addr(uint8_t index, uint64_t val){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = index+1;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(val);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf, DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)(COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Cmd_Update_Addr(void){
	uint16_t temp;
  DataHandlerCmd.Buf[3] = 0x00;              //Register Address
	DataHandler_Send_Cmd_Disassemble_Data(0x02);
	temp = COMM_CRC_Calculate_Block(DataHandlerCmd.Buf,DataHandlerCmd.Buf[1]-2);
	DataHandlerCmd.Buf[12] = (temp>>8) & 0xFF; //CRC16H
	DataHandlerCmd.Buf[13] = (temp & 0xFF);    //CRC16L
	COMM_Tx_Buf(DataHandlerCmd.Buf, 0, DataHandlerCmd.Buf[1]);
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	temp = 0;
	while( temp == 0 ){
		temp = (uint16_t)(COMM_Ack_Packet_Received_Status_Get() | (COMM_Ack_Timeout_Status_Get() << 1));
	}
	if(temp & 0x01){
		return 1;
	}
	else{
		return 0;
	}
}

uint8_t DataHandler_Send_Allowed_Addresses(uint64_t *buf, uint8_t start, uint8_t len){
	uint16_t steps = 0, retry = 0;
	uint8_t success = 0, max_retry_reached = 0, index = start;
	len += start;
  
	COMM_Ack_Sending_Forced_Off();
	
	while(success == 0){
	  switch(steps){
			case 0:
				if(DataHandler_Send_Cmd_Radio_Disable()){
					steps = 1;
					retry = 0;
				}
			  break;
				
			case 1:
				if(DataHandler_Send_Cmd_Uart_Tx_Disable()){
					steps = 2;
					success = 1;
					retry = 0;
				}
				break;
			}
		retry++;
		if(retry > 100){
			max_retry_reached = 1;
			break;
		}
	}
	
	//step 2
	success = 0;
	while( (success == 0) && (max_retry_reached == 0) ){
		if(DataHandler_Send_Cmd_Set_Addr(index, buf[index])){
			//send successful
			retry = 0;
			index++;
			if(index >= len){
				success = 1;
				steps = 3;
			}
		}
		else{
			retry++;
		  if(retry > 100){
			  max_retry_reached = 1;
			  break;
		}
		}
		
	}
	
	success = 0;
	while( (success == 0) && (max_retry_reached == 0) ){
	  switch(steps){
			case 3:
				if(DataHandler_Send_Cmd_Update_Addr()){
					steps = 4;
					retry = 0;
				}
			  break;
				
			case 4:
				if(DataHandler_Send_Cmd_Uart_Tx_Enable()){
					steps = 5;
					retry = 0;
				}
				break;
		
			case 5:
				if(DataHandler_Send_Cmd_Radio_Enable()){
					steps = 6;
					retry = 0;
					success = 1;
				}
				break;
	    }
	  retry++;
	  if(retry > 100){
		  max_retry_reached = 1;
		  break;
	  }
	}
	
	COMM_Ack_Sending_Allowed();
	
	if(max_retry_reached == 1){
		return 0;
	}
	else{
		return 1;
	}
}

void DataHandler_Check_Send_Ack(void){
	uint8_t  buf[20];
	uint16_t CRC16;
	if(COMM_Need_To_Send_Ack_Get()){
		COMM_Need_To_Send_Ack_Clear();
		buf[0] = 0xA5;                 //Header
		buf[1] = 0x07;                 //Len
		buf[2] = 0x02;                 //Sts Ack Pkt
		buf[3] = COMM_Buf_Get(3);      //Reg
		buf[4] = 0x00;                 //Data	
		CRC16  = COMM_CRC_Calculate_Block(buf, 5);
		buf[5] = (CRC16 >> 8) & 0xFF;  //CRC16H
		buf[6] = (CRC16 & 0xFF);       //CRC16H
		COMM_Tx_Buf(buf, 0, 7);
	}
}

void DataHandler_Build_Ack_Interrupt(void){
	uint16_t CRC16;
	DataHandlerAck.Buf[3] = COMM_Buf_Get(3); //Reg
	CRC16  = COMM_CRC_Calculate_Block(DataHandlerAck.Buf, 5);
	DataHandlerAck.Buf[5] = (CRC16 >> 8) & 0xFF;  //CRC16H
	DataHandlerAck.Buf[6] = (CRC16 & 0xFF);       //CRC16H
	USART3->DR = DataHandlerAck.Buf[DataHandlerAck.BufIndex];
	DataHandlerAck.BufIndex++;
	USART3->CR1 |= USART_CR1_TCIE;
}

void DataHandler_Check_Send_Ack_Interrupt(void){
	if(COMM_Need_To_Send_Ack_Get() == 1){
	  USART3->DR = DataHandlerAck.Buf[DataHandlerAck.BufIndex];
	  DataHandlerAck.BufIndex++;
	  if(DataHandlerAck.BufIndex >= 7){
		  DataHandlerAck.BufIndex = 0;
		  USART3->CR1 &=~ USART_CR1_TCIE;
			COMM_Need_To_Send_Ack_Clear();
	  }
	}
}

void DataHandler_Ack_Buf_Set(uint8_t index, uint8_t val){
	DataHandlerAck.Buf[index] = val;
}

void DataHandler_Ack_Buf_Index_Set(uint8_t val){
	DataHandlerAck.BufIndex = val;
}

uint64_t DataHandler_Src_Address_Get(uint8_t index){
	return DataHandler[index].SrcAddress;
}

uint64_t DataHandler_Dest_Address_Get(uint8_t index){
	return DataHandler[index].DestAddress;
}

uint32_t DataHandler_UpTime_Get(uint8_t index){
	return DataHandler[index].UpTime;
}

int16_t DataHandler_Temperature_Get(uint8_t index){
	return DataHandler[index].Temperature;
}

int16_t DataHandler_VCap_Get(uint8_t index){
	return DataHandler[index].VCap;
}

int16_t DataHandler_Charge_Sts_Get(uint8_t index){
	return DataHandler[index].ChargeSts;
}

uint16_t DataHandler_Interval_Get(uint8_t index){
	return DataHandler[index].Interval;
}

uint8_t DataHandler_Total_Devices_Get(void){
	uint8_t i=0, sts = 0;
	for(i=0; i<NUMBER_OF_NODES_TO_CONNECT; i++){
		if( DataHandler[i].SrcAddress == 0 ){
			break;
		}
		else{
			sts = 1;
		}
	}
	
	if(sts == 1){
		return i;
	}
	else{
		return 0;
	}
}



void DataHandler_Init(void){
	DataHandler_Struct_Init();
}


