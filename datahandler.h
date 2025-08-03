

#ifndef  _DATAHANDLER_H_
#define  _DATAHANDLER_H_
#include "stm32f446xx.h"



void     DataHandler_Struct_Init(void);
void     DataHandler_Classify_Data(volatile uint8_t *buf);
void     DataHandler_Register_Or_Enlist_Data(void);
void     DataHandler_Send_Cmd_Disassemble_Data(uint64_t val);

uint8_t  DataHandler_Send_Cmd_Radio_Disable(void);
uint8_t  DataHandler_Send_Cmd_Radio_Enable(void);
uint8_t  DataHandler_Send_Cmd_Uart_Tx_Disable(void);
uint8_t  DataHandler_Send_Cmd_Uart_Tx_Enable(void);
uint8_t  DataHandler_Send_Cmd_Set_Addr(uint8_t index, uint64_t val);
uint8_t  DataHandler_Send_Cmd_Update_Addr(void);

uint8_t  DataHandler_Send_Allowed_Addresses(uint64_t *buf, uint8_t start, uint8_t len);
void     DataHandler_Check_Send_Ack(void);
void     DataHandler_Build_Ack_Interrupt(void);
void     DataHandler_Check_Send_Ack_Interrupt(void);


void     DataHandler_Ack_Buf_Set(uint8_t index, uint8_t val);
void     DataHandler_Ack_Buf_Index_Set(uint8_t val);
uint64_t DataHandler_Src_Address_Get(uint8_t index);
uint64_t DataHandler_Dest_Address_Get(uint8_t index);
uint32_t DataHandler_UpTime_Get(uint8_t index);
int16_t  DataHandler_Temperature_Get(uint8_t index);
int16_t  DataHandler_VCap_Get(uint8_t index);
int16_t  DataHandler_Charge_Sts_Get(uint8_t index);
uint16_t DataHandler_Interval_Get(uint8_t index);
uint8_t  DataHandler_Total_Devices_Get(void);

void     DataHandler_Init(void);



#endif


