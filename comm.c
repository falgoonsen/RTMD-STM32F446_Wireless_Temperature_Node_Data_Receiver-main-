

/*
 * File:   comm.c
 * Author: MD. Faridul Islam
 * faridmdislam@gmail.com
 * LL Driver -> Communication Library (Based on UART)
 * Rev 3.3 (23 Apr, 2025)
 * Created on December 12, 2024, 9:44 PM
 */

//Resources used in this header
//USART3 with Interrupt Priority 0
//TIM5 With Interrupt Priority 2
//TIM7 With Interrupt Priority 1

//add includes according to hardware
#include "stm32f446xx.h"
#include "datahandler.h"


//must be included
#include "comm.h"


#define  COMM_DOUBLE_SPEED
#define  COMM_ENABLE_TX    
#define  COMM_ENABLE_RX    
#define  COMM_ENABLE_RX_INT

#define  COMM_BUFFER_SIZE               (    64U)
#define  COMM_RX_PCKT_CMPLT_DELAY       (  500UL) //Delay in uS
#define  COMM_RX_ACK_MAX_DELAY          (    20U) //Delay in mS
#define  COMM_INT_PRIORITY              (     0U)
#define  COMM_TIMEOUT_INT_PRIORITY      (     1U)
#define  COMM_ACK_TIMER_INT_PRIORITY    (     2U)


#define  COMM_CRC_ENABLE     //Uncomment if packet validation by CRC is needed
#define  COMM_CRC_XMODEM     //Uncomment if X-MODEM CRC Protocol is used
//#define  COMM_CRC_ALTERNATE     //Uncomment if Alternate CRC Protocol is used




//Define Software Error Codes
#define  COMM_RX_ERR_NO_ERR             (0x00U)
#define  COMM_RX_ERR_FRAMING            (0x01U)
#define  COMM_RX_ERR_OVERRUN            (0x02U)
#define  COMM_RX_ERR_READ_INCOMPLETE    (0x10U)


typedef struct comm_timer_t{
  volatile uint8_t   Enabled;
  volatile uint8_t   ResetVal;
}comm_timer_t;

typedef struct comm_rx_packet_t{
  volatile uint16_t  CalculatedCRC;
  volatile uint16_t  ReceivedCRC;
  volatile uint8_t   CRCStatus;
  volatile uint8_t   DataAvailable;
  volatile uint8_t   DataReadComplete;
  volatile uint8_t   Reserved0;
}comm_rx_packet_t;

typedef struct comm_t{
  volatile uint8_t   Error;
  uint8_t            Digits[8];
  uint8_t            InputNumDigits;

  volatile uint8_t   LastRxByte;
  volatile uint8_t   Buf[COMM_BUFFER_SIZE];
  volatile uint8_t   AckReceived;
	volatile uint8_t   AckTimeout;
	volatile uint8_t   NeedToSendAck;
	volatile uint8_t   AckForcedOff;
	volatile uint8_t   Reserved1;
  volatile uint16_t  BufSize;
  volatile uint16_t  BufIndex;
  
  comm_timer_t       Timer;
	volatile uint16_t  NewPacketAvailable;
	volatile uint32_t  PacketCount;
  volatile uint32_t  ValidPacketCount;
  comm_rx_packet_t   RxPacket;
}comm_t;


enum{
  COMM_FALSE = 0,
  COMM_TRUE  = 1,
  COMM_NULL  = 0
};


static comm_t COMM;






/*******************COMM Structure Functions Start****************/

void COMM_Struct_Init(void){
  COMM.Error = 0;
  for(uint8_t i = 0; i < 8; i++){
    COMM.Digits[i] = COMM_NULL;
  }
  COMM.InputNumDigits = COMM_NULL;
  COMM.LastRxByte = COMM_NULL;
  COMM.BufSize = COMM_BUFFER_SIZE;
  COMM.BufIndex = 0;
  for(uint8_t i = 0; i < COMM.BufSize; i++){
    COMM.Buf[i] = COMM_NULL;
  }
	COMM.AckReceived = COMM_FALSE;
	COMM.AckTimeout = COMM_FALSE;
	COMM.NeedToSendAck = COMM_FALSE;
	COMM.AckForcedOff  = COMM_FALSE;
	COMM.NewPacketAvailable = COMM_FALSE;
	COMM.PacketCount = 0;
	COMM.ValidPacketCount = 0;
}

void COMM_RX_Packet_Struct_Init(void){
  COMM.RxPacket.CalculatedCRC    = COMM_NULL;
  COMM.RxPacket.ReceivedCRC      = COMM_NULL;
  COMM.RxPacket.CRCStatus        = COMM_FALSE;
  COMM.RxPacket.DataAvailable    = COMM_FALSE;
  COMM.RxPacket.DataReadComplete = COMM_TRUE;
}

/********************COMM Structure Functions End*****************/









/*********************COMM Init Functions Start******************/

void COMM_Config_GPIO(void){
  //UART3 TX ->PC10, UART3 RX ->PC5
	//Enable clock & Set alternate function index
	RCC->AHB1ENR  |=  RCC_AHB1ENR_GPIOCEN;
	GPIOC->AFR[0] &=~ GPIO_AFRL_AFSEL5_Msk;
	GPIOC->AFR[0] |=  (7<< GPIO_AFRL_AFSEL5_Pos);
	GPIOC->AFR[1] &=~ GPIO_AFRH_AFSEL10_Msk;
	GPIOC->AFR[1] |=  (7<< GPIO_AFRH_AFSEL10_Pos);
	
	//Pull-up + AFR
	GPIOC->PUPDR  |=  GPIO_PUPDR_PUPD5_Msk;
	GPIOC->PUPDR  |=  GPIO_PUPDR_PUPD5_0;
	GPIOC->MODER  &=~ GPIO_MODER_MODE5_Msk;
	GPIOC->MODER  |=  GPIO_MODER_MODE5_1;
	
	//Pull-up + AFR
	GPIOC->PUPDR  |=  GPIO_PUPDR_PUPD10_Msk;
	GPIOC->PUPDR  |=  GPIO_PUPDR_PUPD10_0;
	GPIOC->MODER  &=~ GPIO_MODER_MODE10_Msk;
	GPIOC->MODER  |=  GPIO_MODER_MODE10_1;
}

void COMM_Config_Clock(void){
  RCC->APB1ENR  |= RCC_APB1ENR_USART3EN;
}

void COMM_Config_BAUD_Rate(uint32_t baud_rate){
  if(USART3->CR1 & USART_CR1_UE){
    USART3->CR1 &=~USART_CR1_UE;
	}
  USART3->BRR = (uint16_t)(SystemCoreClock/baud_rate);
}


void COMM_Config_Tx(void){
  USART3->CR1   |= USART_CR1_TE;
	if((USART3->CR1 & USART_CR1_UE) != USART_CR1_UE){
	  USART3->CR1 |= USART_CR1_UE;
	}
}


void COMM_Config_Rx(void){
  USART3->CR1   |= USART_CR1_RE;
	if((USART3->CR1 & USART_CR1_UE) != USART_CR1_UE){
	  USART3->CR1 |= USART_CR1_UE;
	}
}

void COMM_Config_Rx_Interrupt(void){
  USART3->CR1  |= USART_CR1_RXNEIE;
	NVIC_EnableIRQ(USART3_IRQn);
	NVIC_SetPriority(USART3_IRQn, COMM_INT_PRIORITY);
}

void COMM_Clear_Interrupt_Flag(void){
  //Clear flag if necessary
}

void COMM_Tx_Byte(uint8_t val){
  uint32_t temp;
	USART3->CR1 &=~ USART_CR1_TXEIE;
  USART3->DR = val;
	while((USART3->SR & USART_SR_TC)!= USART_SR_TC);
	temp = USART3->SR;                                                                                                     
}

uint8_t COMM_Rx_Byte(void){
  volatile uint8_t val = 0;
  val = (uint8_t)USART3->DR;
  return val;
}



void USART3_IRQHandler(void){
	if(USART3->SR & USART_SR_RXNE){
	  COMM_ISR_Handler();
	}
	if(USART3->SR & USART_SR_TC){
		USART3->SR &=~ USART_SR_TC;
	  DataHandler_Check_Send_Ack_Interrupt();
	}
}

/**********************COMM Init Functions End*******************/









/********************COMM Timer Functions Start*****************/

void COMM_Timer_Struct_Init(void){
  COMM.Timer.Enabled  = COMM_FALSE;
  COMM.Timer.ResetVal = COMM_NULL;
}

void COMM_Timer_Init(void){
  //config comm timer for auto packet validation
  //calculate COMM.Timer.ResetVal if overflow intterrupt is used
	RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
	TIM7->PSC     = (uint16_t)((SystemCoreClock / 1000000) - 1);
	TIM7->ARR     = (uint16_t) COMM_RX_PCKT_CMPLT_DELAY;
	TIM7->DIER   |= TIM_DIER_UIE;
	NVIC_EnableIRQ(TIM7_IRQn);
	NVIC_SetPriority(TIM7_IRQn, COMM_TIMEOUT_INT_PRIORITY);
	//COMM_Timer_Clear_Interrupt_Flag();
}

void COMM_Timer_Enable(void){
  TIM7->CR1   |= TIM_CR1_CEN;
}

void COMM_Timer_Disable(void){ 
  TIM7->CR1   &=~TIM_CR1_CEN;
}

uint8_t COMM_Timer_Get_Status(void){
  return COMM.Timer.Enabled;
}

uint16_t COMM_Timer_Get_Val(void){
  return (uint16_t)TIM7->CNT;
}


void COMM_Timer_Value_Reset(void){
  TIM7->CNT = 0;
}

void COMM_Timer_Clear_Interrupt_Flag(void){
  TIM7->SR &=~ TIM_SR_CC1IF;
	TIM7->SR &=~ TIM_SR_UIF;
}

void TIM7_IRQHandler(void){
	COMM_Timer_ISR_Handler();
}



/*********************COMM Timer Functions End******************/









/*****************COMM Ack Timer Functions Start****************/

void COMM_Ack_Timer_Struct_Init(void){
  
}

void COMM_Ack_Timer_Init(void){
	RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
	TIM5->PSC     = (uint16_t)((SystemCoreClock / 1000) - 1);
	TIM5->ARR     = (uint16_t) COMM_RX_ACK_MAX_DELAY;
	TIM5->DIER   |= TIM_DIER_UIE;
	NVIC_EnableIRQ(TIM5_IRQn);
	NVIC_SetPriority(TIM5_IRQn, COMM_ACK_TIMER_INT_PRIORITY);
	//COMM_Ack_Timer_Clear_Interrupt_Flag();
}

void COMM_Ack_Timer_Enable(void){
  TIM5->CR1   |= TIM_CR1_CEN;
}

void COMM_Ack_Timer_Disable(void){ 
  TIM5->CR1   &=~TIM_CR1_CEN;
}

uint8_t COMM_Ack_Timer_Get_Status(void){
  return 0;
}

uint16_t COMM_Ack_Timer_Get_Val(void){
  return (uint16_t)TIM5->CNT;
}


void COMM_Ack_Timer_Value_Reset(void){
  TIM5->CNT = 0;
}

void COMM_Ack_Timer_Clear_Interrupt_Flag(void){
  TIM5->SR &=~ TIM_SR_CC1IF;
	TIM5->SR &=~ TIM_SR_UIF;
}

void TIM5_IRQHandler(void){
	if(TIM5->SR & TIM_SR_UIF){
		COMM_Ack_Timer_Clear_Interrupt_Flag();
	  COMM_Ack_Timer_Disable();
		COMM.AckTimeout = COMM_TRUE;
	}
}



/*******************COMM Ack Timer Functions End*****************/









/********************Buffer Tx Functions Start*******************/

void COMM_Tx_Buf(uint8_t *data, uint8_t start, uint8_t len){
  len += start;
  for(uint16_t i = start; i < len; i++){
	COMM_Tx_Byte( data[i] );
  }
}

/*********************Buffer Tx Functions End********************/









/*******************End Char Functions Start******************/

void COMM_Tx_NL(void){
  COMM_Tx_Byte('\r');
  COMM_Tx_Byte('\n');
}

void COMM_Tx_SP(void){
  COMM_Tx_Byte(' ');
}

void COMM_Tx_CM(void){
  COMM_Tx_Byte(',');
}

/*******************End Char Functions End*******************/









/*********************Text Functions Start*******************/

void COMM_Tx_Text(char *str){
  uint8_t i = 0;
  while(str[i] != '\0'){
    COMM_Tx_Byte(str[i]);
    i++;
  }
}

void COMM_Tx_Text_NL(char *str){
  COMM_Tx_Text(str);
  COMM_Tx_NL();
}

void COMM_Tx_Text_SP(char *str){
  COMM_Tx_Text(str);
  COMM_Tx_SP();
}

void COMM_Tx_Text_CM(char *str){
  COMM_Tx_Text(str);
  COMM_Tx_CM();
}

/*********************Text Functions End********************/









/*********************Number Functions Start********************/

void COMM_Determine_Digit_Numbers(uint32_t num){
  uint8_t i = 0;
  if(num == 0){
    COMM.Digits[0] = 0;
    COMM.InputNumDigits = 1;
  }else{
    while(num != 0){
      COMM.Digits[i] = num%10;
      num /= 10;
      i++;
    }
	COMM.InputNumDigits = i;
  }
}

void COMM_Tx_Number_Digits(void){
  for(uint8_t i = COMM.InputNumDigits; i > 0; i--){
    uint8_t temp = i;
    temp -= 1;
    temp  = COMM.Digits[temp];
    temp += 48;
    COMM_Tx_Byte(temp);
  }
}

void COMM_Tx_Number(int32_t num){
  if(num < 0){
    COMM_Tx_Byte('-');
	  num = -num;
  }
  COMM_Determine_Digit_Numbers((uint32_t)num);
  COMM_Tx_Number_Digits();
}

void COMM_Tx_Number_Hex_Raw(uint64_t val){
  uint16_t hex_digit, index = 0, loop_counter = 0;
  if(val <= 0xFF){
    index = 8;
    loop_counter = 2;
  }
	else if(val <= 0xFFFF){
    index = 16;
    loop_counter = 4;     
  }
	else if(val <= 0xFFFFFF){
    index = 24;
    loop_counter = 6;     
  }
	else if(val <= 0xFFFFFFFF){
    index = 32;
    loop_counter = 8;     
  }
	else if(val <= 0xFFFFFFFFFF){
    index = 40;
    loop_counter = 10;     
  }
	else if(val <= 0xFFFFFFFFFFFF){
    index = 48;
    loop_counter = 12;     
  }
	else if(val <= 0xFFFFFFFFFFFFFF){
    index = 56;
    loop_counter = 14;     
  }
	else{
    index = 64;
    loop_counter = 16;
  }
  for(uint8_t i = 0; i < loop_counter; i++){
	  index -= 4;
	  hex_digit = ((val >> index) & 0x0F);
	  if(hex_digit > 9){
	    hex_digit += 55;
	  }
	  else{
	    hex_digit += 48;
	  }
	  COMM_Tx_Byte((uint8_t)hex_digit);
  }
}

void COMM_Tx_Number_Hex(uint64_t val){
  COMM_Tx_Byte('0');
  COMM_Tx_Byte('x');
  COMM_Tx_Number_Hex_Raw(val);
}


void COMM_Tx_Number_Bin_Raw(uint64_t val){
  uint8_t loop_counter = 0;
  if(val <= 0xFF){
    loop_counter = 7;
  }else if(val <= 0xFFFF){
    loop_counter = 15;     
  }else{
    loop_counter = 31;
  }
	
	if(val <= 0xFF){
    loop_counter = 7;
  }
	else if(val <= 0xFFFF){
    loop_counter = 15;     
  }
	else if(val <= 0xFFFFFF){
    loop_counter = 23;     
  }
	else if(val <= 0xFFFFFFFF){
    loop_counter = 31;     
  }
	else if(val <= 0xFFFFFFFFFF){
    loop_counter = 39;     
  }
	else if(val <= 0xFFFFFFFFFFFF){
    loop_counter = 47;     
  }
	else if(val <= 0xFFFFFFFFFFFFFF){
    loop_counter = 55;     
  }
	else{
    loop_counter = 63;
  }
  
  for(int i = loop_counter; i >= 0; i--){
    if( (val>>i) & 1){
      COMM_Tx_Byte( 49 );   
    }else{
      COMM_Tx_Byte( 48 );         
    }
  }
}

void COMM_Tx_Number_Bin(uint64_t val){
  COMM_Tx_Byte('0');
  COMM_Tx_Byte('b');
  COMM_Tx_Number_Bin_Raw(val);
}

/*********************Number Functions End*********************/









/************Number with End Char Functions Start**************/

void COMM_Tx_Number_NL(int32_t num){
  COMM_Tx_Number(num);
  COMM_Tx_NL();
}

void COMM_Tx_Number_SP(int32_t num){
  COMM_Tx_Number(num);
  COMM_Tx_SP();
}

void COMM_Tx_Number_CM(int32_t num){
  COMM_Tx_Number(num);
  COMM_Tx_CM();
}

/*************Number with End Char Functions End***************/









/**********Hex Number with End Char Functions Start************/

void COMM_Tx_Number_Hex_NL(uint64_t num){
  COMM_Tx_Number_Hex(num);
  COMM_Tx_NL();
}

void COMM_Tx_Number_Hex_SP(uint64_t num){
  COMM_Tx_Number_Hex(num);
  COMM_Tx_SP();
}

void COMM_Tx_Number_Hex_CM(uint64_t num){
  COMM_Tx_Number_Hex(num);
  COMM_Tx_CM();
}

/***********Hex Number with End Char Functions End*************/









/**********Bin Number with End Char Functions Start************/

void COMM_Tx_Number_Bin_NL(uint64_t num){
  COMM_Tx_Number_Bin(num);
  COMM_Tx_NL();
}

void COMM_Tx_Number_Bin_SP(uint64_t num){
  COMM_Tx_Number_Bin(num);
  COMM_Tx_SP();
}

void COMM_Tx_Number_Bin_CM(uint64_t num){
  COMM_Tx_Number_Bin(num);
  COMM_Tx_CM();
}

/***********Bin Number with End Char Functions End*************/







/************Number with Parameter Functions Start*************/

void COMM_Tx_Parameter_NL(char *name, int32_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_NL(num);
}

void COMM_Tx_Parameter_SP(char *name, int32_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_SP(num);
}

void COMM_Tx_Parameter_CM(char *name, int32_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_CM(num);
}

/*************Number with Parameter Functions End**************/









/**********Hex Number with Parameter Functions Start***********/

void COMM_Tx_Parameter_Hex_NL(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Hex_NL(num);
}

void COMM_Tx_Parameter_Hex_SP(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Hex_SP(num);
}

void COMM_Tx_Parameter_Hex_CM(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Hex_CM(num);
}

/***********Hex Number with Parameter Functions End************/









/**********Bin Number with Parameter Functions Start***********/

void COMM_Tx_Parameter_Bin_NL(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Bin_NL(num);
}

void COMM_Tx_Parameter_Bin_SP(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Bin_SP(num);
}

void COMM_Tx_Parameter_Bin_CM(char *name, uint64_t num){
  COMM_Tx_Text(name);
  COMM_Tx_SP();
  COMM_Tx_Number_Bin_CM(num);
}

/***********Bin Number with Parameter Functions End************/









/*******************COMM Buffer Functions Start***************/

void COMM_Buf_Flush(void){
  for(uint8_t i = 0; i < COMM_BUFFER_SIZE; i++){
	COMM.Buf[i] = 0;
  }
  COMM.BufIndex = 0;
}

uint8_t COMM_Buf_Get(uint16_t index){
  return COMM.Buf[index];
}

uint16_t COMM_Buf_Get_Index(void){
  return COMM.BufIndex;
}

/********************COMM Buffer Functions End****************/









/*******************COMM Data Functions Start****************/

uint8_t COMM_New_Packet_Available(void){
	if(COMM.NewPacketAvailable == COMM_TRUE){
		COMM.NewPacketAvailable = COMM_FALSE;
		return COMM_TRUE;
	}
  return COMM_FALSE;
}

uint8_t COMM_Data_Available(void){
  return COMM.RxPacket.DataAvailable;
}

uint16_t COMM_Data_Len_Get(void){
  return COMM_Buf_Get_Index();
}

uint16_t COMM_Data_Calculated_CRC_Get(void){
  return COMM.RxPacket.CalculatedCRC;
}

uint16_t COMM_Data_Received_CRC_Get(void){
  return COMM.RxPacket.ReceivedCRC;
}

uint8_t COMM_Data_CRC_Status_Get(void){
  return COMM.RxPacket.CRCStatus;
}

uint8_t COMM_Data_Read_Complete_Status(void){
  return COMM.RxPacket.DataReadComplete;
}

void COMM_Data_Clear_Available_Flag(void){
  COMM.RxPacket.DataAvailable = COMM_FALSE;
}

void COMM_Data_Clear_Read_Complete_Flag(void){
  COMM.RxPacket.DataReadComplete = COMM_TRUE;
}

uint32_t COMM_Total_Packet_Count_Get(void){
  return COMM.PacketCount;
}

uint32_t COMM_Valid_Packet_Count_Get(void){
  return COMM.ValidPacketCount;
}

uint8_t COMM_Ack_Packet_Received_Status_Get(void){
	if(COMM.AckReceived == COMM_TRUE){
		COMM.AckReceived = COMM_FALSE;
		return COMM_TRUE;
	}
	return COMM_FALSE;
}

uint8_t COMM_Ack_Timeout_Status_Get(void){
	if(COMM.AckTimeout == COMM_TRUE){
		COMM.AckTimeout = COMM_FALSE;
		return COMM_TRUE;
	}
	return COMM_FALSE;
}

uint8_t COMM_Need_To_Send_Ack_Get(void){
	if(COMM.NeedToSendAck == COMM_TRUE){
		return COMM_TRUE;
	}
	return COMM_FALSE;
}

void COMM_Need_To_Send_Ack_Clear(void){
	COMM.NeedToSendAck = COMM_FALSE;
}

void COMM_Ack_Sending_Allowed(void){
	COMM.AckForcedOff = COMM_FALSE;
}

void COMM_Ack_Sending_Forced_Off(void){
	COMM.AckForcedOff = COMM_TRUE;
}

void COMM_Data_Copy_Buf(uint8_t *buf){
  for(uint16_t i = 0; i < COMM_Data_Len_Get(); i++){
	buf[i] = COMM_Buf_Get(i);
  }
}


void COMM_Data_Print_Buf(void){
  for(uint16_t i = 0; i < COMM_Data_Len_Get(); i++){
	COMM_Tx_Byte( COMM_Buf_Get(i) );
  }
  COMM_Tx_NL();
}

/********************COMM Data Functions End*****************/









/******************Error Code Functions Start****************/

uint8_t COMM_Error_Code_Get(void){
  return COMM.Error;
}

void COMM_Error_Code_Clear(void){
  COMM.Error = 0;
}

/******************Error Code Functions End******************/









/***************COMM ISR Handler Functions Start************/

void COMM_ISR_Handler(void){
  COMM_Clear_Interrupt_Flag();
  COMM.LastRxByte = (uint8_t)COMM_Rx_Byte();
  if(COMM.Error == 0x00){
    COMM.Buf[COMM.BufIndex] = COMM.LastRxByte;
    COMM.BufIndex++;
    if(COMM.BufIndex >= COMM.BufSize){
      COMM.BufIndex = 0;
    }
  }
  else{
    COMM.LastRxByte = COMM_NULL;
  }
  
  COMM_Timer_Value_Reset();
  if(COMM.Timer.Enabled == COMM_FALSE){
	COMM_Timer_Enable();
	COMM.Timer.Enabled = COMM_TRUE;
  }
  
}

void COMM_Timer_ISR_Handler(void){
  COMM_Timer_Clear_Interrupt_Flag();
  if(COMM.Timer.Enabled == COMM_TRUE){
    COMM_Timer_Disable();
	  COMM.Timer.Enabled = COMM_FALSE;
  }
  
  if(COMM_Buf_Get_Index() != COMM_NULL){
		COMM.PacketCount++;
	  if(COMM.RxPacket.DataReadComplete == COMM_FALSE){
	    COMM.Error = COMM_RX_ERR_READ_INCOMPLETE;
	  }
    COMM_RX_Packet_CRC_Check();
    #ifdef COMM_CRC_ENABLE
	  if(COMM.RxPacket.CRCStatus == COMM_TRUE){
			COMM.NewPacketAvailable = COMM_TRUE;
			COMM.RxPacket.DataReadComplete = COMM_FALSE;
	    COMM_RX_Packet_Disassemble();
		  COMM.ValidPacketCount++;
	  }
	  else{
	    COMM_RX_Packet_Read_Complete();
	  }
	  #else
		COMM.RxPacket.DataAvailable = COMM_TRUE;
		COMM.RxPacket.DataReadComplete = COMM_FALSE;
    COMM_RX_Packet_Disassemble();
	  #endif
	  
  }
}

/****************COMM ISR Handler Functions End*************/









/******************COMM CRC Functions Start****************/

#ifdef   COMM_CRC_XMODEM

uint16_t COMM_CRC_Calculate_Byte(uint16_t crc, uint8_t data){
  uint16_t temp = data;
  temp <<= 8;
  crc = crc ^ temp;
  for(uint8_t i = 0; i < 8; i++){
    if(crc & 0x8000){
	  temp   = crc;
	  temp <<= 0x01;
	  temp  ^= 0x1021;
	  crc = temp;
	}
    else{
	  crc <<= 1;
	}
  }
  return crc;
}

uint16_t COMM_CRC_Calculate_Block(volatile uint8_t *buf, uint8_t len){
  uint16_t crc = 0;
  for(uint8_t i = 0; i < len; i++){
    crc = COMM_CRC_Calculate_Byte(crc,buf[i]);
  }
  return crc;
}
#endif

#ifdef   COMM_CRC_ALTERNATE

uint16_t CRCTable[16] = {
  0x0000, 0xCC01, 0xD801, 0x1400,
  0xF001, 0x3C00, 0x2800, 0xE401,
  0xA001, 0x6C00, 0x7800, 0xB401,
  0x5000, 0x9C01, 0x8801, 0x4400
};


uint16_t COMM_CRC_Calculate_Block(volatile uint8_t *buf, uint8_t len){
  uint16_t crc = 0xFFFF, i;
  uint8_t  Data;
  for (i = 0; i < len; i++) {
    Data = *buf++;
    crc = CRCTable[(Data ^ crc) & 0x0f] ^ (crc >> 4);
    crc = CRCTable[((Data >> 4) ^ crc) & 0x0f] ^ (crc >> 4);
  }
  crc = ((crc & 0xFF) << 8) | ((crc >> 8) & 0xFF);
  return crc;
}

#endif

/*******************COMM CRC Functions End*****************/









/*************COMM RX Packet Functions Start***************/

void COMM_RX_Packet_CRC_Check(void){
  uint8_t  temp = 0;
  uint16_t crc_calc = 0, crc_recv = 0;
  COMM.RxPacket.CRCStatus = COMM_FALSE;
  if( COMM_Data_Len_Get() > 2){
    temp  = (uint8_t)COMM_Data_Len_Get();
	  temp -= 2;
    crc_calc   =  COMM_CRC_Calculate_Block(COMM.Buf, temp);
    crc_recv   =  COMM_Buf_Get(COMM_Data_Len_Get() - 2);
    crc_recv <<= 8;
    crc_recv  |= COMM_Buf_Get(COMM_Data_Len_Get() - 1);
	  COMM.RxPacket.CalculatedCRC = crc_calc;
    COMM.RxPacket.ReceivedCRC = crc_recv;
    if( COMM.RxPacket.CalculatedCRC == COMM.RxPacket.ReceivedCRC ){
      COMM.RxPacket.CRCStatus = COMM_TRUE;
	  }
  }
}

void COMM_RX_Packet_Disassemble(void){
	//Ack packet received from Slave
	if( (COMM.Buf[0] = 0x5A) && (COMM.Buf[1] == COMM_Data_Len_Get()) && (COMM.Buf[2] == 0x02) ){
		COMM.AckReceived = 1;
	}
	
	if( (COMM.Buf[0] = 0x5A) && (COMM.Buf[1] == COMM_Data_Len_Get()) && (COMM.Buf[2] == 0x03) ){
		DataHandler_Classify_Data(COMM.Buf);
		DataHandler_Register_Or_Enlist_Data();
	  if(COMM.AckForcedOff == COMM_FALSE){
	    DataHandler_Build_Ack_Interrupt();
	    COMM.NeedToSendAck = COMM_TRUE;
		}
	}
	
	
	COMM_RX_Packet_Read_Complete();
}


void COMM_RX_Packet_Read_Complete(void){
  COMM_Buf_Flush();
  COMM_Data_Clear_Available_Flag();
  COMM_Data_Clear_Read_Complete_Flag();
  COMM_Error_Code_Clear();
}

/**************COMM RX Packet Functions End****************/









/*****************COMM Init Functions Start****************/

void COMM_Init(uint32_t baud){
	
	//To update the system clock
	//To automate baud rate calculation
	//To automate timeout calculation
	SystemCoreClockUpdate();
	
  COMM_Struct_Init();
  COMM_RX_Packet_Struct_Init();
  COMM_Timer_Struct_Init();
  
  COMM_Config_GPIO();
  COMM_Config_Clock();
  COMM_Config_BAUD_Rate(baud);
  
  #ifdef COMM_ENABLE_TX  
  COMM_Config_Tx();
  #endif
  
  #ifdef COMM_ENABLE_RX
  COMM_Config_Rx();
  #endif
  
  #ifdef COMM_ENABLE_RX_INT
  COMM_Config_Rx_Interrupt();
  #endif
  
	COMM_Ack_Timer_Struct_Init();
	COMM_Ack_Timer_Init();
	COMM_Ack_Timer_Value_Reset();
	COMM_Ack_Timer_Enable();
	
  COMM_Timer_Init();
  COMM_Timer_Value_Reset();
  COMM_Timer_Enable();
  COMM_Buf_Flush();
}

/******************COMM Init Functions End*****************/


