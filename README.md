STM32F446 based Wireless Temperature Node Data Receiver:

To use the data receiver functionality with the main application, follow below steps:

1. Include 3 headers<br>
   #include "datahandler.h"<br>
   #include "config.h"<br>
   #include "comm.h"<br>
   
2. Call below functions just before entering mainloop:<br>
   COMM_Init(38400);<br>
   DataHandler_Init();<br>
   If function calls cannot guarantee just before mainloop, funcations can be called anytime unless system frequency is changed. <br>
<br>
3. Go to "config.h"<br>
   Define "NUMBER_OF_NODES_TO_CONNECT" macro to allow maximum number of allowed devices<br>
<br>
4. Call "DataHandler_Send_Allowed_Addresses(uint64_t *buf, uint8_t start, uint8_t len)" this function to send allowed addresses.<br>
   Just keep the addresses in a buffer, put the buffer name in argument 1, starting index at argument 2 & total addresses to be send at argument 3.<br>
   E.g.<br>
   DataHandler_Send_Allowed_Addresses(addr_buf, 0, 70)<br>
   This function will take 70 addresses from "addr_buf" starting from index 0 & send to the NRF52.<br>
   This function may take around 600ms to execute.<br>
<br>
5. Application can access data by calling below parameter functions:<br>
   "DataHandler_Total_Devices_Get()" -> returns total number of nodes sent sent data from very begining to till now. <br>
   "DataHandler_Src_Address_Get(node_index)" -> returns source address of Nodes. <br>
   "DataHandler_Dest_Address_Get(node_index)" -> returns destination address of Nodes. <br>
   "DataHandler_UpTime_Get(node_index)" -> returns System UpTime of Nodes. <br>
   "DataHandler_Temperature_Get(node_index)" -> returns Temperature of Nodes. <br>
   "DataHandler_VCap_Get(node_index)" -> returns Capacitor Voltage of Nodes. <br>
   "DataHandler_Charge_Sts_Get(node_index)" -> returns Charging Status of Nodes. <br>
   "DataHandler_Interval_Get(node_index)" -> returns data interval of Nodes. <br>
   <br>
   "node_index" value is 0 ~ DataHandler_Total_Devices_Get()-1 <br>
   Above functions can be called anytime. Internal state machine will update data automatically.<br>

  
   App can access data in two ways:<br>
   i. Event basis: App needs data when only when new data is available.<br>
      Call "COMM_New_Packet_Available()" function, returns 1 if new data is available otherwise returns 0.<br>
      Check total number of nodes by calling "DataHandler_Total_Devices_Get()" function.<br>
      Get data by calling parameter functions with proper arguments.<br>
   ii. Data can be accessed directly (no need to call "COMM_New_Packet_Available()"),<br>
       as state machine updates latest data by each node addressess to internal buffers.<br>
