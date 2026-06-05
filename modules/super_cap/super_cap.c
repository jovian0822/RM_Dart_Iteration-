#include "super_cap.h"
#include "memory.h"
#include "stdlib.h"
#include "can.h"
CANInstance *super_cap_can_ins;
SuperCap_Msg_s super_cap_msg;
float referee_power_limit=45.0;
void SuperCapRxCallback()
{
    super_cap_msg.cap_vol = (uint16_t)(super_cap_can_ins->rx_buff[0] << 8 | super_cap_can_ins->rx_buff[1])/1000.0;
    super_cap_msg.power_in = (uint16_t)(super_cap_can_ins->rx_buff[2] << 8 | super_cap_can_ins->rx_buff[3])/1000.0;
    super_cap_msg.power_chassis = (uint16_t)(super_cap_can_ins->rx_buff[4] << 8 | super_cap_can_ins->rx_buff[5])/1000.0;
}


void SuperCapInit(){
    
    CAN_Init_Config_s can_config = {
        .can_handle = &hcan1,
        .tx_id = 0x85,
        .rx_id = 0x31,
        .can_module_callback = SuperCapRxCallback,
    };
    super_cap_can_ins = CANRegister(&can_config);

}


void SuperCapSend(uint8_t data)
{
    memcpy(super_cap_can_ins->tx_buff, 0, 8);
    super_cap_can_ins->tx_buff[0]=data;
    CANTransmit(super_cap_can_ins,1);
}

