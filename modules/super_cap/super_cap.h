#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"
typedef struct
{
    float cap_vol; // 电容电压(最小8.5V,最大23V)
    float power_in; // 裁判系统的功率输入(电管供电)
    float power_chassis; // 底盘的输入功率
} SuperCap_Msg_s;


extern SuperCap_Msg_s super_cap_msg;//结构体全局，可以调用查看,前提是有初始化
extern float referee_power_limit;


void SuperCapInit();//初始化
void SuperCapSend(uint8_t data);//发送裁判功率上限
#endif // !SUPER_CAP_Hd
