#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "tim.h"
#define SERVO_ANGLE_CALC(x) ((int)((2000.0f * (x)) / 300.0f)) // 角度转换为编码器值的系数
#define SERVO_BACK_ANGLE 65.0f
#define SERVO_LOAD_ANGLE -50.0f  
#define SERVO_SHOOT_ANGLE -110.0f
#define SERVO_RESET_CRR 1500  //舵机中值即所谓的0度位置
static DJIMotorInstance *Timing_belt_l, *Timing_belt_r, *stroke;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; 
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; 

static float hibernate_time = 0, dead_time = 0;

static double belts_Bottom =0;//同步带在最低端的位置
static double belts_location =0;
static double stroke_location = 0;

static int belts_step = 50;
static int stroke_step = 30;

#define Belt_time_Load 5.0f//同步带运动至最底端的时间
#define Belt_time_Back 5.0f
#define Rod_time_Load 0.5f//四连杆装填时间
#define Rod_time_Back 0.5f//发射镖体到回收四连杆的时间

uint8_t shoot_flag[4]={0};//记录镖的发射
void ShootInit()
{
    //同步带
    Motor_Init_Config_s Timing_belt_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 20, // 10
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Integral_Limit | PID_ErrorHandle,
                .MaxOut = 10000,//可以考虑给小
            },
            .speed_PID = {
                .Kp = 5, // 20
                .Ki = 0.1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    Timing_belt_config.can_init_config.tx_id = 4,
    Timing_belt_l = DJIMotorInit(&Timing_belt_config);

    Timing_belt_config.can_init_config.tx_id = 2;
    Timing_belt_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    Timing_belt_r = DJIMotorInit(&Timing_belt_config);

    // 冲程
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 150, // 10
                .Ki = 5,
                .Kd = 0,
                .MaxOut = 20000,
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 25, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit| PID_ErrorHandle,
                .IntegralLimit = 10000,
                .MaxOut = 20000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,  //
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M2006 
    };
    stroke = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/*机器人发射机构控制核心任务*/
void ShootTask()
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    //shoot_mode相当于总开关（急停作用）lanuch_mode相当于发射的细分控制
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(Timing_belt_l);
        DJIMotorStop(Timing_belt_r);
        DJIMotorStop(stroke);
    }

    else
    {
        DJIMotorEnable(Timing_belt_l);
        DJIMotorEnable(Timing_belt_r);
        DJIMotorEnable(stroke);
    }

    if (shoot_cmd_recv.Launch_mode == Launch_ON)//只有当遥控器右摇杆顶到最上侧或最下侧时同步带才动
    {
        switch (shoot_cmd_recv.dart_speed)
        {
        case Outpost:
            belts_location += belts_step;
            DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
            DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        case Base:
            belts_location -= belts_step;
            DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
            DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        default:
            DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
            DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        }
    }
    else 
    {   //同步带不动
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_location);
        DJIMotorSetRef(Timing_belt_r, belts_location);
    }

    //调试部分，控制扳机的位置
    if(shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Base){//只有当遥控器右摇杆顶到最左侧或最右侧时冲程才动
        DJIMotorSetRef(stroke, stroke_location);
        stroke_location+=stroke_step;
    }   
    if(shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Outpost)
    {
        DJIMotorSetRef(stroke, stroke_location);
        stroke_location-=stroke_step;
    }

    else if(shoot_cmd_recv.speed_adjust == speed_adjust_off)//冲程不动
    {
        DJIMotorSetRef(stroke, stroke_location);
        stroke_location+=0;
    }

    
    switch (shoot_cmd_recv.Dart_Num)
    {
    case 1:
        if(shoot_flag[0]==1){//已经执行过一次了，避免重复执行
            break;
        }
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_Bottom);
        DJIMotorSetRef(Timing_belt_r, belts_Bottom);//同步带到最底端
        DWT_Delay(Belt_time_Load);
        
        DJIMotorSetRef(Timing_belt_l, 0);
        DJIMotorSetRef(Timing_belt_r, 0);
        DWT_Delay(Belt_time_Back);

        //扳机回扣发射,装填部分回收
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,700);
        DWT_Delay(Rod_time_Back);//延时确保飞镖完全发射出去，再升回四连杆,避免机械干涉
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);//四连杆装填

        shoot_flag[0]==1;
        break;
    case 2:
        if(shoot_flag[1]==1){//已经执行过一次了，避免重复执行
            break;
        }
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_Bottom);
        DJIMotorSetRef(Timing_belt_r, belts_Bottom);//同步带到最底端
        DWT_Delay(Belt_time_Load);
        
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);//四连杆装填
        DWT_Delay(Rod_time_Load);
        
        DJIMotorSetRef(Timing_belt_l, 0);
        DJIMotorSetRef(Timing_belt_r, 0);
        DWT_Delay(Belt_time_Back);

        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,700);
        DWT_Delay(Rod_time_Back);//延时确保飞镖完全发射出去，再升回四连杆，避免机械干涉
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);//四连杆装填
        
        shoot_flag[1]==1;
        break;
    case 3:
        if(shoot_flag[2]==1){//已经执行过一次了，避免重复执行
            break;
        }
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_Bottom);
        DJIMotorSetRef(Timing_belt_r, belts_Bottom);//同步带到最底端
        DWT_Delay(Belt_time_Load);
        
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);//四连杆装填
        DWT_Delay(Rod_time_Load);
        
        DJIMotorSetRef(Timing_belt_l, 0);
        DJIMotorSetRef(Timing_belt_r, 0);
        DWT_Delay(Belt_time_Back);

        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,700);
        DWT_Delay(Rod_time_Back);//延时确保飞镖完全发射出去，再升回四连杆
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);//四连杆装填
        
        shoot_flag[3]==1;
        break;
    case 4:
        if(shoot_flag[3]==1){//已经执行过一次了，避免重复执行
            break;
        }
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_Bottom);
        DJIMotorSetRef(Timing_belt_r, belts_Bottom);//同步带到最底端
        DWT_Delay(Belt_time_Load);
        
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_LOAD_ANGLE)+SERVO_RESET_CRR);//四连杆装填
        DWT_Delay(Rod_time_Load);
        
        DJIMotorSetRef(Timing_belt_l, 0);
        DJIMotorSetRef(Timing_belt_r, 0);
        DWT_Delay(Belt_time_Back);

        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,700);
        DWT_Delay(Rod_time_Back);//延时确保飞镖完全发射出去，再升回四连杆
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,-SERVO_ANGLE_CALC(SERVO_BACK_ANGLE)+SERVO_RESET_CRR);//四连杆装填

        DJIMotorStop(Timing_belt_l);
        DJIMotorStop(Timing_belt_r);
        DJIMotorStop(stroke);
        
        shoot_flag[3]==1;
        break;        
    
    default:
        break;
    }
    

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}