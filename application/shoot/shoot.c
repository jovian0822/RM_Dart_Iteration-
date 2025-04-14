#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"

static DJIMotorInstance *Timing_belt_l, *Timing_belt_r, *stroke;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; 
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; 

static float hibernate_time = 0, dead_time = 0;

static double belts_location =0;
static int a = 0;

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
                .MaxOut = 10000,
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
                .Kp = 30, // 10
                .Ki = 10,
                .Kd = 0,
                .MaxOut = 10000,
            },
            .speed_PID = {
                .Kp = 5, // 10
                .Ki = 25, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit| PID_ErrorHandle,
                .IntegralLimit = 10000,
                .MaxOut = 10000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,  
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

    // if(shoot_cmd_recv.reset_state == reset)
    // {
    //     if(Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType != PID_MOTOR_BLOCKED_ERROR && Timing_belt_r->motor_controller.angle_PID.ERRORHandler.ERRORType != PID_MOTOR_BLOCKED_ERROR){
        
    //         belts_location -= 5;
    //         DJIMotorSetRef(Timing_belt_l, belts_location);
    //         DJIMotorSetRef(Timing_belt_r, belts_location);
    //     }
    //     else if(Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR && Timing_belt_r->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR){
    //         DJIMotorStop(Timing_belt_l);
    //         DJIMotorStop(Timing_belt_r);
    //         Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_ERROR_NONE;
    //     }
    // }

    if (shoot_cmd_recv.Launch_mode == Launch_ON)
    {
        switch (shoot_cmd_recv.dart_speed)
        {
        case Outpost:
            DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
            DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
            belts_location -= 50;
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        case Base:
            belts_location += 50;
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
    {   
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_location);
        DJIMotorSetRef(Timing_belt_r, belts_location);
    }
    if(shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Base)
    {
        DJIMotorSetRef(stroke, a);
        a+=50;
    }   
        if(shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Outpost)
    {
        DJIMotorSetRef(stroke, a);
        a-=50;
    }

    else if(shoot_cmd_recv.speed_adjust == speed_adjust_off)
    {
        DJIMotorSetRef(stroke, a);
        a+=0;
    }

    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {

    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        
    }

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}