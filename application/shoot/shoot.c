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
            //如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 10, // 10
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

            .outer_loop_type = ANGLE_LOOP,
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
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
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
            .outer_loop_type = ANGLE_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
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

    if(shoot_cmd_recv.reset_state == reset)
    {
        if(Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType != PID_MOTOR_BLOCKED_ERROR && Timing_belt_r->motor_controller.angle_PID.ERRORHandler.ERRORType != PID_MOTOR_BLOCKED_ERROR){
        
            belts_location -= 5;
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
        }
        else if(Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR && Timing_belt_r->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR){
            DJIMotorStop(Timing_belt_l);
            DJIMotorStop(Timing_belt_r);
            Timing_belt_l->motor_controller.angle_PID.ERRORHandler.ERRORType == PID_ERROR_NONE;
        }
    }
    // // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    // switch (shoot_cmd_recv.load_mode)
    // {
    // // 停止拨盘
    // case LOAD_STOP:
    //     DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
    //     DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
    //     break;
    // // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    // case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
    //     DJIMotorOuterLoop(loader, ANGLE_LOOP);                                              // 切换到角度环
    //     DJIMotorSetRef(loader, loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE); // 控制量增加一发弹丸的角度
    //     hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
    //     dead_time = 150;                                                                    // 完成1发弹丸发射的时间
    //     break;
    // // 三连发,如果不需要后续可能删除
    // case LOAD_3_BULLET:
    //     DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
    //     DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE); // 增加3发
    //     hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
    //     dead_time = 300;                                                                        // 完成3发弹丸发射的时间
    //     break;
    // // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    // case LOAD_BURSTFIRE:
    //     DJIMotorOuterLoop(loader, SPEED_LOOP);
    //     DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
    //     // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
    //     break;
    // // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // // 也有可能需要从switch-case中独立出来
    // case LOAD_REVERSE:
    //     DJIMotorOuterLoop(loader, SPEED_LOOP);
    //     // ...
    //     break;
    // default:
    //     while (1)
    //         ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    // }

    if (shoot_cmd_recv.Launch_mode == Launch_ON)
    {
        switch (shoot_cmd_recv.dart_speed)
        {
        case Outpost:
            belts_location -= 50;
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        case Base:
            belts_location += 50;
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        default:
            DJIMotorSetRef(Timing_belt_l, belts_location);
            DJIMotorSetRef(Timing_belt_r, belts_location);
            break;
        }
    }
    else 
    {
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