#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "tim.h"
#include "cmsis_os.h"
#define SERVO_ANGLE_CALC(x) ((int)((2000.0f * (x)) / 300.0f)) // 角度转换为编码器值的系数
#define SERVO_BACK_ANGLE -30.0f
#define SERVO_LOAD_ANGLE 150.0f
#define SERVO_RESET_CRR 1500

// 四连杆四个舵机一次性设到某角度(1/3正向,2/4反向)
#define SERVO_4BAR_SET(angle) do{ \
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1,  SERVO_ANGLE_CALC(angle) + SERVO_RESET_CRR); \
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,  SERVO_ANGLE_CALC(angle) + SERVO_RESET_CRR); \
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, -SERVO_ANGLE_CALC(angle) + SERVO_RESET_CRR); \
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, -SERVO_ANGLE_CALC(angle) + SERVO_RESET_CRR); \
}while(0)
// 扳机舵机(htim8 ch1):1500回扣,700释放
#define TRIGGER_SET(crr) __HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1, (crr))

static DJIMotorInstance *Timing_belt_l, *Timing_belt_r, *stroke;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; 
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; 

static float hibernate_time = 0, dead_time = 0;

static float belts_Bottom =-30000.f;//同步带在最低端的位置!!!!!!!!这个值可能需要改，ozone看是-30000
static float belts_Half =-19000.f;
static float belts_location =0.f;//同步带在最顶端的位置!!!!!!!!!这个值可能需要改
static float stroke_location = 0.f;

static int belts_step = 50;
static int stroke_step = 30;

// ===== 非阻塞装填状态机相关 =====
static uint8_t  load_step   = 0;    // 当前装填子步骤
static uint32_t step_start  = 0;    // 当前步骤开始时刻(ms)
static uint32_t last_tick   = 0;    // 上一周期时刻,急停暂停计时用
static float    belt_target = 0.f;  // 同步带当前目标位置(急停后据此恢复)

#define Belt_time_Load 10000.0f//同步带运动至最底端的时间
#define Belt_time_Back 10000.0f
#define Belt_time_Half 6000.0f//同步带运动到半路位置的时间
#define Rod_time_Load 1000.0f//四连杆装填时间
#define Rod_time_Back 1000.0f//回收四连杆时间
#define Launch_time 1000.0f//飞镖发射时间（应该可以改短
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
                .MaxOut = 10000,//如果想加速可以给到12000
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
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    Timing_belt_config.can_init_config.tx_id = 4,
    Timing_belt_l = DJIMotorInit(&Timing_belt_config);

    Timing_belt_config.can_init_config.tx_id = 2;
    Timing_belt_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Timing_belt_r = DJIMotorInit(&Timing_belt_config);

    // 冲程
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 26, // 10
                .Ki = 0.1,
                .Kd = 0.01,
                .MaxOut = 20000,
            },
            .speed_PID = {
                .Kp = 3, // 10
                .Ki = 1, // 1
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
        .motor_type = M3508
    };
    stroke = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/**
 * @brief 非阻塞装填状态机:每个 ShootTask 周期(5ms)只推进一步,绝不调用 osDelay。
 *        这样每个周期都会回到 RobotCMDTask 读一次急停拨轮,半路才能停得下来。
 * @return 1=正处于自动装填流程(此时禁止手动点动同步带);0=空闲
 */
static uint8_t RunLoadSequence(uint32_t now)
{
    uint8_t dart = shoot_cmd_recv.Dart_Num;
    if (dart < 1 || dart > 4)      return 0; // 无装填任务
    if (shoot_flag[dart - 1] == 1) return 0; // 该发已装填完成

    switch (dart)
    {
    case 1: // 第一发:回收四连杆 -> 同步带到底 -> 回原位 -> 扳机释放发射
        switch (load_step)
        {
        case 0:
            SERVO_4BAR_SET(SERVO_BACK_ANGLE);        // 先回收四连杆避免干涉
            DJIMotorEnable(Timing_belt_l);
            DJIMotorEnable(Timing_belt_r);
            DJIMotorEnable(stroke);
            TRIGGER_SET(1500);                        // 扳机回扣
            belt_target = belts_Bottom;               // 同步带去最底端
            step_start = now; load_step = 1;
            break;
        case 1:
            if (now - step_start >= (uint32_t)Belt_time_Load) {
                belt_target = 0;                      // 同步带回原位
                step_start = now; load_step = 2;
            }
            break;
        case 2:
            if (now - step_start >= (uint32_t)Belt_time_Back) {
                TRIGGER_SET(700);                     // 扳机释放发射飞镖
                shoot_flag[0] = 1; load_step = 0;
            }
            break;
        }
        break;

    case 2: // 第二发
        switch (load_step)
        {
        case 0:
            belt_target = belts_Bottom;
            step_start = now; load_step = 1;
            break;
        case 1:
            if (now - step_start >= (uint32_t)Belt_time_Load) {
                SERVO_4BAR_SET(SERVO_LOAD_ANGLE);     // 四连杆装填第二发
                step_start = now; load_step = 2;
            }
            break;
        case 2:
            if (now - step_start >= (uint32_t)Rod_time_Load) {
                TRIGGER_SET(1500);                    // 扳机回扣
                belt_target = 0;                      // 同步带回原位
                step_start = now; load_step = 3;
            }
            break;
        case 3:
            if (now - step_start >= (uint32_t)Belt_time_Back) {
                TRIGGER_SET(700);                     // 扳机释放发射
                step_start = now; load_step = 4;
            }
            break;
        case 4:
            if (now - step_start >= (uint32_t)Launch_time) {
                SERVO_4BAR_SET(SERVO_BACK_ANGLE);     // 四连杆收回
                step_start = now; load_step = 5;
            }
            break;
        case 5:
            if (now - step_start >= (uint32_t)Rod_time_Back) {
                shoot_flag[1] = 1; load_step = 0;
            }
            break;
        }
        break;

    case 3:
    case 4: // 第三、四发流程相同
        switch (load_step)
        {
        case 0:
            TRIGGER_SET(700);                         // 扳机释放
            belt_target = belts_Bottom;
            step_start = now; load_step = 1;
            break;
        case 1:
            if (now - step_start >= (uint32_t)Belt_time_Load) {
                SERVO_4BAR_SET(SERVO_LOAD_ANGLE);
                step_start = now; load_step = 2;
            }
            break;
        case 2:
            if (now - step_start >= (uint32_t)Rod_time_Load) {
                TRIGGER_SET(1500);                    // 扳机回扣
                belt_target = 0;
                step_start = now; load_step = 3;
            }
            break;
        case 3:
            if (now - step_start >= (uint32_t)Belt_time_Back) {
                TRIGGER_SET(700);                     // 扳机释放发射
                step_start = now; load_step = 4;
            }
            break;
        case 4:
            if (now - step_start >= (uint32_t)Launch_time) {
                SERVO_4BAR_SET(SERVO_BACK_ANGLE);     // 四连杆收回
                step_start = now; load_step = 5;
            }
            break;
        case 5:
            if (now - step_start >= (uint32_t)Rod_time_Back) {
                shoot_flag[dart - 1] = 1; load_step = 0;
            }
            break;
        }
        break;
    }

    // 每周期持续下发同步带目标:急停时该目标被改写为当前位置,解除后据此自动恢复
    DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
    DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
    DJIMotorSetRef(Timing_belt_l, belt_target);
    DJIMotorSetRef(Timing_belt_r, belt_target);
    return 1;
}

/*机器人发射机构控制核心任务*/
void ShootTask()
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    uint32_t now = HAL_GetTick();
    if (last_tick == 0) last_tick = now;

    /* ========== 急停最高优先级:同步带/冲程锁当前位置,不断力不滑落 ========== */
    if (shoot_cmd_recv.e_stop)
    {
        DJIMotorEnable(Timing_belt_l);
        DJIMotorEnable(Timing_belt_r);
        DJIMotorEnable(stroke);
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, Timing_belt_l->measure.total_angle); // 目标=当前实际角度,原位顶住
        DJIMotorSetRef(Timing_belt_r, Timing_belt_r->measure.total_angle);
        DJIMotorSetRef(stroke,        stroke->measure.total_angle);
        step_start += (now - last_tick);  // 冻结装填计时:解除后从原步骤剩余时间继续
        last_tick = now;
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
        return;
    }
    last_tick = now;

    /* ========== 总开关(急停以外的关闭) ========== */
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

    /* ========== 自动装填(非阻塞状态机) ========== */
    uint8_t loading = RunLoadSequence(now);

    /* ========== 手动调试:同步带点动(装填进行中禁止,避免抢占目标) ========== */
    if (!loading)
    {
        if (shoot_cmd_recv.Launch_mode == Launch_ON) // 右摇杆顶到上/下时同步带才动
        {
            if (shoot_cmd_recv.dart_speed == Outpost)   belts_location += belts_step;
            else if (shoot_cmd_recv.dart_speed == Base) belts_location -= belts_step;
        }
        DJIMotorOuterLoop(Timing_belt_l, ANGLE_LOOP);
        DJIMotorOuterLoop(Timing_belt_r, ANGLE_LOOP);
        DJIMotorSetRef(Timing_belt_l, belts_location);
        DJIMotorSetRef(Timing_belt_r, belts_location);
    }

    /* ========== 手动调试:冲程点动 ========== */
    if (shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Base) {
        DJIMotorSetRef(stroke, stroke_location);
        stroke_location += stroke_step;
    }
    else if (shoot_cmd_recv.speed_adjust == speed_adjust_on && shoot_cmd_recv.dart_speed == Outpost) {
        DJIMotorSetRef(stroke, stroke_location);
        stroke_location -= stroke_step;
    }
    else { // speed_adjust_off:冲程保持当前目标
        DJIMotorSetRef(stroke, stroke_location);
    }

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}