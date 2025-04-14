// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 整体工作状态

void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // CANComm_Init_Config_s comm_conf = {
    //     .can_config = {
    //         .can_handle = &hcan1,
    //         .tx_id = 0x312,
    //         .rx_id = 0x311,
    //     },
    //     .recv_data_len = sizeof(Chassis_Upload_Data_s),
    //     .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    // };
    // cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.yaw = 0;
    gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    shoot_cmd_send.reset_state = no_reset;
    shoot_cmd_send.Launch_mode = Launch_OFF;

    robot_state = ROBOT_READY;
}

static void vision_task(){
    if(vision_recv_data->pitch == 1)
    {   
        gimbal_cmd_send.yaw -= 3*vision_recv_data->yaw;
    }
}

static void RemoteControlSet()
{
    if (switch_is_mid(rc_data[TEMP].rc.switch_right)) 
    {
        shoot_cmd_send.reset_state = no_reset;
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_4,1500);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_3,1500);
    }

    else if (switch_is_down(rc_data[TEMP].rc.switch_right)) 
    {
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_4,1000);
    }

    else if (switch_is_up(rc_data[TEMP].rc.switch_right)) 
    {
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_3,1000);
    }    

    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) 
    {
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,2400);
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,2400);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,600);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,600);
    }
    
    if (switch_is_down(rc_data[TEMP].rc.switch_left)/* || vision_recv_data->target_state == NO_TARGET*/)
    {
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,930);
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,930);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,2100);
        __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,2100);
    }

    if (rc_data[TEMP].rc.dial < -100)
    {

    }

    if (rc_data[TEMP].rc.dial < -500){

    }

    if(rc_data[TEMP].rc.rocker_l1>500)
    {
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,700);
    }
    
    if(rc_data[TEMP].rc.rocker_l1<-500)
    {
        __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,1500);
    }
    if(rc_data[TEMP].rc.rocker_l_>500)
    {
        gimbal_cmd_send.yaw +=1;
    }

    if(rc_data[TEMP].rc.rocker_l_<-500)
    {
        gimbal_cmd_send.yaw -=1;
    }

    if(rc_data[TEMP].rc.rocker_l_<500 && rc_data[TEMP].rc.rocker_l_>-500)
    {
        gimbal_cmd_send.yaw +=0;
    }
    if(rc_data[TEMP].rc.rocker_r1 > 500)
    {
        shoot_cmd_send.Launch_mode = Launch_ON;
        shoot_cmd_send.dart_speed = Base;
    }
    if(rc_data[TEMP].rc.rocker_r1<500 && rc_data[TEMP].rc.rocker_r1>-500)
    {
        shoot_cmd_send.Launch_mode = Launch_OFF;
    }
    if(rc_data[TEMP].rc.rocker_r1 < -500)
    {
        shoot_cmd_send.Launch_mode = Launch_ON;
        shoot_cmd_send.dart_speed = Outpost;
    }
    if(rc_data[TEMP].rc.rocker_r_ > 500)
    {
        shoot_cmd_send.speed_adjust = speed_adjust_on;
        shoot_cmd_send.dart_speed = Base;
    }
    if(rc_data[TEMP].rc.rocker_r_ < -500)
    {
        shoot_cmd_send.speed_adjust = speed_adjust_on;
        shoot_cmd_send.dart_speed = Outpost;
    }

    if(rc_data[TEMP].rc.rocker_r_ < 500 && rc_data[TEMP].rc.rocker_r_ > -500)
    {
        shoot_cmd_send.speed_adjust = speed_adjust_off;
    }
}

static void EmergencyHandler()
{
    //注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP)
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.Launch_mode = Launch_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    if (rc_data[TEMP].rc.dial < -300)
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    // CalcOffsetAngle();
    RemoteControlSet();
    vision_task();
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
