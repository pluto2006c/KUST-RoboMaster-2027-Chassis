#ifndef OMNI_CHASSIS_H
#define OMNI_CHASSIS_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Motor/user_motor.h"

/* 常量定义 ------------------------------------------------------------------*/


/* 类型定义 ------------------------------------------------------------------*/

/**
* @brief 单个全向轮状态
*/
typedef struct {
    MOTOR_INTERFACE* wheel_motor;  /* 驱动轮电机 */
    float drive_speed_current;     /* 驱动轮当前速度 m/s */
    float drive_speed_target;      /* 驱动轮目标速度 m/s */
} OmniWheel;

/**
* @brief 全向轮底盘状态
*/
typedef struct {
    float vx_target;               /* 目标横向速度 m/s +x 右 */
    float vy_target;               /* 目标纵向速度 m/s +y 前 */
    float omega_target;            /* 目标旋转角速度 rad/s 逆时针为正 */
    float vx_current;              /* 当前横向速度 m/s +x 右 */
    float vy_current;              /* 当前纵向速度 m/s +y 前 */
    float omega_current;           /* 当前旋转角速度 rad/s 逆时针为正 */
    float wheelbase_radius;        /* 轮子到底盘中心的距离 m */
    float wheel_radius;            /* 轮子半径 m */
    float ratio;                   /* 轮电机减速比 电机转速/轮转速 */
    OmniWheel wheel_fl;            /* 左前轮 */
    OmniWheel wheel_fr;            /* 右前轮 */
    OmniWheel wheel_rl;            /* 左后轮 */
    OmniWheel wheel_rr;            /* 右后轮 */
} OmniChassisState;

/* 函数声明 ------------------------------------------------------------------*/
void OmniChassis_Init(OmniChassisState* chassis, float wheelbase_radius, float wheel_radius, float ratio,
    MOTOR_INTERFACE* fl_wheel,  MOTOR_INTERFACE* fr_wheel,  MOTOR_INTERFACE* rl_wheel,  MOTOR_INTERFACE* rr_wheel);

void OmniChassis_Kinematics(OmniChassisState* chassis, float vx, float vy, float omega);
void OmniChassis_Set_Motor_Target(OmniChassisState* chassis);
void OmniChassis_InverseKinematics(OmniChassisState* chassis);

#endif //OMNI_CHASSIS_H
