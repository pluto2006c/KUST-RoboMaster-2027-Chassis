#ifndef USER_KOTECH_MOTOR_H
#define USER_KOTECH_MOTOR_H
#include "main.h"
#ifdef HAL_CAN_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "user_motor.h"
#include "../../Core/Inc/bsp_config.h"
#include "../../User_Algorithm/User_Controller/user_controller.h"
#include "../user_can.h"

/* 宏定义 --------------------------------------------------------------------*/
/* KOTECH (瓴控 LingKong LK 系列) MG4010E-i10 CAN 协议
   来源: 用户手册《MG(40-50)电机用户手册》 + 官方同系列例程
   (github.com/MeowRobotics/USB2CAN-Demo-LKmotor, MG6012-i8v3) + 真机抓包核对

   帧 ID = KOTECH_CAN_ID_BASE + 电机 ID (收发同 ID)。实测本电机应答 0x141 ⇒ 协议 ID = 1。

   命令帧 data[0] = 命令字节:
     0x88 使能 (Motor ON, 上电默认 Motor OFF; Init 已自动连发使能)
     0x80 失能 (Motor OFF)
     0x19 设零点 (重新上电后生效)
     0x9C 读状态 (回状态帧 无力矩)
     0xA1 转矩控制: [4:5] = 转矩电流 int16 小端, 有效 ±2000, ±2048 ↔ ±16.5A
   其余模式 0xA2 速度 / 0xA3 多圈位置1 / 0xA4 多圈位置2 / 0xA5~0xA8 单圈/增量
   (输入为电机角度 需除以减速比; 本驱动用外置 PID 故只用 0xA1)

   状态回复帧 (对 0x9C / 0xA1 的应答 例程实测 1:1):
     [0]   回显命令字节 (0x9C 或 0xA1)
     [1]   温度 int8 单位 ℃
     [2:3] 转矩电流 int16 小端 ±2048 ↔ ±16.5A (采样值)
     [4:5] 转速 int16 小端 1 dps/LSB
     [6:7] 编码器 uint16 小端 65535 / 圈
*/
#define KOTECH_CAN_ID_BASE          (0x140)
#define KOTECH_CMD_ENABLE           (0x88)
#define KOTECH_CMD_DISABLE          (0x80)
#define KOTECH_CMD_SET_ZERO         (0x19)
#define KOTECH_CMD_READ_STATE       (0x9C)
#define KOTECH_CMD_TORQUE           (0xA1)

#define KOTECH_ENCODER_COUNT_MAX    (65535)   /* 编码器每圈计数 */
#define KOTECH_GEAR_RATIO           (10.0f)   /* 内置减速箱 i10 */
#define KOTECH_IQ_CMD_LIMIT         (2000)    /* 转矩命令有效范围 ±2000 */
#define KOTECH_IQ_FULL_SCALE_MA     (16500.0f)/* ±2048 ↔ ±16.5A (手册) */
#define KOTECH_IQ_LSB               (KOTECH_IQ_FULL_SCALE_MA / 2048.0f) /* 每 LSB mA */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 电机型号
*/
typedef enum {
    MG4010E_i10,     /* KOTECH MG4010E-i10 伺服关节电机 内置驱动 减速箱 双编码器 额定 2.5 N.m */
} Kotech_Motor_Type;

/**
* @brief 控制模式 (全部走 0xA1 转矩命令 外置控制器闭环)
*/
typedef enum {
    Kotech_Rotor_angle,      /* 多圈角度控制模式 单位：度 (外置 PID) */
    Kotech_Rotor_speed,      /* 输出轴转速控制模式 单位：RPM (外置 PID) */
    Kotech_Torque_current,   /* 转矩电流控制模式 单位：mA (外置 PID 电流环) */
    Kotech_OpenLoop_current, /* 开环电流控制模式 目标值单位：mA */
} Kotech_Control_Mode;

/**
* @brief KOTECH 电机驱动结构体
*/
typedef struct {
    MOTOR_DRIVES_INTERFACE_FUNC
    CAN_DRIVES *can;                      /* CAN 总线驱动结构体指针 */
    Kotech_Motor_Type motor_type;         /* 电机型号 */
    Kotech_Control_Mode control_mode;     /* 控制模式 */
    float target;                         /* 开环模式目标值 (mA) */
    uint8_t id;                           /* 电机 ID (协议 ID 帧 ID = 0x140 + id) */
    uint16_t ctrl_id;                     /* 控制帧 ID */
    uint16_t fdb_id;                      /* 反馈帧 ID (与 ctrl_id 相同) */
    uint16_t output_angle;                /* 编码器原始值 (0 ~ 65535) */
    volatile float angle_offset;         /* 零点偏移量 单位:度 上电零点=单圈绝对角+该偏移 */
    volatile uint8_t angle_inited;       /* 首帧反馈已建立多圈零点 */
    int32_t total_angle;                  /* 多圈角度 单位是编码器的脉冲数 */
    int16_t output_speed;                 /* 转速反馈 单位: dps */
    int16_t torque_current;               /* 转矩电流反馈 原始 LSB */
    int8_t temperate;                     /* 温度 单位: 摄氏度 */
    uint8_t status;                       /* 回显命令字节 0x9C/0xA1 为有效状态帧 */
    CONTROLLER_INTERFACE* controller;     /* PID 控制器 */
} KOTECH_MOTOR_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void KOTECH_Motor_Init(KOTECH_MOTOR_DRIVES *user_motor, CAN_DRIVES* user_can, uint8_t id, float angle_offset,
                       Kotech_Motor_Type motor_type, Kotech_Control_Mode mode, CONTROLLER_INTERFACE* controller);

void KOTECH_Motor_Execute(const CAN_DRIVES* user_can);
void KOTECH_Motor_Enable(const KOTECH_MOTOR_DRIVES *user_motor);
void KOTECH_Motor_Disable(const KOTECH_MOTOR_DRIVES *user_motor);
void KOTECH_Motor_ReadState(const KOTECH_MOTOR_DRIVES *user_motor);

/* 接口函数声明 --------------------------------------------------------------*/
void KOTECH_Motor_Set_State(void* motor, float value);
float KOTECH_Motor_Get_Speed(void* motor);
float KOTECH_Motor_Get_Angle(void* motor);
float KOTECH_Motor_Get_Current(void* motor);

#endif /* HAL_CAN_MODULE_ENABLED */
#endif // USER_KOTECH_MOTOR_H
