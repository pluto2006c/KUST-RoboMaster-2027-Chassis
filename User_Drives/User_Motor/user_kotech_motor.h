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
/* KOTECH (瓴控 LK-TECH LK 系列) MG4010E-i10 CAN 协议
   来源: 《CAN PROTOCOL V2.35》(上海瓴控科技) + 官方同系列例程
   (github.com/MeowRobotics/USB2CAN-Demo-LKmotor, MG6012-i8v3) + 真机抓包核对

   帧标识符 0x140 + ID (1~32) 应答帧同标识符 (手册)。实测本电机应答 0x141 ⇒ 协议 ID = 1。

   命令帧 data[0] = 命令字节 (每条命令均有 1 帧应答):
     0x80 失能 (Motor OFF) 上电默认 Motor ON 该指令清除电机圈数和控制指令
     0x88 使能 (Motor ON) Init 末尾自动连发使能
     0x81 停止 (Motor STOP) 停止运动 不清除状态 再次发送控制指令可恢复
     0x19 设零点 写 ROM 重新上电后生效 频繁写入影响芯片寿命
     0x9C 读状态 (回状态帧 无力矩)
     0xA1 转矩控制: [4:5] = 转矩电流 int16 小端 有效范围 ±2048
       MG 系列 ±2048 ↔ ±33A    MF 系列 ±2048 ↔ ±16.5A (MG4010E-i10 为 MG 系列)
   其余模式 0xA2 速度 (0.01dps/LSB) / 0xA3 0xA4 多圈位置 / 0xA5 0xA6 单圈位置 /
   0xA7 0xA8 增量位置 (角度均 0.01°/LSB 输入为电机侧角度; 本驱动用外置 PID 故只用 0xA1)

   状态回复帧 (对 0x9C / 0xA1 的应答 例程实测 1:1):
     [0]   回显命令字节 (0x9C 或 0xA1)
     [1]   温度 int8 1 ℃/LSB
     [2:3] 转矩电流 int16 小端 ±2048 ↔ ±33A (MG 系列 采样值)
     [4:5] 转速 int16 小端 1 dps/LSB (电机侧)
     [6:7] 编码器 uint16 小端 18 位编码器取高 16 位 一圈 65536 计数 (输出轴 原始值 0 ~ 65535)
*/
#define KOTECH_CAN_ID_BASE           (0x140)   /* 控制帧标识符基址 0x140 + ID */
#define KOTECH_CMD_DISABLE           (0x80)    /* 电机失能 (Motor OFF) 清除圈数和控制指令 */
#define KOTECH_CMD_ENABLE            (0x88)    /* 电机使能 (Motor ON) */
#define KOTECH_CMD_STOP              (0x81)    /* 电机停止 不清除状态 */
#define KOTECH_CMD_SET_ZERO          (0x19)    /* 设零点写 ROM 重新上电后生效 */
#define KOTECH_CMD_READ_STATE        (0x9C)    /* 读取电机状态 无力矩 */
#define KOTECH_CMD_TORQUE            (0xA1)    /* 转矩闭环控制 */

#define KOTECH_ENCODER_RESOLUTION    (65536)   /* 编码器每圈计数 原始值 0 ~ 65535 */
#define KOTECH_GEAR_RATIO            (10.0f)   /* 内置减速箱 i10 */
#define KOTECH_IQ_CMD_LIMIT          (2048)    /* 转矩命令有效范围 ±2048 (手册 0xA1) */
#define KOTECH_IQ_FULL_SCALE_MA      (33000.0f)/* MG 系列 ±2048 ↔ ±33A (MF 系列 ±16.5A) */
#define KOTECH_IQ_LSB                (KOTECH_IQ_FULL_SCALE_MA / 2048.0f) /* 每 LSB mA */

#define KOTECH_RPM_TO_DPS            (6.0f)    /* rpm -> dps：1 rpm = 6 °/s */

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
    uint8_t id;                           /* 电机 ID (帧 ID = 0x140 + id) */
    uint16_t ctrl_id;                     /* 控制帧标识符 */
    uint16_t fdb_id;                      /* 反馈帧标识符 (与 ctrl_id 相同) */
    CONTROLLER_INTERFACE *controller;     /* 外置控制器 闭环模式下必须提供 */
    volatile float target;                /* 目标值 开环模式单位：mA */
    volatile float angle_offset;          /* 零点偏移量 单位：度 */
    volatile uint8_t encoder_synced;      /* 编码器是否已完成首次同步 */
    volatile uint16_t output_angle;       /* 编码器位置原始值 0 ~ 65535 */
    volatile int32_t total_angle;         /* 多圈角度 单位：编码器计数 */
    volatile int16_t output_speed;        /* 电机转速 单位：dps (电机侧) */
    volatile int16_t torque_current;      /* 转矩电流原始值 */
    volatile int8_t temperature;          /* 温度 单位：摄氏度 */
    volatile uint8_t status;              /* 回显命令字节 0x9C/0xA1 为有效状态帧 */
} KOTECH_MOTOR_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void KOTECH_Motor_Init(KOTECH_MOTOR_DRIVES *user_motor, CAN_DRIVES* user_can, uint8_t id, float angle_offset,
                       Kotech_Motor_Type motor_type, Kotech_Control_Mode mode, CONTROLLER_INTERFACE* controller);
void KOTECH_Motor_Execute(const CAN_DRIVES *user_can);

/* 接口函数声明 --------------------------------------------------------------*/
void KOTECH_Motor_Set_State(void *motor, float value);
float KOTECH_Motor_Get_Speed(void *motor);
float KOTECH_Motor_Get_Angle(void *motor);
float KOTECH_Motor_Get_Current(void *motor);

/* 扩展函数声明 --------------------------------------------------------------*/
void KOTECH_Motor_Enable(const KOTECH_MOTOR_DRIVES *user_motor);
void KOTECH_Motor_Disable(const KOTECH_MOTOR_DRIVES *user_motor);
void KOTECH_Motor_Stop(const KOTECH_MOTOR_DRIVES *user_motor);
void KOTECH_Motor_ReadState(const KOTECH_MOTOR_DRIVES *user_motor);

#endif /* HAL_CAN_MODULE_ENABLED */
#endif // USER_KOTECH_MOTOR_H
