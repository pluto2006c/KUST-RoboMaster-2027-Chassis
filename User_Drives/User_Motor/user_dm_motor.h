#ifndef USER_DM_MOTOR_H
#define USER_DM_MOTOR_H
#include "main.h"
#ifdef HAL_CAN_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "user_motor.h"
#include "../../Core/Inc/bsp_config.h"
#include "../../User_Algorithm/User_Controller/user_controller.h"
#include "../user_can.h"

/* 宏定义 --------------------------------------------------------------------*/
/* 控制帧 ID 偏移 (帧 ID = 偏移 + CAN ID) */
#define DM_MOTOR_CTRL_MIT_OFFSET        (0x000)
#define DM_MOTOR_CTRL_POS_VEL_OFFSET    (0x100)
#define DM_MOTOR_CTRL_VEL_OFFSET        (0x200)
#define DM_MOTOR_CTRL_FORCE_POS_OFFSET  (0x300)

/* 参数寄存器帧 ID */
#define DM_MOTOR_REG_FRAME_ID           (0x7FF)

/* 参数寄存器 ID */
#define DM_REG_CTRL_MODE                (10)   /* 控制模式 */
#define DM_REG_CAN_BR                   (35)   /* CAN 波特率 */

/* 控制模式寄存器值 (写入 DM_REG_CTRL_MODE) */
#define DM_REG_MODE_MIT                 (1)
#define DM_REG_MODE_POS_VEL             (2)
#define DM_REG_MODE_VEL                 (3)
#define DM_REG_MODE_FORCE_POS           (4)

/* MIT 模式默认映射范围 需与电机调试助手"控制幅值"页面的设置保持一致
   否则控制命令会发生等比例缩放 */
#define DM_MOTOR_P_MAX_DEFAULT          (12.5f)  /* 位置映射范围 rad */
#define DM_MOTOR_V_MAX_DEFAULT          (30.0f)  /* 速度映射范围 rad/s */
#define DM_MOTOR_T_MAX_DEFAULT          (10.0f)  /* 力矩映射范围 Nm */
#define DM_MOTOR_KP_MAX                 (500.0f) /* Kp 上限 */
#define DM_MOTOR_KD_MAX                 (5.0f)   /* Kd 上限 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 达妙电机控制模式
*/
typedef enum {
    /* 外部控制器输出力矩 (MIT 模式 仿 DJI GM6020) 控制器输出为 mA 电机只执行力矩 */
    DM_Rotor_angle,    /* 外置位置环 单位：度 控制器 Calculate(角度°, 转速rpm) */
    DM_Rotor_speed,    /* 外置速度环 单位：RPM 控制器 Calculate(转速rpm, 0) */
    DM_Torque,         /* 开环力矩 单位：mA MIT kp=0 kd=0 直接给力矩 */
    /* 电机内置控制律 控制器可设为 NULL */
    DM_Pos_Vel,        /* 位置-速度-电流串级 单位：度 */
    DM_Vel,            /* 速度-电流串级 单位：RPM */
    DM_Force_Pos,      /* 力位混控模式 单位：度 位置速度模式基础上限制输出扭矩 */
} DM_Control_Mode;

/**
* @brief 达妙电机驱动结构体
*/
typedef struct {
    MOTOR_DRIVES_INTERFACE_FUNC
    CAN_DRIVES *can;                   /* CAN 总线驱动结构体指针 */
    DM_Control_Mode control_mode;      /* 控制模式 */
    uint8_t can_id;                    /* 电机 CAN ID (0 ~ 15) */
    uint16_t ctrl_id;                  /* 控制帧 ID */
    uint16_t fdb_id;                   /* 反馈帧 ID (Master ID) */
    float target;                      /* 目标值 */
    /* MIT 模式参数 (DM_Rotor_angle / DM_Rotor_speed / DM_Torque) */
    float kp;                          /* MIT 位置比例系数 [0, 500] 外置环建议 0 */
    float kd;                          /* MIT 位置微分系数 [0, 5] 可作硬件阻尼 */
    float v_ff;                        /* MIT 速度前馈 rad/s */
    float t_ff;                        /* MIT 力矩前馈 Nm 无外部控制器时使用 */
    /* 位置速度 / 力位混控模式参数 */
    float v_limit;                     /* 位置模式最大速度 rad/s */
    float i_limit;                     /* 力位混控模式电流限定标幺值 [0, 1] */
    /* MIT 映射范围 需与电机调试助手设置一致 */
    float p_max;                       /* 位置映射范围 rad */
    float v_max;                       /* 速度映射范围 rad/s */
    float t_max;                       /* 力矩映射范围 Nm */
    float kt;                          /* 力矩常数 Nm/A DM-J8009P-2EC 额定 20Nm/20A = 1 */
    /* 反馈数据 */
    volatile uint8_t err;              /* 错误状态 0=失能 1=使能 8~E=故障 */
    float pos;                         /* 单圈绝对位置 rad [-π, π] */
    float vel;                         /* 输出轴转速 rad/s */
    float torque;                      /* 输出轴力矩 Nm */
    float t_mos;                       /* 驱动 MOS 平均温度 ℃ */
    float t_rotor;                     /* 电机线圈平均温度 ℃ */
    float total_angle;                 /* 多圈角度 rad */
    float last_pos;                    /* 上次单圈绝对位置 rad */
    volatile float angle_offset;       /* 零点偏移量 单位:度 上电零点=单圈绝对角+该偏移 */
    volatile uint8_t angle_inited;     /* 首帧反馈已建立多圈零点 */
    /* 参数寄存器应答 (按载荷识别 不依赖帧 ID) */
    volatile uint8_t reg_reply_valid;  /* 收到参数应答标志 */
    volatile uint8_t reg_reply_cmd;    /* 0x33=读 0x55=写 0xAA=保存 */
    volatile uint8_t reg_reply_rid;    /* 应答寄存器 ID */
    volatile uint32_t reg_reply_val;   /* 应答值 uint32 或 float 位模式 */
    /* 命令帧序列 (非阻塞 由 DM_Motor_Execute 按节拍推进) */
    volatile uint8_t seq;              /* 进行中的帧序列 0=空闲 */
    volatile uint8_t seq_step;         /* 序列内帧序号 */
    volatile uint8_t seq_gap;          /* 帧间隔分频 */
    CONTROLLER_INTERFACE* controller;  /* 外部控制器 仿 DJI GM6020 用法 输出为 mA */
} DM_MOTOR_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void DM_Motor_Init(DM_MOTOR_DRIVES *motor, CAN_DRIVES *can, uint8_t can_id, uint16_t master_id,
                   float angle_offset, DM_Control_Mode mode, CONTROLLER_INTERFACE *controller);

void DM_Motor_Execute(const CAN_DRIVES *can);

void DM_Motor_Enable(DM_MOTOR_DRIVES *motor);
void DM_Motor_Disable(DM_MOTOR_DRIVES *motor);
void DM_Motor_SetZero(DM_MOTOR_DRIVES *motor);
void DM_Motor_SetMode(DM_MOTOR_DRIVES *motor, DM_Control_Mode mode);
void DM_Motor_WriteReg(DM_MOTOR_DRIVES *motor, uint8_t reg_id, uint32_t value);
void DM_Motor_ReadReg(DM_MOTOR_DRIVES *motor, uint8_t reg_id);
void DM_Motor_SaveFlash(DM_MOTOR_DRIVES *motor);

/* 接口函数声明 --------------------------------------------------------------*/
void  DM_Motor_Set_State(void *motor, float value);
float DM_Motor_Get_Speed(void *motor);
float DM_Motor_Get_Angle(void *motor);
float DM_Motor_Get_Current(void *motor);

#endif /* HAL_CAN_MODULE_ENABLED */
#endif // USER_DM_MOTOR_H
