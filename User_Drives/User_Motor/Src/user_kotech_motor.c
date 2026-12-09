#include "../../Core/Inc/bsp.h"
#ifdef HAL_CAN_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include <string.h>
#include "../user_kotech_motor.h"

/* 私有变量 ------------------------------------------------------------------*/
static KOTECH_MOTOR_DRIVES* motor_drives[KOTECH_MOTOR_NUM];
static uint8_t motor_num = 0;

/* 私有函数声明 --------------------------------------------------------------*/

static void KOTECH_Motor_Handle(void* user_can);

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化 KOTECH 电机
* @param user_motor            电机驱动结构体指针
* @param user_can              CAN 总线结构体指针
* @param id                    电机 ID (帧 ID = 0x140 + id 实测本电机 id=1)
* @param angle_offset          零点偏移量 单位:度 上电零点=单圈绝对角+该偏移
* @param motor_type            电机型号
* @param mode                  控制模式
* @param controller            PID 等控制器 开环模式下可以设置为 NULL
* @note  Init 末尾自动使能 (0x88 x5 防丢帧)
*/
void KOTECH_Motor_Init(KOTECH_MOTOR_DRIVES *user_motor, CAN_DRIVES* user_can, const uint8_t id, const float angle_offset,
                       const Kotech_Motor_Type motor_type, const Kotech_Control_Mode mode, CONTROLLER_INTERFACE* controller) {
    memset(user_motor, 0, sizeof(KOTECH_MOTOR_DRIVES));

    // 绑定接口
    user_motor->Set_Motor_State = KOTECH_Motor_Set_State;
    user_motor->Get_Motor_Speed = KOTECH_Motor_Get_Speed;
    user_motor->Get_Motor_Angle = KOTECH_Motor_Get_Angle;
    user_motor->Get_Motor_Current = KOTECH_Motor_Get_Current;

    user_motor->can = user_can;
    user_motor->id = id;
    user_motor->motor_type = motor_type;
    user_motor->control_mode = mode;
    user_motor->angle_offset = angle_offset;
    user_motor->controller = controller;

    user_motor->ctrl_id = KOTECH_CAN_ID_BASE + id;
    user_motor->fdb_id  = KOTECH_CAN_ID_BASE + id;   /* 收发同 ID */

    uint8_t is_callback_register = 0;
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can->hcan == user_can->hcan)
            is_callback_register = 1;
    }

    motor_drives[motor_num] = user_motor;
    motor_num++;

    if (is_callback_register == 0)
        CAN_RegisterCallback(user_can, KOTECH_Motor_Handle);

    /* 上电默认 Motor OFF 初始化时使能 连发几帧防丢帧 */
    for (uint8_t i = 0; i < 5; i++)
        KOTECH_Motor_Enable(user_motor);
}

/**
* @brief 处理电机反馈数据
* @param user_can CAN 总线驱动结构体指针
* @note  会在初始化时自动注册到 CAN 总线接收回调函数表
*        仅解析 0x9C/0xA1 应答 (例程约定 其余命令回显不带状态字段)
*/
static void KOTECH_Motor_Handle(void* user_can) {
    const CAN_DRIVES* can = (CAN_DRIVES*)user_can;
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];

        if (motor->can->hcan != can->hcan || motor->fdb_id != can->rx_msg.StdId)
            continue;

        const uint8_t *data = can->rx_msg.Data;

        /* [0] 回显命令 只有 0x9C/0xA1 的应答才是状态帧 */
        if (data[0] != KOTECH_CMD_READ_STATE && data[0] != KOTECH_CMD_TORQUE)
            continue;

        const uint16_t last_output_angle = motor->output_angle;

        motor->status         = data[0];
        motor->temperate      = (int8_t)data[1];
        motor->torque_current = (int16_t)(data[2] | (data[3] << 8));
        motor->output_speed   = (int16_t)(data[4] | (data[5] << 8));
        motor->output_angle   = (uint16_t)(data[6] | (data[7] << 8));

        /* 多圈解卷绕: 反馈是每圈 65535 的单圈绝对值 */
        int32_t delta_angle = (int32_t)motor->output_angle - (int32_t)last_output_angle;
        if (delta_angle > KOTECH_ENCODER_COUNT_MAX / 2) {
            delta_angle -= KOTECH_ENCODER_COUNT_MAX + 1;
        } else if (delta_angle < -(KOTECH_ENCODER_COUNT_MAX / 2)) {
            delta_angle += KOTECH_ENCODER_COUNT_MAX + 1;
        }
        if (!motor->angle_inited) {
            /* 上电: 多圈零点取单圈绝对角 再叠加偏移(度) */
            motor->total_angle = (int32_t)motor->output_angle
                + (int32_t)((double)motor->angle_offset * (double)KOTECH_ENCODER_COUNT_MAX / 360.0);
            motor->angle_inited = 1;
        } else {
            motor->total_angle += delta_angle;
        }

        /* 调试计数 (ST-LINK 在线读取) */
        dbg_kotech_rx++;
        dbg_kotech_status = motor->status;
        dbg_kotech_temp   = motor->temperate;
        dbg_kotech_iq     = motor->torque_current;
        dbg_kotech_speed  = motor->output_speed;
        dbg_kotech_pos    = motor->output_angle;

        if (motor->control_mode == Kotech_OpenLoop_current)
            continue;

        switch (motor->control_mode) {
            case Kotech_Rotor_speed:
                motor->controller->Calculate(motor->controller, KOTECH_Motor_Get_Speed(motor), 0.0f);
                break;
            case Kotech_Rotor_angle:
                motor->controller->Calculate(motor->controller, KOTECH_Motor_Get_Angle(motor), KOTECH_Motor_Get_Speed(motor));
                break;
            case Kotech_Torque_current:
                motor->controller->Calculate(motor->controller, KOTECH_Motor_Get_Current(motor), 0.0f);
                break;
            default:
                break;
        }
    }
}

/**
* @brief 执行电机控制指令 (0xA1 转矩模式)
* @param user_can CAN 总线驱动结构体指针
* @note  每台电机独占一帧 按控制帧 ID 发送
*/
void KOTECH_Motor_Execute(const CAN_DRIVES* user_can) {
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can != user_can)
            continue;

        float current_target_ma = 0.0f;

        if (motor->control_mode == Kotech_OpenLoop_current) {
            current_target_ma = motor->target;
        } else {
            current_target_ma = motor->controller->Get_Output(motor->controller);
        }

        /* mA → 转矩命令 LSB (±2048 ↔ ±16.5A) */
        int32_t iq = (int32_t)(current_target_ma / KOTECH_IQ_LSB);
        if (iq > KOTECH_IQ_CMD_LIMIT)  iq = KOTECH_IQ_CMD_LIMIT;
        if (iq < -KOTECH_IQ_CMD_LIMIT) iq = -KOTECH_IQ_CMD_LIMIT;

        uint8_t frame[8] = {0};
        frame[0] = KOTECH_CMD_TORQUE;
        frame[4] = (uint8_t)(iq & 0xFF);
        frame[5] = (uint8_t)((iq >> 8) & 0xFF);
        CAN_Send(user_can, motor->ctrl_id, frame, 8);
    }
}

/**
* @brief 使能电机 (Motor ON) 上电默认 Motor OFF 必须先使能
* @note  可重复调用 建议启动时连发几帧防丢帧
*/
void KOTECH_Motor_Enable(const KOTECH_MOTOR_DRIVES *user_motor) {
    uint8_t frame[8] = {0};
    frame[0] = KOTECH_CMD_ENABLE;
    CAN_Send(user_motor->can, user_motor->ctrl_id, frame, 8);
}

/**
* @brief 失能电机 (Motor OFF)
*/
void KOTECH_Motor_Disable(const KOTECH_MOTOR_DRIVES *user_motor) {
    uint8_t frame[8] = {0};
    frame[0] = KOTECH_CMD_DISABLE;
    CAN_Send(user_motor->can, user_motor->ctrl_id, frame, 8);
}

/**
* @brief 读状态 (无力矩 回状态帧 用于只读验证)
*/
void KOTECH_Motor_ReadState(const KOTECH_MOTOR_DRIVES *user_motor) {
    uint8_t frame[8] = {0};
    frame[0] = KOTECH_CMD_READ_STATE;
    CAN_Send(user_motor->can, user_motor->ctrl_id, frame, 8);
}

/* 接口函数实现 --------------------------------------------------------------*/
/**
* @brief 设置电机运动状态
* @param motor 电机驱动结构体指针
* @param value 目标值
*/
void KOTECH_Motor_Set_State(void* motor, const float value) {
    KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    if (kotech_motor->control_mode == Kotech_OpenLoop_current) {
        kotech_motor->target = value;
    } else {
        kotech_motor->controller->Set_Target(kotech_motor->controller, value);
    }
}

/**
* @brief 获取电机转速
* @param motor 电机驱动结构体指针
* @return 输出轴转速 单位：rpm
* @note  反馈是电机侧 dps (实测与位置域比值=减速比) 换算到输出轴
*/
float KOTECH_Motor_Get_Speed(void* motor) {
    const KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    return (float)kotech_motor->output_speed / 6.0f / KOTECH_GEAR_RATIO;
}

/**
* @brief 获取电机多圈角度
* @param motor 电机驱动结构体指针
* @return 输出轴角度 单位：度
* @note  编码器 65535/圈 按输出轴计 (实测校准可调 KOTECH_GEAR_RATIO 换算)
*/
float KOTECH_Motor_Get_Angle(void* motor) {
    const KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    return (float)kotech_motor->total_angle / (float)KOTECH_ENCODER_COUNT_MAX * 360.0f;
}

/**
* @brief 获取电机转矩电流
* @param motor 电机驱动结构体指针
* @return 转矩电流 单位：mA
*/
float KOTECH_Motor_Get_Current(void* motor) {
    const KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    return (float)kotech_motor->torque_current * KOTECH_IQ_LSB;
}

#endif /* HAL_CAN_MODULE_ENABLED */
