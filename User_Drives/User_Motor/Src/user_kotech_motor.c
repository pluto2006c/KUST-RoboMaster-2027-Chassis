#include "../../Core/Inc/bsp.h"
#ifdef HAL_CAN_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include <string.h>
#include "../user_kotech_motor.h"
#include "../../../User_Architect/user_codec.h"

/* 私有变量 ------------------------------------------------------------------*/
static KOTECH_MOTOR_DRIVES* motor_drives[KOTECH_MOTOR_NUM];
static uint8_t motor_num = 0;

/* 私有函数声明 --------------------------------------------------------------*/
static void KOTECH_Motor_Handle(void* user_can);
static void KOTECH_Motor_Parse_Status(KOTECH_MOTOR_DRIVES *motor, const uint8_t *data);
static void KOTECH_Motor_Send_Command(const KOTECH_MOTOR_DRIVES *motor, uint8_t command);
static int16_t KOTECH_Motor_Current_To_Control(float current_ma);

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 将转矩电流目标值转换为协议控制值
* @param current_ma 转矩电流目标值 单位：mA
* @return 转矩电流控制值 单位：LSB (±2048 ↔ ±33A) 限幅 ±2048
*/
static int16_t KOTECH_Motor_Current_To_Control(const float current_ma) {
    float iq = current_ma / KOTECH_IQ_LSB;

    if (iq > (float)KOTECH_IQ_CMD_LIMIT)  iq = (float)KOTECH_IQ_CMD_LIMIT;
    if (iq < -(float)KOTECH_IQ_CMD_LIMIT) iq = -(float)KOTECH_IQ_CMD_LIMIT;

    return (int16_t)(iq >= 0.0f ? iq + 0.5f : iq - 0.5f);
}

/**
* @brief 发送单字节指令帧
* @param motor   KOTECH 电机驱动结构体指针
* @param command 指令码
*/
static void KOTECH_Motor_Send_Command(const KOTECH_MOTOR_DRIVES *motor, const uint8_t command) {
    uint8_t frame[8] = {0};
    frame[0] = command;
    CAN_Send(motor->can, motor->ctrl_id, frame, 8);
}

/**
* @brief 解析状态反馈帧
* @param motor KOTECH 电机驱动结构体指针
* @param data  反馈帧数据段
* @note  0x9C 以及 0xA1 控制指令的回复帧均为此格式：
*        DATA[0] 回显命令, DATA[1] 温度, DATA[2..3] 转矩电流, DATA[4..5] 转速, DATA[6..7] 编码器位置
*/
static void KOTECH_Motor_Parse_Status(KOTECH_MOTOR_DRIVES *motor, const uint8_t *data) {
    const uint16_t last_output_angle = motor->output_angle;

    CODEC codec;
    Codec_Init(&codec, (uint8_t*)data, Little_Endian);
    motor->status         = (uint8_t)Codec_Decode_Unsigned(&codec, 8);
    motor->temperature    = (int8_t)Codec_Decode_Signed(&codec, 8);
    motor->torque_current = (int16_t)Codec_Decode_Signed(&codec, 16);
    motor->output_speed   = (int16_t)Codec_Decode_Signed(&codec, 16);
    motor->output_angle   = (uint16_t)Codec_Decode_Unsigned(&codec, 16);

    const int32_t resolution = KOTECH_ENCODER_RESOLUTION;

    if (!motor->encoder_synced) {
        motor->encoder_synced = 1;
        // 首次反馈以编码器当前绝对角度初始化多圈角度 再叠加零点偏移
        motor->total_angle = (int32_t)motor->output_angle
            + (int32_t)((float)resolution * motor->angle_offset / 360.0f);
    } else {
        int32_t delta_angle = (int32_t)motor->output_angle - (int32_t)last_output_angle;

        if (delta_angle > resolution / 2) {
            delta_angle -= resolution;
        } else if (delta_angle < -resolution / 2) {
            delta_angle += resolution;
        }

        motor->total_angle += delta_angle;
    }
}

/**
* @brief 处理电机反馈数据
* @param user_can CAN 总线驱动结构体指针
* @note  会在初始化时自动注册到 CAN 总线接收回调函数表
*        仅 0x9C / 0xA1 的应答为状态帧 其余命令回显不带状态字段
*/
static void KOTECH_Motor_Handle(void* user_can) {
    const CAN_DRIVES *can = (CAN_DRIVES*)user_can;

    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];

        if (motor->can->hcan != can->hcan)
            continue;

        if (can->rx_msg.StdId != motor->fdb_id)
            continue;

        const uint8_t *data = can->rx_msg.Data;

        switch (data[0]) {
            case KOTECH_CMD_READ_STATE:
            case KOTECH_CMD_TORQUE:
                KOTECH_Motor_Parse_Status(motor, data);
                break;

            default:
                continue;
        }

        // 外部控制器根据反馈计算输出
        if (motor->controller != NULL) {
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

        break;
    }
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化 KOTECH 电机
* @param user_motor   KOTECH 电机驱动结构体指针
* @param user_can     CAN 总线结构体指针
* @param id           电机 ID (帧 ID = 0x140 + id 实测本电机 id=1)
* @param angle_offset 零点偏移量 单位：度 上电零点 = 单圈绝对角 + 该偏移
* @param motor_type   电机型号
* @param mode         控制模式
* @param controller   外置控制器 闭环模式下必须提供 开环模式下可以设置为 NULL
* @note  手册规定电机上电后默认处于开启状态 Init 末尾连发 0x88 兜底使能 防丢帧
*/
void KOTECH_Motor_Init(KOTECH_MOTOR_DRIVES *user_motor, CAN_DRIVES* user_can, const uint8_t id, const float angle_offset,
                       const Kotech_Motor_Type motor_type, const Kotech_Control_Mode mode, CONTROLLER_INTERFACE* controller) {
    memset(user_motor, 0, sizeof(KOTECH_MOTOR_DRIVES));

    // 绑定接口
    user_motor->Set_Motor_State = KOTECH_Motor_Set_State;
    user_motor->Get_Motor_Speed = KOTECH_Motor_Get_Speed;
    user_motor->Get_Motor_Angle = KOTECH_Motor_Get_Angle;
    user_motor->Get_Motor_Current = KOTECH_Motor_Get_Current;

    user_motor->id = id;
    user_motor->motor_type = motor_type;
    user_motor->control_mode = mode;
    user_motor->angle_offset = angle_offset;
    user_motor->controller = controller;

    user_motor->ctrl_id = KOTECH_CAN_ID_BASE + id;
    user_motor->fdb_id  = KOTECH_CAN_ID_BASE + id;   /* 收发同 ID */

    // can 最后赋值 外部以 can != NULL 判断初始化完成 (见 SysTick_Handler)
    user_motor->can = user_can;

    uint8_t is_callback_register = 0;
    uint8_t is_motor_register = 0;
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can->hcan == user_can->hcan)
            is_callback_register = 1;
        if (motor == user_motor)
            is_motor_register = 1;
    }

    if (is_motor_register == 0 && motor_num < KOTECH_MOTOR_NUM) {
        motor_drives[motor_num] = user_motor;
        motor_num++;
    }

    if (is_callback_register == 0)
        CAN_RegisterCallback(user_can, KOTECH_Motor_Handle);

    /* 上电默认 Motor ON 连发使能兜底 0x80 关闭态 连发几帧防丢帧 */
    for (uint8_t i = 0; i < 5; i++)
        KOTECH_Motor_Enable(user_motor);
}

/**
* @brief 执行电机控制指令 (0xA1 转矩模式)
* @param user_can CAN 总线驱动结构体指针
* @note  每台电机独占一帧 按控制帧标识符发送 由 SysTick 周期调用
*/
void KOTECH_Motor_Execute(const CAN_DRIVES *user_can) {
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const KOTECH_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can != user_can)
            continue;

        float current_target_ma;
        if (motor->control_mode == Kotech_OpenLoop_current) {
            current_target_ma = motor->target;
        } else if (motor->controller != NULL) {
            current_target_ma = motor->controller->Get_Output(motor->controller);
        } else {
            continue;
        }

        const int16_t iq = KOTECH_Motor_Current_To_Control(current_target_ma);

        uint8_t frame[8] = {0};
        CODEC codec;
        Codec_Init(&codec, frame, Little_Endian);
        Codec_Encode_Unsigned(&codec, KOTECH_CMD_TORQUE, 8);
        Codec_Decode_Skip(&codec, 24);
        Codec_Encode_Signed(&codec, iq, 16);
        CAN_Send(user_can, motor->ctrl_id, frame, 8);
    }
}

/* 接口函数实现 --------------------------------------------------------------*/
/**
* @brief 设置电机运动状态
* @param motor 电机驱动结构体指针
* @param value 目标值 位置单位：度 速度单位：rpm 电流单位：mA
*/
void KOTECH_Motor_Set_State(void* motor, const float value) {
    KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    kotech_motor->target = value;
    if (kotech_motor->controller != NULL)
        kotech_motor->controller->Set_Target(kotech_motor->controller, value);
}

/**
* @brief 获取电机转速
* @param motor 电机驱动结构体指针
* @return 输出轴转速 单位：rpm
* @note  状态帧转速为电机侧 dps 换算到输出轴
*/
float KOTECH_Motor_Get_Speed(void* motor) {
    const KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    return (float)kotech_motor->output_speed / (KOTECH_RPM_TO_DPS * KOTECH_GEAR_RATIO);
}

/**
* @brief 获取电机多圈角度
* @param motor 电机驱动结构体指针
* @return 输出轴多圈角度 单位：度
* @note  编码器为输出轴编码器 一圈对应输出轴 360°
*/
float KOTECH_Motor_Get_Angle(void* motor) {
    const KOTECH_MOTOR_DRIVES* kotech_motor = (KOTECH_MOTOR_DRIVES*)motor;
    return (float)kotech_motor->total_angle * (360.0f / (float)KOTECH_ENCODER_RESOLUTION);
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

/* 扩展函数实现 --------------------------------------------------------------*/
/**
* @brief 使能电机 (Motor ON) 由失能态恢复输出
* @param user_motor KOTECH 电机驱动结构体指针
* @note  可重复调用 Init 末尾已自动连发使能
*/
void KOTECH_Motor_Enable(const KOTECH_MOTOR_DRIVES *user_motor) {
    KOTECH_Motor_Send_Command(user_motor, KOTECH_CMD_ENABLE);
}

/**
* @brief 失能电机 (Motor OFF)
* @param user_motor KOTECH 电机驱动结构体指针
* @note  清除电机圈数和控制指令 电机仍可应答指令
*/
void KOTECH_Motor_Disable(const KOTECH_MOTOR_DRIVES *user_motor) {
    KOTECH_Motor_Send_Command(user_motor, KOTECH_CMD_DISABLE);
}

/**
* @brief 停止电机 (Motor STOP)
* @param user_motor KOTECH 电机驱动结构体指针
* @note  停止运动但不清除电机状态 再次发送控制指令可恢复
*/
void KOTECH_Motor_Stop(const KOTECH_MOTOR_DRIVES *user_motor) {
    KOTECH_Motor_Send_Command(user_motor, KOTECH_CMD_STOP);
}

/**
* @brief 读状态 (无力矩 回状态帧 用于只读验证)
* @param user_motor KOTECH 电机驱动结构体指针
*/
void KOTECH_Motor_ReadState(const KOTECH_MOTOR_DRIVES *user_motor) {
    KOTECH_Motor_Send_Command(user_motor, KOTECH_CMD_READ_STATE);
}

#endif /* HAL_CAN_MODULE_ENABLED */
