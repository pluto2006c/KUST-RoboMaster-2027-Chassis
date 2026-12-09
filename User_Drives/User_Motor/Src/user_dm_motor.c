#include "../../Core/Inc/bsp.h"
#ifdef HAL_CAN_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include <math.h>
#include <string.h>
#include "../user_dm_motor.h"

/* 私有宏定义 ----------------------------------------------------------------*/
#define DM_PI          (3.14159265358979f)
#define DM_TWO_PI      (6.28318530717959f)
#define DEG_TO_RAD(deg)  ((deg) * DM_PI / 180.0f)
#define RAD_TO_DEG(rad)  ((rad) * 180.0f / DM_PI)
#define RPM_TO_RADPS(rpm) ((rpm) * DM_TWO_PI / 60.0f)
#define RADPS_TO_RPM(r)   ((r) * 60.0f / DM_TWO_PI)

/* 命令帧序列 由 DM_Motor_Execute 按节拍推进 非阻塞 */
#define DM_SEQ_NONE     (0)
#define DM_SEQ_DISABLE  (1)   /* 4 帧: 0xFD 广播 */
#define DM_SEQ_SETMODE  (2)   /* 5 帧: 0xFD 广播 + 模式寄存器写 */
#define DM_SEQ_ENABLE   (3)   /* 10 帧: 0xFD 广播 + 模式寄存器写 + 0xFC ×5 */
#define DM_SEQ_FRAME_GAP (2)  /* 序列帧间隔 tick 数 (2ms @1kHz) */

/* 私有变量 ------------------------------------------------------------------*/
static DM_MOTOR_DRIVES* motor_drives[DM_MOTOR_NUM];
static uint8_t motor_num = 0;

/* 私有函数声明 --------------------------------------------------------------*/
static void DM_Motor_Handle(void* user_can);
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
static float uint_to_float(uint16_t x, float x_min, float x_max, uint8_t bits);
static float wrap_to_pi(float angle);

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 浮点数线性映射为无符号整数
* @note  与电机驱动器内部的等比例转换保持一致
*/
static uint16_t float_to_uint(float x, const float x_min, const float x_max, const uint8_t bits) {
    const float span = x_max - x_min;
    if (x != x) x = 0.0f;   /* NaN 归零 防止控制器瞬态产生非法指令 */
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    return (uint16_t)((x - x_min) * (float)((1 << bits) - 1) / span);
}

/**
* @brief 无符号整数线性映射为浮点数
*/
static float uint_to_float(const uint16_t x, const float x_min, const float x_max, const uint8_t bits) {
    const float span = x_max - x_min;
    return (float)x * span / (float)((1 << bits) - 1) + x_min;
}

/**
* @brief 将角度归一化到 [-π, π]
*/
static float wrap_to_pi(float angle) {
    angle = fmodf(angle + DM_PI, DM_TWO_PI);
    if (angle < 0.0f) angle += DM_TWO_PI;
    return angle - DM_PI;
}

/**
* @brief 控制模式对应的控制帧 ID
*/
static uint16_t dm_ctrl_id(const uint8_t can_id, const DM_Control_Mode mode) {
    switch (mode) {
        case DM_Pos_Vel:   return DM_MOTOR_CTRL_POS_VEL_OFFSET + can_id;
        case DM_Vel:       return DM_MOTOR_CTRL_VEL_OFFSET + can_id;
        case DM_Force_Pos: return DM_MOTOR_CTRL_FORCE_POS_OFFSET + can_id;
        default:           return DM_MOTOR_CTRL_MIT_OFFSET + can_id;
    }
}

/**
* @brief 控制模式对应的模式寄存器值 (RID=10)
*/
static uint32_t dm_mode_reg_value(const DM_Control_Mode mode) {
    switch (mode) {
        case DM_Pos_Vel:   return DM_REG_MODE_POS_VEL;
        case DM_Vel:       return DM_REG_MODE_VEL;
        case DM_Force_Pos: return DM_REG_MODE_FORCE_POS;
        default:           return DM_REG_MODE_MIT;
    }
}

/**
* @brief 发送参数寄存器帧 并记录原始载荷供在线调试
*/
static void dm_reg_send(DM_MOTOR_DRIVES *motor, const uint8_t *frame) {
    memcpy((void*)dbg_param_tx_raw, frame, 8);
    dbg_param_tx_count++;
    CAN_Send(motor->can, DM_MOTOR_REG_FRAME_ID, frame, 8);
}

/**
* @brief 命令帧序列的总帧数
*/
static uint8_t dm_seq_len(const uint8_t seq) {
    switch (seq) {
        case DM_SEQ_DISABLE: return 4;
        case DM_SEQ_SETMODE: return 5;
        case DM_SEQ_ENABLE:  return 10;
        default:             return 0;
    }
}

/**
* @brief 发送命令帧序列中的第 step 帧
* @note  序列共用布局: 0~3=0xFD 广播 4=模式寄存器写 5~9=0xFC×5(仅使能序列)
*/
static void dm_seq_send(DM_MOTOR_DRIVES *motor, const uint8_t seq, const uint8_t step) {
    if (step == 4) {
        uint8_t frame[8] = {0};
        frame[0] = motor->can_id & 0xFF;
        frame[1] = (motor->can_id >> 8) & 0xFF;
        frame[2] = 0x55;
        frame[3] = DM_REG_CTRL_MODE;
        const uint32_t value = dm_mode_reg_value(motor->control_mode);
        frame[4] = (uint8_t)(value >> 0);
        frame[5] = (uint8_t)(value >> 8);
        frame[6] = (uint8_t)(value >> 16);
        frame[7] = (uint8_t)(value >> 24);
        dm_reg_send(motor, frame);
        return;
    }

    const uint8_t frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                              (uint8_t)((seq == DM_SEQ_ENABLE && step >= 5) ? 0xFC : 0xFD)};
    const uint16_t id = (step < 4) ? (uint16_t)(step * 0x100 + motor->can_id)
                                   : motor->ctrl_id;
    CAN_Send(motor->can, id, frame, 8);
}

/**
* @brief 启动命令帧序列 后续帧由 Execute 按 2ms 间隔发出 (非阻塞)
*/
static void dm_seq_start(DM_MOTOR_DRIVES *motor, const uint8_t seq) {
    motor->seq = seq;
    motor->seq_step = 0;
    motor->seq_gap = 0;
}

/**
* @brief 初始化达妙电机
* @param motor      达妙电机驱动结构体指针
* @param can        CAN 总线结构体指针
* @param can_id       电机 CAN ID (0 ~ 15) 需与调试助手"CAN ID"设置一致
* @param master_id    反馈帧 Master ID 需与调试助手"Master ID"设置一致 默认 0
* @param angle_offset 零点偏移量 单位:度 上电零点=单圈绝对角+该偏移
* @param mode         控制模式 需与电机当前固件模式一致
* @param controller   外部控制器 DM_Rotor_angle / DM_Rotor_speed 模式下使用 其他模式可设为 NULL
* @note  电机上电后默认为失能状态 需调用 DM_Motor_Enable 使能后才能输出力矩
*/
void DM_Motor_Init(DM_MOTOR_DRIVES *motor, CAN_DRIVES* can, const uint8_t can_id, const uint16_t master_id,
                   const float angle_offset, const DM_Control_Mode mode, CONTROLLER_INTERFACE* controller) {
    memset(motor, 0, sizeof(DM_MOTOR_DRIVES));

    // 绑定接口
    motor->Set_Motor_State = DM_Motor_Set_State;
    motor->Get_Motor_Speed = DM_Motor_Get_Speed;
    motor->Get_Motor_Angle = DM_Motor_Get_Angle;
    motor->Get_Motor_Current = DM_Motor_Get_Current;

    motor->can = can;
    motor->can_id = can_id;
    motor->fdb_id = master_id;
    motor->angle_offset = angle_offset;
    motor->control_mode = mode;
    motor->controller = controller;

    // MIT 映射范围默认值 需与调试助手"控制幅值"设置一致
    motor->p_max = DM_MOTOR_P_MAX_DEFAULT;
    motor->v_max = DM_MOTOR_V_MAX_DEFAULT;
    motor->t_max = DM_MOTOR_T_MAX_DEFAULT;

    // 力矩常数 DM-J8009P-2EC 额定扭矩 20Nm / 额定相电流 20A = 1 Nm/A
    motor->kt = 1.0f;

    // 位置模式默认限速
    motor->v_limit = 10.0f;
    motor->i_limit = 1.0f;

    motor->ctrl_id = dm_ctrl_id(can_id, mode);

    // 注册 CAN 接收回调 同一总线只注册一次
    uint8_t is_callback_register = 0;
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const DM_MOTOR_DRIVES *registered = motor_drives[motor_index];
        if (registered->can->hcan == can->hcan)
            is_callback_register = 1;
    }

    motor_drives[motor_num] = motor;
    motor_num++;

    if (is_callback_register == 0)
        CAN_RegisterCallback(can, DM_Motor_Handle);
}

/**
* @brief 处理电机反馈数据
* @param user_can CAN 总线驱动结构体指针
* @note  会在初始化时自动注册到 CAN 总线接收回调函数表
*/
static void DM_Motor_Handle(void* user_can) {
    const CAN_DRIVES* can = (CAN_DRIVES*)user_can;
    const uint8_t *data = can->rx_msg.Data;

    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        DM_MOTOR_DRIVES *motor = motor_drives[motor_index];

        if (motor->can->hcan != can->hcan)
            continue;

        // 参数寄存器应答帧按载荷识别 (id_lo,id_hi,cmd,RID,value) 不依赖帧 ID
        // 宽松捕获 data[1] < 0x10 可同时识别 id 高低字节两种顺序 反馈帧 POS[15:8]≈0x80 不会误触发
        const uint8_t cmd = data[2];
        if (can->rx_msg.StdId == DM_MOTOR_REG_FRAME_ID ||
            ((cmd == 0x33 || cmd == 0x55 || cmd == 0xAA) && data[1] < 0x10)) {
            dbg_param_rx_count++;
            dbg_param_rx_stdid = can->rx_msg.StdId;
            memcpy((void*)dbg_param_rx_raw, data, 8);
        }

        if ((cmd == 0x33 || cmd == 0x55 || cmd == 0xAA) &&
            data[0] == (uint8_t)(motor->can_id & 0xFF) &&
            data[1] == (uint8_t)((motor->can_id >> 8) & 0xFF)) {
            motor->reg_reply_cmd = cmd;
            motor->reg_reply_rid = data[3];
            motor->reg_reply_val = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                   ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            motor->reg_reply_valid = 1;
            continue;
        }

        // 反馈帧 帧 ID = Master ID
        if (motor->fdb_id != can->rx_msg.StdId)
            continue;

        // D[0] 高 4 位为错误状态 低 4 位为电机 ID
        const uint8_t id = data[0] & 0x0F;
        if (id != (motor->can_id & 0x0F))
            continue;

        motor->err = data[0] >> 4;
        dbg_dm_rx_count++;

        const uint16_t pos_uint   = (uint16_t)(data[1] << 8 | data[2]);
        const uint16_t vel_uint   = (uint16_t)((data[3] << 4) | (data[4] >> 4));
        const uint16_t torque_uint = (uint16_t)(((data[4] & 0x0F) << 8) | data[5]);

        motor->pos    = uint_to_float(pos_uint,   -motor->p_max, motor->p_max, 16);
        motor->vel    = uint_to_float(vel_uint,   -motor->v_max, motor->v_max, 12);
        motor->torque = uint_to_float(torque_uint, -motor->t_max, motor->t_max, 12);
        motor->t_mos   = (float)data[6];
        motor->t_rotor = (float)data[7];
        dbg_pos_raw = pos_uint;

        // 多圈角度累加 位置反馈是 ±p_max(12.5rad≈±716°) 为周期的多圈模编码
        // 回绕跳变为 ±2*p_max 必须按该周期修正 用 ±2π 修正会在每次过回绕点时
        // 产生 (2*p_max-2π)≈1072° 的跳变误差 导致位置环发疯
        float delta_angle = motor->pos - motor->last_pos;
        if (delta_angle > motor->p_max) {
            delta_angle -= 2.0f * motor->p_max;
        } else if (delta_angle < -motor->p_max) {
            delta_angle += 2.0f * motor->p_max;
        }
        if (!motor->angle_inited) {
            /* 上电: 多圈零点取单圈绝对角 再叠加偏移(度) */
            motor->total_angle = motor->pos + DEG_TO_RAD(motor->angle_offset);
            motor->angle_inited = 1;
        } else {
            motor->total_angle += delta_angle;
        }
        motor->last_pos = motor->pos;

        // 外部控制器根据反馈计算力矩 (仿 DJI GM6020 的 Rotor_angle / Rotor_speed)
        if (motor->controller != NULL) {
            switch (motor->control_mode) {
                case DM_Rotor_angle:
                    motor->controller->Calculate(motor->controller,
                                                 DM_Motor_Get_Angle(motor),
                                                 DM_Motor_Get_Speed(motor));
                    break;
                case DM_Rotor_speed:
                    motor->controller->Calculate(motor->controller,
                                                 DM_Motor_Get_Speed(motor), 0.0f);
                    break;
                default:
                    break;
            }
        }
    }
}

/**
* @brief 执行电机控制指令
* @param can CAN 总线驱动结构体指针
* @note  达妙电机每台独占一帧 按控制模式打包发送
*        同时按 2ms 间隔推进使能/失能/切模式的命令帧序列 (非阻塞)
*/
void DM_Motor_Execute(const CAN_DRIVES* can) {
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        DM_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can != can)
            continue;

        // 命令帧序列优先推进 序列期间暂停控制帧
        if (motor->seq != DM_SEQ_NONE) {
            if (motor->seq_gap > 0) {
                motor->seq_gap--;
                continue;
            }
            motor->seq_gap = DM_SEQ_FRAME_GAP - 1;
            dm_seq_send(motor, motor->seq, motor->seq_step);
            motor->seq_step++;
            if (motor->seq_step >= dm_seq_len(motor->seq)) {
                motor->seq = DM_SEQ_NONE;
                motor->seq_step = 0;
            }
            continue;
        }

        uint8_t frame[8] = {0};
        uint8_t len = 8;

        switch (motor->control_mode) {
            case DM_Rotor_angle: {
                // 外置位置环: MIT 控制帧 p_des v_des kp kd t_ff 位拼接
                // kp=0 kd=0 时电机只执行 t_ff 力矩 完全由外部控制器闭环
                float t_ff;
                if (motor->controller != NULL) {
                    t_ff = motor->controller->Get_Output(motor->controller) / 1000.0f * motor->kt;
                } else {
                    t_ff = motor->t_ff;
                }
                const float target_rad = DEG_TO_RAD(motor->target);
                const float p_des = motor->pos + wrap_to_pi(target_rad - motor->pos);
                const uint16_t p_uint  = float_to_uint(p_des,       -motor->p_max, motor->p_max, 16);
                const uint16_t v_uint  = float_to_uint(motor->v_ff, -motor->v_max, motor->v_max, 12);
                const uint16_t kp_uint = float_to_uint(motor->kp, 0.0f, DM_MOTOR_KP_MAX, 12);
                const uint16_t kd_uint = float_to_uint(motor->kd, 0.0f, DM_MOTOR_KD_MAX, 12);
                const uint16_t t_uint  = float_to_uint(t_ff,        -motor->t_max, motor->t_max, 12);

                frame[0] = (uint8_t)(p_uint >> 8);
                frame[1] = (uint8_t)(p_uint >> 0);
                frame[2] = (uint8_t)(v_uint >> 4);
                frame[3] = (uint8_t)(((v_uint & 0x0F) << 4) | (kp_uint >> 8));
                frame[4] = (uint8_t)(kp_uint >> 0);
                frame[5] = (uint8_t)(kd_uint >> 4);
                frame[6] = (uint8_t)(((kd_uint & 0x0F) << 4) | (t_uint >> 8));
                frame[7] = (uint8_t)(t_uint >> 0);
                break;
            }
            case DM_Rotor_speed: {
                // 外置速度环: 同 MIT 帧 v_des 走速度前馈通道 kp=0
                // kd>0 时电机侧提供速度阻尼 t_ff 为外部控制器输出
                float t_ff;
                if (motor->controller != NULL) {
                    t_ff = motor->controller->Get_Output(motor->controller) / 1000.0f * motor->kt;
                } else {
                    t_ff = motor->t_ff;
                }
                const float v_des = RPM_TO_RADPS(motor->target);
                const uint16_t p_uint  = float_to_uint(0.0f, -motor->p_max, motor->p_max, 16);
                const uint16_t v_uint  = float_to_uint(v_des,  -motor->v_max, motor->v_max, 12);
                const uint16_t kp_uint = float_to_uint(motor->kp, 0.0f, DM_MOTOR_KP_MAX, 12);
                const uint16_t kd_uint = float_to_uint(motor->kd, 0.0f, DM_MOTOR_KD_MAX, 12);
                const uint16_t t_uint  = float_to_uint(t_ff,   -motor->t_max, motor->t_max, 12);

                frame[0] = (uint8_t)(p_uint >> 8);
                frame[1] = (uint8_t)(p_uint >> 0);
                frame[2] = (uint8_t)(v_uint >> 4);
                frame[3] = (uint8_t)(((v_uint & 0x0F) << 4) | (kp_uint >> 8));
                frame[4] = (uint8_t)(kp_uint >> 0);
                frame[5] = (uint8_t)(kd_uint >> 4);
                frame[6] = (uint8_t)(((kd_uint & 0x0F) << 4) | (t_uint >> 8));
                frame[7] = (uint8_t)(t_uint >> 0);
                break;
            }
            case DM_Torque: {
                // 开环力矩 MIT kp=0 kd=0 仅给力矩 t_ff 目标值为 mA 换算为 Nm
                const float t_ff = motor->target / 1000.0f * motor->kt;
                const uint16_t p_uint = float_to_uint(0.0f, -motor->p_max, motor->p_max, 16);
                const uint16_t v_uint = float_to_uint(0.0f, -motor->v_max, motor->v_max, 12);
                const uint16_t t_uint = float_to_uint(t_ff, -motor->t_max, motor->t_max, 12);

                frame[0] = (uint8_t)(p_uint >> 8);
                frame[1] = (uint8_t)(p_uint >> 0);
                frame[2] = (uint8_t)(v_uint >> 4);
                frame[3] = (uint8_t)(((v_uint & 0x0F) << 4) | 0x00);
                frame[4] = 0x00;
                frame[5] = 0x00;
                frame[6] = (uint8_t)(t_uint >> 8);
                frame[7] = (uint8_t)(t_uint >> 0);
                break;
            }
            case DM_Pos_Vel: {
                // p_des: float LE (rad)  v_des: float LE (rad/s 限速值)
                // 位置指令按最短路径归一化到当前位置附近 避免单圈编码器回绕跳变
                const float target_rad = DEG_TO_RAD(motor->target);
                const float p_des = motor->pos + wrap_to_pi(target_rad - motor->pos);
                const float v_des = motor->v_limit;
                memcpy(&frame[0], &p_des, 4);
                memcpy(&frame[4], &v_des, 4);
                break;
            }
            case DM_Vel: {
                // v_des: float LE (rad/s) 仅 4 字节
                const float v_des = RPM_TO_RADPS(motor->target);
                memcpy(&frame[0], &v_des, 4);
                len = 4;
                break;
            }
            case DM_Force_Pos: {
                // p_des: float LE (rad)  v_des: u16 LE ×100  i_des: u16 LE ×10000
                const float target_rad = DEG_TO_RAD(motor->target);
                const float p_des = motor->pos + wrap_to_pi(target_rad - motor->pos);
                uint16_t v_uint = (uint16_t)(motor->v_limit * 100.0f);
                uint16_t i_uint = (uint16_t)(motor->i_limit * 10000.0f);
                if (v_uint > 10000) v_uint = 10000;
                if (i_uint > 10000) i_uint = 10000;
                memcpy(&frame[0], &p_des, 4);
                frame[4] = (uint8_t)(v_uint >> 0);
                frame[5] = (uint8_t)(v_uint >> 8);
                frame[6] = (uint8_t)(i_uint >> 0);
                frame[7] = (uint8_t)(i_uint >> 8);
                break;
            }
        }

        CAN_Send(motor->can, motor->ctrl_id, frame, len);
    }
}

/* 电机状态指令 --------------------------------------------------------------*/

/**
* @brief 使能电机 (非阻塞)
* @note  电机上电后默认失能 需使能后才能输出力矩
*        启动帧序列: 0xFD 广播失能 → 写模式寄存器同步 control_mode → 0xFC ×5
*        帧由 DM_Motor_Execute 按 2ms 间隔发出 会替换进行中的其他序列
*        使能帧必须发到电机当前实际所在模式的帧 ID 否则静默失效
*/
void DM_Motor_Enable(DM_MOTOR_DRIVES *motor) {
    dm_seq_start(motor, DM_SEQ_ENABLE);
}

/**
* @brief 失能电机 (非阻塞)
* @note  向四种控制帧 ID 广播失能帧 无论电机当前处于哪种模式都能可靠失能
*        会替换进行中的其他序列
*/
void DM_Motor_Disable(DM_MOTOR_DRIVES *motor) {
    dm_seq_start(motor, DM_SEQ_DISABLE);
}

/**
* @brief 将当前位置设为零点
* @note  执行后电机会复位内部位置为 0 多圈角度会自动重新跟踪
*/
void DM_Motor_SetZero(DM_MOTOR_DRIVES *motor) {
    const uint8_t frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    CAN_Send(motor->can, motor->ctrl_id, frame, 8);
    motor->total_angle = 0.0f;
    motor->last_pos = 0.0f;
}

/**
* @brief 运行时切换控制模式 (非阻塞)
* @param motor 电机驱动结构体指针
* @param mode  目标控制模式
* @note  启动帧序列: 0xFD 广播失能 → 写模式寄存器(RID=10) 切换后需重新 DM_Motor_Enable
*        该方式不复位电机 但会清零电机内部命令值 且掉电不保存
*/
void DM_Motor_SetMode(DM_MOTOR_DRIVES *motor, const DM_Control_Mode mode) {
    motor->control_mode = mode;
    motor->ctrl_id = dm_ctrl_id(motor->can_id, mode);
    dm_seq_start(motor, DM_SEQ_SETMODE);
}

/**
* @brief 写入电机参数寄存器
* @param motor  电机驱动结构体指针
* @param reg_id 寄存器 ID
* @param value  寄存器值 (uint32 小端)
* @note  通过该方法修改的参数掉电后会丢失 需配合 DM_Motor_SaveFlash 保存
*/
void DM_Motor_WriteReg(DM_MOTOR_DRIVES *motor, const uint8_t reg_id, const uint32_t value) {
    uint8_t frame[8] = {0};
    frame[0] = motor->can_id & 0xFF;
    frame[1] = (motor->can_id >> 8) & 0xFF;
    frame[2] = 0x55;
    frame[3] = reg_id;
    frame[4] = (uint8_t)(value >> 0);
    frame[5] = (uint8_t)(value >> 8);
    frame[6] = (uint8_t)(value >> 16);
    frame[7] = (uint8_t)(value >> 24);
    dm_reg_send(motor, frame);
}

/**
* @brief 读取电机参数寄存器
* @param motor  电机驱动结构体指针
* @param reg_id 寄存器 ID
* @note  发出读请求后应答由接收回调异步写入 motor->reg_reply_*
*        调用方延时若干毫秒后检查 reg_reply_valid / reg_reply_val
*/
void DM_Motor_ReadReg(DM_MOTOR_DRIVES *motor, const uint8_t reg_id) {
    uint8_t frame[8] = {0};
    frame[0] = motor->can_id & 0xFF;
    frame[1] = (motor->can_id >> 8) & 0xFF;
    frame[2] = 0x33;
    frame[3] = reg_id;
    motor->reg_reply_valid = 0;
    dm_reg_send(motor, frame);
}

/**
* @brief 保存电机参数到 Flash
* @note  保存后电机会复位
*/
void DM_Motor_SaveFlash(DM_MOTOR_DRIVES *motor) {
    uint8_t frame[8] = {0};
    frame[0] = motor->can_id & 0xFF;
    frame[1] = (motor->can_id >> 8) & 0xFF;
    frame[2] = 0xAA;
    frame[3] = 0x01;
    dm_reg_send(motor, frame);
}

/* 接口函数实现 --------------------------------------------------------------*/
/**
* @brief 设置电机运动状态
* @param motor 电机驱动结构体指针
* @param value 目标值
* @note  位置模式单位为度 速度模式单位为 RPM 力矩模式单位为 mA
*        DM_Rotor_angle / DM_Rotor_speed 模式下同时设置外部控制器目标值
*/
void DM_Motor_Set_State(void* motor, const float value) {
    DM_MOTOR_DRIVES* dm_motor = (DM_MOTOR_DRIVES*)motor;
    dm_motor->target = value;
    if (dm_motor->controller != NULL) {
        dm_motor->controller->Set_Target(dm_motor->controller, value);
    }
}

/**
* @brief 获取电机转速
* @param motor 电机驱动结构体指针
* @return 输出轴转速 单位：rpm
*/
float DM_Motor_Get_Speed(void* motor) {
    const DM_MOTOR_DRIVES* dm_motor = (DM_MOTOR_DRIVES*)motor;
    return RADPS_TO_RPM(dm_motor->vel);
}

/**
* @brief 获取电机多圈角度
* @param motor 电机驱动结构体指针
* @return 输出轴多圈角度 单位：度
*/
float DM_Motor_Get_Angle(void* motor) {
    const DM_MOTOR_DRIVES* dm_motor = (DM_MOTOR_DRIVES*)motor;
    return RAD_TO_DEG(dm_motor->total_angle);
}

/**
* @brief 获取电机转矩电流
* @param motor 电机驱动结构体指针
* @return 转矩电流 单位：mA
* @note  由输出轴力矩经力矩常数换算 I = T / kt
*/
float DM_Motor_Get_Current(void* motor) {
    const DM_MOTOR_DRIVES* dm_motor = (DM_MOTOR_DRIVES*)motor;
    return dm_motor->torque / dm_motor->kt * 1000.0f;
}

#endif /* HAL_CAN_MODULE_ENABLED */
