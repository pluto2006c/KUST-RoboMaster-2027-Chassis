/* 包含头文件 ----------------------------------------------------------------*/
#include "../../User_Application/omni_chassis.h"
#include "../../User_Algorithm/user_coord.h"

/* 私有宏定义 ----------------------------------------------------------------*/
#define RPM_TO_RAD(RPM) ((RPM) * TWO_PI / 60.0f)
#define RAD_TO_RPM(RAD) ((RAD) * 60.0f / TWO_PI)

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化全向轮底盘
* @param chassis 底盘状态结构体指针
* @param wheelbase_radius 轮子到底盘中心的距离 (m)
* @param wheel_radius 轮子的半径 (m)
* @param ratio 减速比
* @param fl_wheel 左前轮
* @param fr_wheel 右前轮
* @param rl_wheel 左后轮
* @param rr_wheel 右后轮
*/
void OmniChassis_Init(OmniChassisState* chassis, const float wheelbase_radius, const float wheel_radius, const float ratio,
    MOTOR_INTERFACE* fl_wheel,  MOTOR_INTERFACE* fr_wheel,  MOTOR_INTERFACE* rl_wheel,  MOTOR_INTERFACE* rr_wheel) {
    memset(chassis, 0, sizeof(OmniChassisState));

    chassis->vx_target = 0.0f;
    chassis->vy_target = 0.0f;
    chassis->omega_target = 0.0f;
    chassis->wheelbase_radius = wheelbase_radius;
    chassis->wheel_radius = wheel_radius;
    chassis->ratio = ratio;

    chassis->wheel_fl.wheel_motor = fl_wheel;
    chassis->wheel_fr.wheel_motor = fr_wheel;
    chassis->wheel_rl.wheel_motor = rl_wheel;
    chassis->wheel_rr.wheel_motor = rr_wheel;
}


/**
* @brief 全向轮底盘运动学正解
* @note 根据底盘速度指令计算各轮子的驱动速度
*       X型布局: 轮子位于底盘中心的对角线方向, 滚动方向沿圆周切线
*       v_wheel = (v_trans + ω × r) · ê, 即把接触点速度投影到滚动方向
* @param chassis 底盘状态结构体指针
* @param vx 速度 (m/s)
* @param vy 速度 (m/s)
* @param omega 角速度 (rad/s)
*/
void OmniChassis_Kinematics(OmniChassisState* chassis, const float vx, const float vy, const float omega) {
    const float r = chassis->wheelbase_radius;
    chassis->vx_target = vx;
    chassis->vy_target = vy;
    chassis->omega_target = omega;

    // 轮子数组
    OmniWheel* wheels[4] = {
        &chassis->wheel_fl,
        &chassis->wheel_fr,
        &chassis->wheel_rl,
        &chassis->wheel_rr
    };

    // 各轮子在底盘坐标系中的位置 (+x 右, +y 前)
    const CartesianCoord_Point positions[4] = {
        {-r * 0.707107f, r  * 0.707107f, 0.0f},
        {r  * 0.707107f, r  * 0.707107f, 0.0f},
        {-r * 0.707107f, -r * 0.707107f, 0.0f},
        {r  * 0.707107f, -r * 0.707107f, 0.0f}
    };

    // 各轮滚动方向单位向量 (位置的切线方向, 与位置向量垂直)
    const CartesianCoord_Point drive_dirs[4] = {
        {-0.707107f, -0.707107f, 0.0f},
        {-0.707107f,  0.707107f, 0.0f},
        { 0.707107f, -0.707107f, 0.0f},
        { 0.707107f,  0.707107f, 0.0f}
    };

    // 平移速度向量
    const CartesianCoord_Point v_trans = {vx, vy, 0.0f};
    // 角速度向量
    const CartesianCoord_Point omega_vec = {0.0f, 0.0f, omega};

    // 对每个轮子进行运动学计算
    for (int i = 0; i < 4; i++) {
        // 计算由于旋转产生的速度分量
        CartesianCoord_Point v_rot;
        CrossProduct_Cartesian(&omega_vec, &positions[i], &v_rot);

        // 计算轮子接触点的总速度
        CartesianCoord_Point v_wheel;
        Add_Cartesian(&v_trans, &v_rot, &v_wheel);

        // 投影到滚动方向, 得到驱动速度
        wheels[i]->drive_speed_target = DotProduct_Cartesian(&v_wheel, &drive_dirs[i]);
    }
}


/**
* @brief 设置底盘各电机目标值
* @note 进行单位换算, 设置电机目标值并读取当前速度
* @param chassis 底盘状态结构体指针
*/
void OmniChassis_Set_Motor_Target(OmniChassisState* chassis) {
    OmniWheel* wheels[4] = {
        &chassis->wheel_fl,
        &chassis->wheel_fr,
        &chassis->wheel_rl,
        &chassis->wheel_rr
    };

    // 对每个轮子进行处理
    for (int i = 0; i < 4; i++) {
        OmniWheel* wheel = wheels[i];

        // 计算驱动轮的目标转速
        const float wheel_angular_velocity = wheel->drive_speed_target / chassis->wheel_radius;
        const float motor_rpm = RAD_TO_RPM(wheel_angular_velocity);

        // 读取当前驱动速度
        const float motor_speed_rpm = wheel->wheel_motor->Get_Motor_Speed(wheel->wheel_motor);
        wheel->drive_speed_current = RPM_TO_RAD(motor_speed_rpm) * chassis->wheel_radius / chassis->ratio;

        // 设置驱动电机目标
        wheel->wheel_motor->Set_Motor_State(wheel->wheel_motor, motor_rpm * chassis->ratio);
    }
}


/**
* @brief 全向轮底盘逆向运动学解算
* @note 根据各轮子的实际驱动速度, 解算底盘的实际运动状态
*       v_i = ê_ix*vx + ê_iy*vy + (x_i*ê_iy - y_i*ê_ix)*omega
*       X型布局下系数矩阵的列向量相互正交, 法方程为对角阵, 各自由度可独立求解
* @param chassis 底盘状态结构体指针
*/
void OmniChassis_InverseKinematics(OmniChassisState* chassis) {
    const float r = chassis->wheelbase_radius;

    // 获取各轮子的实际驱动速度
    const OmniWheel* wheels[4] = {
        &chassis->wheel_fl,
        &chassis->wheel_fr,
        &chassis->wheel_rl,
        &chassis->wheel_rr
    };

    // 各轮子在底盘坐标系中的位置 (与运动学正解保持一致)
    const CartesianCoord_Point positions[4] = {
        {-r * 0.707107f, r  * 0.707107f, 0.0f},
        {r  * 0.707107f, r  * 0.707107f, 0.0f},
        {-r * 0.707107f, -r * 0.707107f, 0.0f},
        {r  * 0.707107f, -r * 0.707107f, 0.0f}
    };

    // 各轮滚动方向单位向量 (与运动学正解保持一致)
    const CartesianCoord_Point drive_dirs[4] = {
        {-0.707107f, -0.707107f, 0.0f},
        {-0.707107f,  0.707107f, 0.0f},
        { 0.707107f, -0.707107f, 0.0f},
        { 0.707107f,  0.707107f, 0.0f}
    };

    // 最小二乘解算
    float sum_dv = 0.0f, sum_dd = 0.0f;
    float sum_ev = 0.0f, sum_ee = 0.0f;
    float sum_wv = 0.0f, sum_ww = 0.0f;

    for (int i = 0; i < 4; i++) {
        const float v = wheels[i]->drive_speed_current;
        const float d = drive_dirs[i].x;
        const float e = drive_dirs[i].y;
        // 轮子位置与滚动方向的叉积 z 分量, 即 omega 的系数
        const float w = positions[i].x * e - positions[i].y * d;

        sum_dv += d * v;    sum_dd += d * d;
        sum_ev += e * v;    sum_ee += e * e;
        sum_wv += w * v;    sum_ww += w * w;
    }

    chassis->vx_current    = sum_dv / sum_dd;
    chassis->vy_current    = sum_ev / sum_ee;
    chassis->omega_current = sum_wv / sum_ww;
}
