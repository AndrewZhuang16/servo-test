#pragma once
#include <Arduino.h>
// 集中管理需要随接线、装配和标定修改的常量。
// constexpr表示编译期常量；修改后需要重新编译、上传。
namespace hardware {
// I²C引脚按开发板GPIO编号识别，不能按排针位置计数。
constexpr int kSda = 4, kScl = 5;
// 数组下标0/1对应策略动作0/1；实机需核对两路关节顺序。
constexpr uint8_t kServoPins[2] = {7, 8};
// π用于弧度和角度互转：180°=π rad。
constexpr float kPi = 3.14159265358979323846f;
// 训练目标范围±π/2；此值同时用于输入归一化，不要用试运行限幅替换。
constexpr float kTargetLimit = kPi / 2.f;
// 单位ms：IMU约100Hz，策略20Hz，一次试运行最多10秒。
// 舵机PWM的50Hz在setup中另行设置。
constexpr uint32_t kSensorMs = 10, kPolicyMs = 50, kRunMs = 10000;
// IMU校准就绪后，倾斜超过60°持续0.3秒即恢复，支持倒地上电。
constexpr float kFallGravityZ = -0.5f;
constexpr uint32_t kFallConfirmMs = 300;
// 恢复停止与放倒监测就绪使用不同阈值；仅有IMU，不能验证质心/关节速度。
constexpr float kRecoveredGravityZ = -0.996194698f; // cos(175°)，倾角<=5°
constexpr float kRecoveredGyro = 0.1f; // rad/s，角速度向量模长
constexpr uint32_t kRecoveredConfirmMs = 1000;
// 训练动作的最大目标角变化率(rad/s)，每个策略步最大变化0.15rad。
constexpr float kActionRate = 3.f;
// 机械零位与正向需和仿真一致。
// 模型q=0对应的舵机名义角(deg)，默认90°只是待标定初值。
constexpr float kCenterDegrees[2] = {90.f, 90.f};
// 模型正方向到舵机方向的映射，只设置为+1或-1，不能为0。
// GPIO7侧倒恢复已验证；GPIO8反向配合直接LEDC输出，用户确认前后倒可起身。
constexpr float kServoDirection[2] = {-1.f, -1.f};
// 单位µs，对应舵机名义0°和180°的PWM映射端点；需按舵机/机构标定。
constexpr int kMinPulse[2] = {544, 544}, kMaxPulse[2] = {2400, 2400};
// 恢复策略必须保留训练的±90°行程；±15°仅适合接线联调，无法起身。
// 实物须核对零位、正向和碰撞范围；PWM映射仍限制在名义0..180°。
constexpr float kMotionLimit = kTargetLimit;
// 传感器坐标→模型基座坐标；基座Z向上。默认单位矩阵要求XYZ三轴同向安装。
// v_base[i]=Σ R[i][j]*v_sensor[j]。每行表示一个基座轴如何组合传感器轴。
// R必须是保持右手系的旋转（正交且行列式+1），不能随意独立翻转轴。
constexpr float kSensorToBase[3][3] = {
    {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};
}
