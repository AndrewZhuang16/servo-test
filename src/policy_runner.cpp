#include "policy_runner.h"
#include "hardware_config.h"
#include "control_math.h"
#include "policy.h"
#include <cstring>
using namespace hardware;

// 编译期拦截误用其他输入维度的模型；不会检查训练参数或权重来源。
static_assert(rising_policy::kInputSize == 64 && rising_policy::kOutputSize == 2,
              "Expected imu_history_v1 actor");

// 帧顺序：[g(3), gyro/10(3), sent_targets/(pi/2)(2)]，从旧到新。
void PolicyRunner::predict(const float gravity[3], const float gyro[3], const float targets[2]) {
  // 一帧只需当前可获得的信息，不包含仿真的真实关节角、速度或质心高度。
  // i+3对应角速度槽位，i+6对应两路目标；下标/顺序必须和训练一致。
  float frame[8];
  for (int i = 0; i < 3; ++i) {
    frame[i] = gravity[i]; frame[i + 3] = clip(gyro[i] / 10.f, -4.f, 4.f);
  }
  // 用训练范围pi/2归一化；即使为了联调缩小动作范围，也不能修改归一化尺度。
  for (int i = 0; i < 2; ++i) frame[i + 6] = clip(targets[i] / kTargetLimit, -1.f, 1.f);
  // 首次或重新启动时重复当前帧8次，避免掺入零值/上次运行的历史。
  if (!historyReady) {
    // sizeof(frame)得到整帧字节数；history+i*8指向第i帧的首元素。
    for (int i = 0; i < 8; ++i) memcpy(history + i * 8, frame, sizeof(frame));
    historyReady = true;
  } else {
    // 丢弃最旧8维，其余56维向前搬移。源/目标内存重叠，必须用memmove。
    memmove(history, history + 8, 56 * sizeof(float));
    // 最后8维放最新帧；这里不重叠，可用memcpy。
    memcpy(history + 56, frame, sizeof(frame));
  }
  // 只计算动作，不直接驱动硬件；HOLD模式也可观察策略输出。
  // 网络：64 → 64(Tanh) → 64(Tanh) → 2(线性)，最终动作裁剪到[-1,1]。
  // Controller负责把动作按3rad/s和0.05s积分，此处不能再次积分。
  rising_policy::predict(history, actions);
}
