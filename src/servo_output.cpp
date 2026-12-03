#include "servo_output.h"
#include "hardware_config.h"
#include "control_math.h"
#include <esp32-hal-ledc.h>
#include <cmath>
using namespace hardware;

namespace {
// 独立定时器：GPIO7/8分别使用通道0/2，14位，50Hz。
constexpr uint8_t kPwmChannels[2] = {0, 2};
// 14位表示一个周期有16384个计数档；频率和脉宽是两个不同的概念。
constexpr uint8_t kPwmBits = 14;
constexpr uint32_t kPwmMax = (1u << kPwmBits) - 1;
}

// 采用核心API并检查返回值，避免“目标角在变”掩盖硬件通道初始化失败。
// 两路均配置一次，之后硬件自行维持脉冲，无需loop逐次翻转GPIO。
bool ServoOutput::begin() {
  ready = true;
  for (int i = 0; i < 2; ++i) {
    // channel为内部PWM资源编号，pin才是开发板实际GPIO编号。
    bool attached = ledcAttachChannel(kServoPins[i], 50, kPwmBits, kPwmChannels[i]);
    ready = ready && attached;
    // 尚未写非零占空比时，当前Arduino核心ledcReadFreq可能返回0；
    // 中位命令发出后再看运行日志，正常应读回50Hz。
    Serial.printf("PWM GPIO%d channel=%u attached=%d freq=%luHz\n",
                  kServoPins[i], kPwmChannels[i], attached,
                  (unsigned long)ledcReadFreq(kServoPins[i]));
  }
  return ready;
}

uint32_t ServoOutput::duty(int index) const { return ledcRead(kServoPins[index]); }
uint32_t ServoOutput::frequency(int index) const { return ledcReadFreq(kServoPins[index]); }

// 模型角(rad) → 舵机名义角(deg) → 脉宽(µs) → LEDC占空比。
bool ServoOutput::sendTargets() {
  if (!ready) return false;
  for (int i = 0; i < 2; ++i) {
    // rad×180/pi转换为度；direction决定装配正向，center决定模型零位。
    // 最后仍限制名义角0..180°，避免机械标定偏移使PWM超出映射端点。
    float degrees = clip(kCenterDegrees[i] + kServoDirection[i] * targets[i] * 180.f / kPi,
                         0.f, 180.f);
    // 线性映射0..180°到已标定脉宽范围；lroundf四舍五入为整数µs。
    int pulse = lroundf(kMinPulse[i] + degrees / 180.f * (kMaxPulse[i] - kMinPulse[i]));
    // 50Hz周期为20000µs。占空比=高电平脉宽/周期，再乘计数范围。
    // 例如1472µs约占7.36%，14位计数约1206；这不是“舵机转到7.36%”。
    uint32_t duty = lroundf(pulse * kPwmMax / 20000.f);
    // 任一路失败立即返回，由Controller统一停止策略，保留已发出的命令。
    if (!ledcWrite(kServoPins[i], duty)) {
      ready = false;
      return false;
    }
    // 脉宽先舍入到整数µs，再反算目标角，避免策略记忆不存在的小数µs命令。
    // LEDC转换还有计数分辨率舍入；这里保存的是脉宽命令对应角度，不是精确波形测量。
    // 这是命令记忆，不是从舵机测得的位置反馈。
    float sentDegrees = 180.f * (pulse - kMinPulse[i]) / (kMaxPulse[i] - kMinPulse[i]);
    targets[i] = (sentDegrees - kCenterDegrees[i]) * kPi / 180.f / kServoDirection[i];
  }
  return true;
}
