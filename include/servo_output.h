#pragma once
#include <Arduino.h>

// targets仅记录已发送命令，不是舵机位置反馈。
class ServoOutput {
 public:
  // begin绑定PWM通道；sendTargets转换并发送当前targets，失败返回false。
  bool begin();
  bool sendTargets();
  // 驱动读回：duty为计数值，frequency为Hz；不是示波器测得的引脚波形。
  uint32_t duty(int index) const;
  uint32_t frequency(int index) const;
  // 只有两路初始化均成功才就绪；任一路写入失败会清除此标志。
  bool ready = false;
  // 模型关节坐标中的目标角，单位rad；0对应标定零位，不等于舵机名义0°。
  float targets[2] = {};
};
