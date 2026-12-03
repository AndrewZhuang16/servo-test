#pragma once

// 管理8帧观测历史；只有此模块包含导出的网络权重。
class PolicyRunner {
 public:
  // const输入只读；结果保存在actions，不直接写PWM。
  void predict(const float gravity[3], const float gyro[3], const float targets[2]);
  // 延迟重建历史：这里只清标志，下次predict用当时观测填充全部8帧。
  void reset() { historyReady = false; }
  // [-1,1]目标角变化率系数：+1表示按最大正向速率增加目标角。
  float actions[2] = {};

 private:
  bool historyReady = false;
  // 固定数组避免控制循环动态分配内存；8帧×8维，最旧帧在前。
  float history[64] = {};
};
