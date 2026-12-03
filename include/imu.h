#pragma once
#include <Arduino.h>
#include <SparkFun_BNO080_Arduino_Library.h>

// 输出均在模型基座坐标系：向下单位重力、rad/s角速度。
class Imu {
 public:
  // init识别芯片并配置报告，包含等待；只能在启动或串口i时调用。
  bool init();
  // sample更新观测，返回本次是否有效；Controller保存到sampleValid。
  bool sample();
  // const承诺不改成员；同时检查通信、数据时效与校准门槛。
  bool controlReady(uint32_t now) const;
  void beginBus();

  // ready表示初始化/通信可用；sampleValid表示最近一次数据检查通过。
  bool ready = false, sampleValid = false;
  bool usingBno08x = false;
  // 统一用位[5:4]存陀螺仪等级、[3:2]存加速度计等级。
  // BNO08x等级来自报告状态，不是读取BNO055的校准寄存器。
  uint8_t calibration = 0;
  // startedAt用于BNO08x启动宽限；lastSensor由Controller记录采样调度时间。
  uint32_t startedAt = 0, lastSensor = 0;
  // gravity是无量纲单位向量，直立≈[0,0,-1]；gyro单位为rad/s。
  float gravity[3] = {}, gyro[3] = {};

 private:
  bool readRegisters(uint8_t reg, uint8_t *data, size_t count);
  bool writeRegister(uint8_t reg, uint8_t value);
  // 以下协议缓存只供本模块使用；其他模块只消费转换后的gravity/gyro。
  uint8_t address = 0;
  BNO080 sparkImu;
  float hubGravity[3] = {}, hubGyro[3] = {};
  // 两种报告可能分包到达，必须分别记时；收到陀螺仪不代表重力也刷新了。
  uint32_t gravityAt = 0, gyroAt = 0;
  bool haveGravity = false, haveGyro = false;
};
