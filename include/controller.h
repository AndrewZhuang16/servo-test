#pragma once
#include <Arduino.h>
#include "imu.h"
#include "servo_output.h"
#include "policy_runner.h"

// 协调采样、策略与输出；停止/自动恢复/串口指令都集中于此。
class Controller {
 public:
  // public是其他文件可调用的入口，main无需知道内部硬件细节。
  void begin();
  void update();

 private:
  // private限制外部直接操作状态，避免绕过就绪检查启动舵机。
  // 默认disableAuto=true：故障/人工停止后需发a或r，站稳停止则保留自动。
  void stop(const char *reason, bool disableAuto = true);
  bool controlReady(uint32_t now);
  void checkAutomatic(uint32_t now);
  void sendTargets();
  bool initImu();
  void command(char c);
  void printStatus();

  // Controller拥有三个模块对象，它们的状态各自保存，无需跨文件全局变量。
  Imu imu;
  ServoOutput servos;
  PolicyRunner policy;
  // running仅表示允许积分并发送新目标；false时LEDC仍保持最后PWM。
  bool running = false;
  // enabled：允许自动监测；armed：就绪；attempt：本次运行由倒地自动触发。
  // 手动r也会running=true，但autoAttempt=false，因此不使用自动站稳停止分支。
  bool autoEnabled = true, autoArmed = false, autoAttempt = false;
  // 连续时间判定：首次满足条件记录起点，条件中断就清除timing标志。
  bool timingFall = false, timingUpright = false;
  uint32_t fallSince = 0, uprightSince = 0;
  // 全部时间单位为ms；记录的是上次调度/运行开始时间，不是持续时长。
  uint32_t lastPolicy = 0, lastPrint = 0, runStarted = 0;
};
