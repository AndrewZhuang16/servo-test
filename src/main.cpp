/**
 * 学习入口：先读本文件，再读 Controller::begin() 和 Controller::update()。
 * 数据流：IMU姿态 → 8帧历史 → 网络动作 → 目标角积分 → 舵机PWM。
 * main只连接Arduino框架与控制器，不放传感器协议或网络计算细节。
 */
#include <Arduino.h>
#include "controller.h"

namespace {
// 匿名命名空间让对象只在本文件可见；生命周期覆盖整个程序。
// 这里只构造并初始化成员变量，实际硬件初始化在setup中进行。
Controller controller;
}

// 初始化与调度入口；模块职责见include/controller.h及各模块头文件。
// Arduino上电或复位后调用一次，负责硬件初始化。
void setup() { controller.begin(); }
// Arduino反复调用；update内部用时间戳判断任务是否到期。
void loop() { controller.update(); }
