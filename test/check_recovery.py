"""用硬件桩编译实际Controller，检查自动恢复、停机与控制超时。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
ARDUINO = r'''
#pragma once
#include <cstdint>
#include <cstddef>
extern uint32_t fakeNow;
inline uint32_t millis() { return fakeNow; }
inline void delay(uint32_t) {}
struct FakeSerial {
  void begin(int) {}
  void println(const char*) {}
  template<class... Args> void printf(const char*, Args...) {}
  int available() { return 0; }
  int read() { return 0; }
};
extern FakeSerial Serial;
'''
CHECKS = r'''
#include <cassert>
#include <limits>
#define private public
#include "controller.h"
#undef private
#include "hardware_config.h"

uint32_t fakeNow = 0;
FakeSerial Serial;
bool sensorReady = true;
bool Imu::controlReady(uint32_t) const { return sensorReady; }
bool Imu::init() { return true; }
bool Imu::sample() { return sampleValid; }
void Imu::beginBus() {}
bool ServoOutput::begin() { return ready = true; }
bool ServoOutput::sendTargets() { return ready; }
uint32_t ServoOutput::duty(int) const { return 0; }
uint32_t ServoOutput::frequency(int) const { return 50; }
void PolicyRunner::predict(const float*, const float*, const float*) {}

int main() {
  Controller c;
  c.servos.ready = true;
  auto check = [&](uint32_t now) { c.checkAutomatic(now); };
  c.imu.gravity[2] = -1;
  check(0); check(500); assert(c.autoArmed);
  c.imu.gravity[2] = 0;
  check(510); check(809); assert(!c.running);
  check(810); assert(c.running && c.autoAttempt);

  // 未完全直立、仍在旋转时不能提前停止。
  c.imu.gravity[2] = -.98f;
  check(820); check(1900); assert(c.running);
  c.imu.gravity[2] = -1; c.imu.gyro[0] = .2f;
  check(1910); check(3010); assert(c.running);
  c.imu.gyro[0] = 0;
  check(3020); check(4019); assert(c.running);
  check(4020); assert(!c.running && c.autoEnabled);

  // 无效采样打断连续稳定计时。
  c.autoAttempt = c.running = true;
  check(5000); sensorReady = false; check(5800);
  sensorReady = true;
  check(5900); check(6899); assert(c.running);
  check(6900); assert(!c.running);

  // 支持倒地启动；校准未完成不能运行。
  c.stop("reset"); c.autoEnabled = true; c.imu.gravity[2] = 0;
  sensorReady = false;
  check(7000); check(8000); assert(!c.running);
  sensorReady = true;
  check(8010); check(8309); assert(!c.running);
  check(8310); assert(c.running && c.autoAttempt);
  c.command('s'); check(9000); check(10000); assert(!c.running && !c.autoEnabled);

  // 倒地去抖中恢复直立，应重新计时。
  c.autoEnabled = true; check(11000);
  c.imu.gravity[2] = -1; check(11200);
  c.imu.gravity[2] = 0;
  check(11300); check(11599); assert(!c.running);
  check(11600); assert(c.running);

  // 10秒超时后关闭自动；必须显式重新启用。
  fakeNow = 21600; c.update(); assert(!c.running && !c.autoEnabled);
  c.command('a'); assert(c.autoEnabled);

  // PWM初始化失败时即便IMU就绪也不能触发。
  c.stop("reset"); c.autoEnabled = true; c.servos.ready = false;
  check(22000); check(23000); assert(!c.running);
  static_assert(hardware::kMotionLimit == hardware::kTargetLimit,
                "Recovery range must match training");
}
'''

with tempfile.TemporaryDirectory() as directory:
    temp = Path(directory)
    (temp / 'Arduino.h').write_text(ARDUINO)
    (temp / 'SparkFun_BNO080_Arduino_Library.h').write_text('#pragma once\nclass BNO080 {};\n')
    (temp / 'checks.cpp').write_text(CHECKS)
    subprocess.run([
        'c++', '-std=c++11', '-I', str(temp), '-I', str(ROOT / 'include'),
        str(ROOT / 'src/controller.cpp'), str(temp / 'checks.cpp'),
        '-o', str(temp / 'checks'),
    ], check=True)
    subprocess.run([str(temp / 'checks')], check=True)
print('Recovery controller checks passed')
