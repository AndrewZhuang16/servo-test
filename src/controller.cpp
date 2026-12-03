#include "controller.h"
#include "hardware_config.h"
#include "control_math.h"
#include <cmath>
using namespace hardware;

// 停止的是“产生新命令”，不是切断舵机供电，也不会主动回中。
// 重置观测历史可防止下次恢复混入上一次动作的过期数据。
void Controller::stop(const char *reason, bool disableAuto) {
  running = false; policy.reset();
  autoAttempt = false; autoArmed = false;
  timingFall = timingUpright = false;
  if (disableAuto) autoEnabled = false;
  Serial.printf("STOP: %s; holding last PWM target\n", reason);
}

// 两个门槛都满足才能启动：输出通道可用 + 传感器有效且校准达标。
bool Controller::controlReady(uint32_t now) {
  return servos.ready && imu.controlReady(now);
}

// 自动流程：等待就绪 → 倒地持续300ms → 恢复 → 站稳持续1s → 再次监测。
// 超时/故障的stop默认关闭自动，不会在倒地状态无限重复动作。
void Controller::checkAutomatic(uint32_t now) {
  if (!autoEnabled || !controlReady(now)) {
    // 数据中断后不能沿用之前累计的稳定/倒地时间。
    timingFall = timingUpright = false;
    return;
  }
  if (autoAttempt) {
    // 比较角速度模长的平方，省去sqrt；三个轴合起来衡量整体旋转速度。
    float speed2 = 0;
    for (float v : imu.gyro) speed2 += v * v;
    // 向下单位重力满足gz=-cos(倾角)：越接近-1越直立。
    // 这里只用IMU判定姿态稳定，无法验证训练中的质心高度和关节速度。
    if (imu.gravity[2] <= kRecoveredGravityZ && speed2 <= kRecoveredGyro * kRecoveredGyro) {
      if (!timingUpright) { timingUpright = true; uprightSince = now; }
      if (now - uprightSince >= kRecoveredConfirmMs)
        stop("IMU upright and still for 1s", false);
    } else {
      timingUpright = false;
    }
    return;
  }
  // IMU有效且校准达标后即可监测倒地，不要求先直立一次。
  // 超时/故障仍关闭自动，避免持续倒地时无限重试。
  // 手动运行期间不让自动监测再次触发，避免重置计时和观测历史。
  if (running) return;
  if (!autoArmed) {
    autoArmed = true;
    Serial.println("AUTO ARMED: IMU ready; fallen for 300ms starts recovery. s=disable");
  }
  if (imu.gravity[2] <= kFallGravityZ) {
    timingFall = false;
    return;
  }
  // 只有第一次检测到倒地才记录fallSince；每圈覆盖起点就永远凑不满300ms。
  if (!timingFall) { timingFall = true; fallSince = now; }
  if (now - fallSince >= kFallConfirmMs) {
    autoArmed = false; autoAttempt = true; timingFall = false;
    policy.reset(); running = true; runStarted = lastPolicy = now;
    Serial.println("AUTO RUN: fall detected, 10 seconds, +/-90 degree recovery limits. s=stop");
  }
}

// 单字符协议；终端可带回车，空白字符会被忽略。
// a启用自动，r手动运行，s保持并关闭自动，c回中，i重新初始化IMU。
void Controller::command(char c) {
  switch (c) {
  // r：传感器有效、近期采过样且校准达到门槛后，启动/重启10秒计时。
  case 'r':
    // 右移和&3提取两位等级。IMUPLUS不依赖磁力计，因此不要求磁校准。
    if (!controlReady(millis())) {
      Serial.println("Cannot run: need fresh IMU, gyro calibration >=2, accel >=1.");
      break;
    }
    autoEnabled = autoArmed = autoAttempt = false;
    policy.reset(); running = true; runStarted = lastPolicy = millis();
    Serial.println("RUN: 10 seconds, +/-90 degree recovery limits. s=stop");
    break;
  // s只保持当前位置命令；c会立即发送零位目标，机构会实际运动。
  case 's': stop("serial command"); break;
  case 'a':
    stop("automatic monitoring enabled", false); autoEnabled = true;
    Serial.println("AUTO WAIT: waiting for calibrated IMU; fallen startup supported. s=disable"); break;
  case 'c':
    stop("center"); servos.targets[0] = servos.targets[1] = 0; sendTargets(); break;
  // 故障后修好接线再用i初始化；初始化本身不会自动恢复运动。
  case 'i':
    stop("IMU reinitialize"); imu.ready = initImu();
    Serial.println(imu.ready ? "IMU initialized" : "IMU not found / init failed");
    imu.lastSensor = lastPolicy = millis(); break;
  case '\r': case '\n': case ' ': break;
  default: Serial.println("a=auto fall trial, r=run 10s, s=stop/disable auto, c=center, i=retry IMU, h=help"); break;
  }
}

void Controller::sendTargets() {
  // 保持原行为：初始化失败后不发送；运行中写入失败则停机。
  if (servos.ready && !servos.sendTargets()) stop("PWM write failed");
}

// 硬件重新初始化后观测连续性已中断，因此同时重置策略历史。
bool Controller::initImu() {
  policy.reset();
  return imu.init();
}

// 上电顺序：串口 → PWM → 零位命令 → I²C → IMU识别与配置。
// 其中delay只用于启动等待，不属于正常20Hz控制周期。
void Controller::begin() {
  Serial.begin(115200);
  servos.ready = servos.begin();
  if (!servos.ready) stop("PWM initialization failed");
  // 初始目标为0，发送配置的机械零位。
  sendTargets();
  // 明确指定SDA/SCL；100kHz总线、20ms通信超时，防止无限等待。
  imu.beginBus();
  delay(1000);
  Serial.println("IMU policy controller: SDA=4 SCL=5 servos=7,8");
  // 模块上电有时晚于ESP32就绪；有限重试，不把一次无ACK锁死到重启。
  for (int attempt = 0; attempt < 3; ++attempt) {
    imu.ready = initImu();
    if (imu.ready) break;
    Serial.printf("IMU startup attempt %d/3 failed\n", attempt + 1);
    if (attempt < 2) delay(500);
  }
  if (!imu.ready) Serial.println("IMU init failed. Check wiring; i=retry.");
  Serial.println("AUTO WAIT: waiting for calibrated IMU; fallen startup supported. +/-90 degrees. s=disable");
  imu.lastSensor = lastPolicy = millis();
}

// 一圈不等于一个控制周期：本函数会高频执行，各任务独立检查到期时间。
// 调度顺序：串口 → 运行限时 → 约100Hz采样 → 自动状态 → 20Hz策略 → 4Hz日志。
void Controller::update() {
  // 每圈最多处理16个字符，避免持续串口输入占满控制时间。
  for (int i = 0; i < 16 && Serial.available(); ++i) command(Serial.read());
  // 使用无符号时间差；只要间隔小于计数范围，也能处理millis回绕。
  uint32_t now = millis();
  // 无论手动还是自动，一次最多10秒；超时会关闭自动，需要a或r重新启动。
  if (running && now - runStarted >= kRunMs) stop("10 second limit");
  // 约100Hz读取；故障后锁住IMU，需i重试。
  if (imu.ready && now - imu.lastSensor >= kSensorMs) {
    imu.lastSensor = now; imu.sampleValid = imu.sample();
    // BNO08x刚启用报告时允许最多1.5秒等待数据；已经运行时不使用宽限。
    if (!imu.sampleValid && (!imu.usingBno08x || running || millis() - imu.startedAt > 1500)) {
      imu.ready = false; stop("IMU read/status failure; i=retry");
    }
  }
  // I²C会消耗时间，因此重新取时，避免用采样前的旧时间检查控制周期。
  now = millis();
  checkAutomatic(now);
  if (imu.sampleValid && imu.ready && now - lastPolicy >= kPolicyMs) {
    uint32_t elapsed = now - lastPolicy; lastPolicy = now;
    // 周期达到100ms或采样距今超过30ms，停止更新目标。
    // 不连续补算多轮旧动作，否则会在短时间内产生突发运动。
    if (running && (elapsed >= 2 * kPolicyMs || now - imu.lastSensor > 30))
      stop("control deadline missed");
    // HOLD也推理以便观察网络，但只有running时才积分目标、发送PWM。
    policy.predict(imu.gravity, imu.gyro, servos.targets);
    // NaN/Inf不能进入角度积分与PWM映射；停止后需显式指令才再运行。
    if (!std::isfinite(policy.actions[0]) || !std::isfinite(policy.actions[1])) {
      imu.sampleValid = false; stop("non-finite policy output; i=retry");
    } else if (running) {
      // 动作是目标角速率系数，不是角度：Δq=a×3rad/s×0.05s。
      // a=1时每步增加0.15rad(约8.59°)，最终受恢复行程限制。
      // 固定0.05s复现训练周期；并非按每圈loop的耗时积分。
      for (int i = 0; i < 2; ++i)
        servos.targets[i] = clip(servos.targets[i] + policy.actions[i] * kActionRate * .05f, -kMotionLimit, kMotionLimit);
      sendTargets();
    }
  }
  // 日志比策略慢，避免大量串口输出拖慢实时控制。
  if (now - lastPrint >= 250) {
    lastPrint = now;
    printStatus();
  }
  // 短暂让出CPU；LEDC硬件持续维持50Hz PWM。
  delay(1);
}

// RUN/HOLD是控制状态；auto=OFF常由s、手动r、故障或10秒超时导致。
// action是网络建议，target_deg是命令记忆，pwm/hz是驱动状态，均非位置反馈。
void Controller::printStatus() {
  Serial.printf("%s auto=%s imu=%d g=[%.3f,%.3f,%.3f] gyro=[%.3f,%.3f,%.3f] "
                  "cal(G,A)=%u,%u action=[%.3f,%.3f] target_deg=[%.1f,%.1f] pwm=[%lu,%lu] hz=[%lu,%lu]\n",
                  running ? "RUN" : "HOLD", autoEnabled ? (autoArmed ? "ARMED" : "WAIT") : "OFF", imu.ready && imu.sampleValid,
                  imu.gravity[0], imu.gravity[1], imu.gravity[2], imu.gyro[0], imu.gyro[1], imu.gyro[2],
                  (imu.calibration >> 4) & 3, (imu.calibration >> 2) & 3,
                  policy.actions[0], policy.actions[1], servos.targets[0] * 180.f / kPi, servos.targets[1] * 180.f / kPi,
                  (unsigned long)servos.duty(0), (unsigned long)servos.duty(1),
                  (unsigned long)servos.frequency(0), (unsigned long)servos.frequency(1));
}
