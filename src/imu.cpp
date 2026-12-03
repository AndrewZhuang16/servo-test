#include "imu.h"
#include "hardware_config.h"
#include <Wire.h>
#include <cmath>
using namespace hardware;

namespace {
// 两个小端字节拼成有符号16位整数：先拼位模式，再解释正负。
// 比如低字节0xFF、高字节0xFF，最终应为-1而不是65535。
int16_t signed16(const uint8_t *p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                              (static_cast<uint16_t>(p[1]) << 8));
}
} // namespace

// Wire是Arduino I²C总线对象；时钟100kHz，超时20ms避免异常时无限等待。
void Imu::beginBus() {
  Wire.begin(kSda, kScl);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
}

// 新鲜度和有效性不同：一份数值正常但过期的数据也不能用于控制。
// (calibration>>4)&3提取陀螺仪的两位等级，>>2提取加速度计等级。
bool Imu::controlReady(uint32_t now) const {
  return ready && sampleValid && now - lastSensor <= 30 &&
         (!usingBno08x || (haveGravity && haveGyro &&
           now - gravityAt <= 30 && now - gyroAt <= 30)) &&
         ((calibration >> 4) & 3) >= 2 && ((calibration >> 2) & 3) >= 1;
}

// 先告诉设备要读哪个寄存器，再按连续地址读取count字节。
// 任一步没有ACK或发生短读，本次返回false，不把不完整缓冲区用于控制。
bool Imu::readRegisters(uint8_t reg, uint8_t *data, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  // false表示不发送STOP，紧接着requestFrom用重复起始条件切换为读。
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, count) != count) {
    // 短读时清掉残留字节，本次数据整批作废。
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool Imu::writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}

// 不依赖模块外壳丝印：先探测BNO08x产品响应，再探测BNO055芯片ID。
// BNO08x是“报告协议”，BNO055是“寄存器协议”，不能互相套用读取方式。
bool Imu::init() {
  sampleValid = false;
  usingBno08x = false; haveGravity = haveGyro = false;
  calibration = 0; startedAt = millis();
  Serial.printf("I2C scan: SDA=%d SCL=%d levels=%d,%d\n", kSda, kScl,
                digitalRead(kSda), digitalRead(kScl));
  int found = 0;
  // 扫描只证明某地址有应答；后面还需识别芯片，才能选择正确协议。
  for (uint8_t candidate = 1; candidate < 127; ++candidate) {
    Wire.beginTransmission(candidate);
    if (Wire.endTransmission() == 0) {
      Serial.printf("I2C ACK at 0x%02X\n", candidate);
      ++found;
    }
  }
  Serial.printf("I2C scan complete: %d device(s)\n", found);
  for (uint8_t candidate : {uint8_t(0x4B), uint8_t(0x4A)}) {
    Wire.beginTransmission(candidate);
    if (Wire.endTransmission() != 0) continue;
    Wire.setTimeOut(100); // 启动阶段允许较长时钟拉伸，控制阶段恢复20ms。
    bool identified = false;
    for (int attempt = 0; attempt < 3 && !identified; ++attempt) {
      identified = sparkImu.begin(candidate, Wire);
      if (!identified) delay(150);
    }
    Wire.setTimeOut(20);
    if (!identified) {
      Serial.printf("BNO08x product identification failed at 0x%02X\n", candidate);
      continue;
    }
    address = candidate;
    Serial.printf("SH2 product: part=%lu version=%u.%u patch=%u\n",
                  (unsigned long)(uint32_t(sparkImu.shtpData[4]) |
                    uint32_t(sparkImu.shtpData[5]) << 8 |
                    uint32_t(sparkImu.shtpData[6]) << 16 |
                    uint32_t(sparkImu.shtpData[7]) << 24),
                  sparkImu.shtpData[2], sparkImu.shtpData[3],
                  unsigned(sparkImu.shtpData[12]) | unsigned(sparkImu.shtpData[13]) << 8);
    // 清理剩余产品响应后启用报告。每包可能包含多条报告，采样时全部解析。
    // 一次最多处理12包，尽量清掉积压，同时限制每次调用占用的时间。
    for (int n = 0; n < 12 && sparkImu.receivePacket(); ++n) {}
    sparkImu.hasReset();
    // 参数10为报告间隔ms，即请求约100Hz，并非请求10Hz。
    // 另开加速度报告用于获取其校准状态，策略不直接输入该原始加速度。
    sparkImu.enableGravity(10);
    sparkImu.enableGyro(10);
    sparkImu.enableAccelerometer(10);
    usingBno08x = true; startedAt = millis();
    Serial.printf("BNO08x ready at 0x%02X: SH2 gravity/gyro/accel 100Hz\n", address);
    return true;
  }
  uint8_t id = 0;
  // 两种常用地址逐一探测；CHIP_ID=0xA0才认为是BNO055。
  for (int candidate = 0x28; candidate <= 0x29; ++candidate) {
    address = candidate;
    bool readOk = readRegisters(0x00, &id, 1);
    Serial.printf("BNO055 probe 0x%02X: read=%d CHIP_ID=0x%02X (expected 0xA0)\n",
                  address, readOk, id);
    if (readOk && id == 0xA0) break;
    address = 0;
  }
  if (!address || !writeRegister(0x3D, 0x00)) return false;
  delay(25); // 等待进入配置模式，之后才能修改配置寄存器。
  // 接下来配置单位和轴映射。
  // 0x07 PAGE_ID：选择第0页；0x3E PWR_MODE：正常供电模式。
  // 0x3B UNIT_SEL=0：m/s²、deg/s等默认单位。
  // 0x41 AXIS_MAP_CONFIG=0x24、0x42 AXIS_MAP_SIGN=0：芯片轴保持XYZ原向。
  // 安装方向随后统一通过kSensorToBase在软件中转换，避免重复转换。
  if (!writeRegister(0x07, 0) || !writeRegister(0x3E, 0) ||
      !writeRegister(0x3B, 0) || !writeRegister(0x41, 0x24) ||
      !writeRegister(0x42, 0)) return false;
  // 0x3D OPR_MODE=0x08：IMUPLUS，仅融合加速度计和陀螺仪，避开电机磁场影响。
  if (!writeRegister(0x3D, 0x08)) return false;
  delay(1000);
  // 回读工作模式确认配置成功；校准门槛由Controller启动恢复前统一检查。
  uint8_t mode = 0;
  if (!readRegisters(0x3D, &mode, 1) || mode != 0x08) return false;
  Serial.printf("BNO055 ready at 0x%02X, IMUPLUS\n", address);
  return true;
}

// 本函数返回采样是否有效；Controller决定何时将失败锁为故障并停止动作。
bool Imu::sample() {
  if (usingBno08x) {
    for (int n = 0; n < 12 && sparkImu.receivePacket(); ++n) {
      if (sparkImu.hasReset()) return false;
      if (sparkImu.shtpHeader[2] != CHANNEL_REPORTS) continue;
      // SHTP头长4字节；长度字段最高位是标志位，不属于实际字节数。
      unsigned packetSize = (unsigned(sparkImu.shtpHeader[0]) |
                             unsigned(sparkImu.shtpHeader[1]) << 8) & 0x7fff;
      if (packetSize < 4 || packetSize - 4 > MAX_PACKET_SIZE) return false;
      unsigned length = packetSize - 4;
      const uint8_t *data = sparkImu.shtpData;
      for (unsigned offset = 0; offset < length;) {
        uint8_t id = data[offset];
        // 同一包中可能拼接时间戳与多条传感器报告，offset逐条向后移动。
        if (id == SHTP_REPORT_BASE_TIMESTAMP) {
          if (length - offset < 5) return false;
          offset += 5; continue;
        }
        // 本固件仅请求三种10字节报告；未知长度不能猜测、跨越解析。
        if (id != SENSOR_REPORTID_GRAVITY && id != SENSOR_REPORTID_GYROSCOPE &&
            id != SENSOR_REPORTID_ACCELEROMETER) break;
        if (length - offset < 10) return false;
        // 低两位为accuracy/status等级；后续按统一格式放入calibration。
        uint8_t status = data[offset + 2] & 3;
        if (id == SENSOR_REPORTID_GRAVITY) {
          // SH-2重力为Q8定点数（/256），并取反匹配训练的向下重力约定。
          for (int i = 0; i < 3; ++i)
            hubGravity[i] = -signed16(data + offset + 4 + 2 * i) / 256.f;
          gravityAt = millis(); haveGravity = true;
        } else if (id == SENSOR_REPORTID_GYROSCOPE) {
          // 角速度为Q9（/512），得到rad/s，不再做deg/s转换。
          for (int i = 0; i < 3; ++i)
            hubGyro[i] = signed16(data + offset + 4 + 2 * i) / 512.f;
          gyroAt = millis(); haveGyro = true;
          calibration = (calibration & ~0x30) | (status << 4);
        } else {
          calibration = (calibration & ~0x0C) | (status << 2);
        }
        offset += 10;
      }
    }
    // 接收到一种报告不能刷新另一种的时间戳；两者都必须在30ms内更新过。
    if (!haveGravity || !haveGyro || millis() - gravityAt > 30 ||
        millis() - gyroAt > 30) return false;
    // 安装矩阵把传感器坐标转到模型基座；重力与角速度使用同一旋转。
    float norm2 = 0;
    for (int i = 0; i < 3; ++i) {
      gravity[i] = gyro[i] = 0;
      for (int j = 0; j < 3; ++j) {
        gravity[i] += kSensorToBase[i][j] * hubGravity[j];
        gyro[i] += kSensorToBase[i][j] * hubGyro[j];
      }
      if (!std::isfinite(gravity[i]) || !std::isfinite(gyro[i])) return false;
      norm2 += gravity[i] * gravity[i];
    }
    // 先验证物理量级接近9.81m/s²，再归一化；否则异常小向量也可能被放大成单位向量。
    float norm = sqrtf(norm2);
    if (norm < 7.f || norm > 12.f) return false;
    for (float &v : gravity) v /= norm;
    return true;
  }
  // 从0x14连续读32字节：角速度位于偏移0..5，重力位于偏移26..31。
  uint8_t data[32], health[2];
  // 0x35 CALIB_STAT：系统[7:6]、陀螺仪[5:4]、加速度计[3:2]、磁力计[1:0]。
  // 0x39 SYS_STATUS=5表示融合运行；0x3A SYS_ERR=0表示无报告错误。
  if (!readRegisters(0x14, data, sizeof(data)) ||
      !readRegisters(0x35, &calibration, 1) ||
      !readRegisters(0x39, health, 2) || health[0] != 5 || health[1] != 0) return false;
  // sg/sw分别是传感器坐标中的重力/角速度；norm2累加重力模长平方。
  float sg[3], sw[3], norm2 = 0;
  for (int i = 0; i < 3; ++i) {
    // UNIT_SEL=0时：角速度原始值/16得到deg/s，再乘π/180转rad/s。
    sw[i] = signed16(data + 2 * i) / 16.f * kPi / 180.f;
    // 融合重力原始值/100得到m/s²；传感器Z朝上静止时输出+Z，
    // 取反后满足训练的“向下重力”约定（直立时为[0,0,-1]）。
    sg[i] = -signed16(data + 26 + 2 * i) / 100.f;
  }
  // 矩阵乘法v_base=R*v_sensor；重力与角速度使用同一安装旋转。
  for (int i = 0; i < 3; ++i) {
    gravity[i] = gyro[i] = 0;
    for (int j = 0; j < 3; ++j) {
      gravity[i] += kSensorToBase[i][j] * sg[j];
      gyro[i] += kSensorToBase[i][j] * sw[j];
    }
    if (!std::isfinite(gravity[i]) || !std::isfinite(gyro[i])) return false;
    norm2 += gravity[i] * gravity[i];
  }
  // 重力输出应接近9.81m/s²。这里做宽松有效性检查，再单位化；
  // 归一化后只保留方向，供策略判断倾斜，而不是直接输入加速度原始值。
  float norm = sqrtf(norm2);
  if (norm < 7.f || norm > 12.f) return false;
  for (float &v : gravity) v /= norm;
  return true;
}
