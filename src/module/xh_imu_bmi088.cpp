/**
 * @file    xh_imu_bmi088.cpp
 * @brief   X-HiBer-Driver-IMU 模块层：BMI088 寄存器级实现。
 *
 * 寄存器地址依据 Bosch BST-BMI088-DS001 数据手册（并经 PX4 / Linux IIO /
 * Bosch BMI08x SensorAPI 三方源码交叉核对）：
 *
 * 陀螺 die（CSB1 片选）：
 *   0x00 CHIP_ID(0x0F)   0x02..0x07 RATE_X/Y/Z LSB/MSB   0x0F RANGE
 *   0x10 BANDWIDTH       0x11 LPM1                      0x14 SOFTRESET(0xB6)
 *   读时序：CS 拉低 → (reg|0x80) → 0x55 → 数据在**第二拍**。
 *
 * 加速度 die（CSB2 片选）：
 *   0x00 CHIP_ID(0x1E)   0x12..0x17 ACC_X/Y/Z LSB/MSB   0x22/0x23 TEMP MSB/LSB
 *   0x40 ACC_CONF = (bwp<<4)|odr，normal 滤波档 bwp=0x0A
 *   0x41 ACC_RANGE(±3/6/12/24g)
 *   0x7C PWR_CONF(0x00=active)  0x7D PWR_CTRL(0x01=on)  0x7E SOFTRESET(0xB6)
 *   读时序：CS 拉低 → (reg|0x80) → 哑字节 → 0x55 → 数据在**第三拍**。
 *
 * 温度（11 位有符号，分辨率 0.125 °C/LSB）：
 *   T = 23 °C + int11 * 0.125，int11 = (MSB<<3)|(LSB>>5)，>1023 时减 2048。
 *
 * 本板实测关键点：**逐字节事务**。一次多字节 HAL_SPI_TransmitReceive 会让两颗
 * die 都只回 0xFF，因此所有寄存器访问都按 1 字节/次调用 BusByte。
 * 陀螺 RATE 的 LSB 读出后芯片内部锁定对应 MSB（保证同组数据一致性），
 * 因此按 LSB→MSB 顺序读。
 */
#include "xh_imu_bmi088.hpp"

namespace {

/* ---- 陀螺 die ---- */
constexpr uint8_t kGyroChipId = 0x00u;
constexpr uint8_t kGyroIdValue = 0x0Fu;
constexpr uint8_t kGyroRateXLsb = 0x02u; /* RATE_X LSB=0x02，MSB=0x03，XYZ 依次 +2 */
constexpr uint8_t kGyroRange = 0x0Fu;
constexpr uint8_t kGyroBandwidth = 0x10u;
constexpr uint8_t kGyroLpm1 = 0x11u;
constexpr uint8_t kGyroLpm1Normal = 0x00u;
constexpr uint8_t kGyroSoftreset = 0x14u;

/* ---- 加速度 die ---- */
constexpr uint8_t kAccelChipId = 0x00u;
constexpr uint8_t kAccelIdValue = 0x1Eu;
constexpr uint8_t kAccelXLsb = 0x12u; /* ACC_X LSB=0x12，MSB=0x13，XYZ 依次 +2 */
constexpr uint8_t kAccelTempMsb = 0x22u;
constexpr uint8_t kAccelTempLsb = 0x23u;
constexpr uint8_t kAccelConf = 0x40u;
constexpr uint8_t kAccelRange = 0x41u;
constexpr uint8_t kAccelPwrConf = 0x7Cu;
constexpr uint8_t kAccelPwrConfActive = 0x00u;
constexpr uint8_t kAccelPwrCtrl = 0x7Du;
/* 打开加速度：值必须是 0x04（Bosch SensorAPI BMI08_ACCEL_POWER_ENABLE=0x04，
   Linux IIO 与 PX4 同值）。写 0x01 时寄存器可访问但测量路径不开，
   数据寄存器恒读 0 —— 板上实测复现。 */
constexpr uint8_t kAccelPwrCtrlOn = 0x04u;
constexpr uint8_t kAccelSoftreset = 0x7Eu;

/* ---- 协议常量 ---- */
constexpr uint8_t kReadFlag = 0x80u;       /* 读：地址 | 0x80 */
constexpr uint8_t kDummyTx = 0x55u;        /* 等待数据拍发送的哑元 */
constexpr uint8_t kSoftresetVal = 0xB6u;
constexpr uint8_t kAccelConfBwpNormal = 0x0Au; /* ACC_CONF 高 4 位：normal 滤波档 */

constexpr uint32_t kIdRetries = 3u;
constexpr uint32_t kDelayAfterSoftresetMs = 50u;
constexpr uint32_t kDelayAfterLpm1Ms = 30u;
constexpr uint32_t kDelayAfterPwrConfMs = 5u;
constexpr uint32_t kDelayAfterPwrCtrlMs = 50u;
constexpr uint32_t kDelayAfterDummyReadMs = 10u;

/* ---- 物理换算 ---- */
constexpr float kGravity = 9.80665f; /* m/s^2 */
constexpr float kDegToRad = 0.017453292519943295f;
constexpr float kInt16Half = 32768.0f;
constexpr float kTempOffsetC = 23.0f;
constexpr float kTempLsbC = 0.125f;

/* 满量程 dps（按 GyroRange 枚举） */
float GyroFullScaleDps(int32_t range)
{
  switch (range) {
    case XH_IMU_v1_GYRO_RANGE_2000DPS:
      return 2000.0f;
    case XH_IMU_v1_GYRO_RANGE_1000DPS:
      return 1000.0f;
    case XH_IMU_v1_GYRO_RANGE_500DPS:
      return 500.0f;
    case XH_IMU_v1_GYRO_RANGE_250DPS:
      return 250.0f;
    case XH_IMU_v1_GYRO_RANGE_125DPS:
      return 125.0f;
    default:
      return 0.0f;
  }
}

/* 满量程 g（按 AccelRange 枚举） */
float AccelFullScaleG(int32_t range)
{
  switch (range) {
    case XH_IMU_v1_ACCEL_RANGE_3G:
      return 3.0f;
    case XH_IMU_v1_ACCEL_RANGE_6G:
      return 6.0f;
    case XH_IMU_v1_ACCEL_RANGE_12G:
      return 12.0f;
    case XH_IMU_v1_ACCEL_RANGE_24G:
      return 24.0f;
    default:
      return 0.0f;
  }
}

bool GyroOdrValid(int32_t odr)
{
  return (odr >= 0x00) && (odr <= 0x07);
}

bool AccelOdrValid(int32_t odr)
{
  return (odr >= 0x05) && (odr <= 0x0D);
}

/* 有符号 16 位拼装（小端：低字节在前） */
int16_t AssembleLE(uint8_t lsb, uint8_t msb)
{
  return static_cast<int16_t>(static_cast<uint16_t>(lsb) |
                              (static_cast<uint16_t>(msb) << 8));
}

}  // namespace

namespace XH {
namespace IMU {
inline namespace v1 {

/* ------------------------------------------------------------------------- */
/* 构造                                                                      */
/* ------------------------------------------------------------------------- */
BMI088::BMI088(const Config &cfg)
    : Device(cfg.bus, cfg.gyro_cs, cfg.accel_cs, 2u, cfg.lock_timeout_ms),
      cfg_(cfg),
      gyro_id_(0u),
      accel_id_(0u),
      stats_()
{
}

BMI088::BMI088(BMI088 &&other) noexcept
    : Device(std::move(other)), /* 基类移交登记表项，other.Held() 立即变 false */
      cfg_(other.cfg_),
      gyro_id_(other.gyro_id_),
      accel_id_(other.accel_id_),
      stats_(other.stats_)
{
}

BMI088 &BMI088::operator=(BMI088 &&other) noexcept
{
  if (this == &other) {
    return *this;
  }
  Device::operator=(std::move(other));
  cfg_ = other.cfg_;
  gyro_id_ = other.gyro_id_;
  accel_id_ = other.accel_id_;
  stats_ = other.stats_;
  return *this;
}

/* ------------------------------------------------------------------------- */
/* 私有寄存器访问（假定调用方已持总线锁；逐字节事务）                         */
/* ------------------------------------------------------------------------- */

/* 陀螺读：地址拍 + 数据拍（数据在第二拍）。 */
XH_Status BMI088::GyroRead(uint8_t reg, uint8_t *val) const
{
  uint8_t junk = 0u;
  cfg_.gyro_cs.set(cfg_.gyro_cs.ctx, true);
  XH_Status st = BusByte(static_cast<uint8_t>(reg | kReadFlag), &junk);
  if (st == XH_STATUS_OK) {
    st = BusByte(kDummyTx, val);
  }
  cfg_.gyro_cs.set(cfg_.gyro_cs.ctx, false);
  return st;
}

/* 加速度读：地址拍 + 哑字节拍 + 数据拍（数据在第三拍）。 */
XH_Status BMI088::AccelRead(uint8_t reg, uint8_t *val) const
{
  uint8_t junk = 0u;
  cfg_.accel_cs.set(cfg_.accel_cs.ctx, true);
  XH_Status st = BusByte(static_cast<uint8_t>(reg | kReadFlag), &junk);
  if (st == XH_STATUS_OK) {
    st = BusByte(kDummyTx, &junk);
  }
  if (st == XH_STATUS_OK) {
    st = BusByte(kDummyTx, val);
  }
  cfg_.accel_cs.set(cfg_.accel_cs.ctx, false);
  return st;
}

/* 写：地址拍 + 数据拍（读标志位为 0；写不需要哑字节）。 */
XH_Status BMI088::GyroWrite(uint8_t reg, uint8_t val) const
{
  uint8_t junk = 0u;
  cfg_.gyro_cs.set(cfg_.gyro_cs.ctx, true);
  XH_Status st = BusByte(static_cast<uint8_t>(reg & 0x7Fu), &junk);
  if (st == XH_STATUS_OK) {
    st = BusByte(val, &junk);
  }
  cfg_.gyro_cs.set(cfg_.gyro_cs.ctx, false);
  return st;
}

XH_Status BMI088::AccelWrite(uint8_t reg, uint8_t val) const
{
  uint8_t junk = 0u;
  cfg_.accel_cs.set(cfg_.accel_cs.ctx, true);
  XH_Status st = BusByte(static_cast<uint8_t>(reg & 0x7Fu), &junk);
  if (st == XH_STATUS_OK) {
    st = BusByte(val, &junk);
  }
  cfg_.accel_cs.set(cfg_.accel_cs.ctx, false);
  return st;
}

/* ------------------------------------------------------------------------- */
/* Init：软复位 → CHIP_ID 校验 → 上电/量程/ODR → 回读校验                    */
/* ------------------------------------------------------------------------- */
XH_Status BMI088::Init()
{
  stats_ = Stats{};

  if (!Held()) {
    return XH_STATUS_BUSY; /* 同一物理 IMU 已被其他对象持有 */
  }
  if (!GyroOdrValid(static_cast<int32_t>(cfg_.gyro_odr)) ||
      !AccelOdrValid(static_cast<int32_t>(cfg_.accel_odr)) ||
      (GyroFullScaleDps(static_cast<int32_t>(cfg_.gyro_range)) <= 0.0f) ||
      (AccelFullScaleG(static_cast<int32_t>(cfg_.accel_range)) <= 0.0f)) {
    return XH_STATUS_ARG_ERR;
  }
  /* 通道类型必须显式标注（硬件外设 vs 软件模拟），非法值直接拒绝 */
  if ((cfg_.bus_kind != XH_IMU_v1_BUS_KIND_HARDWARE) &&
      (cfg_.bus_kind != XH_IMU_v1_BUS_KIND_SOFTWARE)) {
    return XH_STATUS_ARG_ERR;
  }
  const CsKind cs_kinds[2] = {cfg_.cs0_kind, cfg_.cs1_kind};
  for (uint32_t i = 0u; i < 2u; ++i) {
    if ((cs_kinds[i] != XH_IMU_v1_CS_KIND_HARDWARE) &&
        (cs_kinds[i] != XH_IMU_v1_CS_KIND_SOFTWARE)) {
      return XH_STATUS_ARG_ERR;
    }
  }

  XH_Status st = BusLock();
  if (st != XH_STATUS_OK) {
    ++stats_.lock_timeouts;
    return st;
  }

  /* ---- 陀螺 die ---- */
  st = GyroWrite(kGyroSoftreset, kSoftresetVal);
  if (st == XH_STATUS_OK) {
    BusDelayMs(kDelayAfterSoftresetMs);
  }

  uint8_t id = 0u;
  if (st == XH_STATUS_OK) {
    uint32_t tries = 0u;
    do {
      st = GyroRead(kGyroChipId, &id);
      ++tries;
    } while ((st == XH_STATUS_OK) && (id != kGyroIdValue) && (tries < kIdRetries));
    if ((st != XH_STATUS_OK) || (id != kGyroIdValue)) {
      ++stats_.id_mismatch;
      BusUnlock();
      return XH_STATUS_INIT_ERR;
    }
    gyro_id_ = id;
  }

  /* 上电后陀螺处于深度挂起：写 LPM1 进正常模式 */
  if (st == XH_STATUS_OK) {
    st = GyroWrite(kGyroLpm1, kGyroLpm1Normal);
  }
  if (st == XH_STATUS_OK) {
    BusDelayMs(kDelayAfterLpm1Ms);
    st = GyroWrite(kGyroRange, static_cast<uint8_t>(cfg_.gyro_range));
  }
  if (st == XH_STATUS_OK) {
    st = GyroWrite(kGyroBandwidth, static_cast<uint8_t>(cfg_.gyro_odr));
  }
  /* 回读校验：写入路径、读路径、量程编码三者都对才信 */
  if (st == XH_STATUS_OK) {
    uint8_t rb = 0u;
    st = GyroRead(kGyroRange, &rb);
    if ((st == XH_STATUS_OK) && (rb != static_cast<uint8_t>(cfg_.gyro_range))) {
      st = XH_STATUS_CHECK_ERR;
    }
  }

  /* ---- 加速度 die ---- */
  if (st == XH_STATUS_OK) {
    st = AccelWrite(kAccelSoftreset, kSoftresetVal);
  }
  if (st == XH_STATUS_OK) {
    BusDelayMs(kDelayAfterSoftresetMs);
    /* 软复位后首个访问丢弃：接口稳定（并兼容“复位后处于 I2C 模式需一次
       SPI 访问切回”的情形） */
    uint8_t discard = 0u;
    (void)AccelRead(kAccelChipId, &discard);
    BusDelayMs(kDelayAfterDummyReadMs);
  }

  if (st == XH_STATUS_OK) {
    uint32_t tries = 0u;
    do {
      st = AccelRead(kAccelChipId, &id);
      ++tries;
    } while ((st == XH_STATUS_OK) && (id != kAccelIdValue) && (tries < kIdRetries));
    if ((st != XH_STATUS_OK) || (id != kAccelIdValue)) {
      ++stats_.id_mismatch;
      BusUnlock();
      return XH_STATUS_INIT_ERR;
    }
    accel_id_ = id;
  }

  /* 上电：active 模式 → 打开加速度电源 */
  if (st == XH_STATUS_OK) {
    st = AccelWrite(kAccelPwrConf, kAccelPwrConfActive);
  }
  if (st == XH_STATUS_OK) {
    BusDelayMs(kDelayAfterPwrConfMs);
    st = AccelWrite(kAccelPwrCtrl, kAccelPwrCtrlOn);
  }
  if (st == XH_STATUS_OK) {
    BusDelayMs(kDelayAfterPwrCtrlMs);
    /* ACC_CONF = (bwp<<4)|odr，normal 滤波档 */
    const uint8_t conf =
        static_cast<uint8_t>((kAccelConfBwpNormal << 4) | static_cast<uint8_t>(cfg_.accel_odr));
    st = AccelWrite(kAccelConf, conf);
  }
  if (st == XH_STATUS_OK) {
    st = AccelWrite(kAccelRange, static_cast<uint8_t>(cfg_.accel_range));
  }
  /* 回读校验：量程、电源配置、ODR 全部到位（任何一处静默失效都在这里暴露） */
  if (st == XH_STATUS_OK) {
    uint8_t rb = 0u;
    st = AccelRead(kAccelRange, &rb);
    if ((st == XH_STATUS_OK) && (rb != static_cast<uint8_t>(cfg_.accel_range))) {
      st = XH_STATUS_CHECK_ERR;
    }
  }
  if (st == XH_STATUS_OK) {
    uint8_t rb = 0u;
    st = AccelRead(kAccelPwrConf, &rb);
    if ((st == XH_STATUS_OK) && (rb != kAccelPwrConfActive)) {
      st = XH_STATUS_CHECK_ERR;
    }
  }
  if (st == XH_STATUS_OK) {
    uint8_t rb = 0u;
    st = AccelRead(kAccelPwrCtrl, &rb);
    if ((st == XH_STATUS_OK) && (rb != kAccelPwrCtrlOn)) {
      st = XH_STATUS_CHECK_ERR;
    }
  }
  if (st == XH_STATUS_OK) {
    uint8_t rb = 0u;
    const uint8_t conf =
        static_cast<uint8_t>((kAccelConfBwpNormal << 4) | static_cast<uint8_t>(cfg_.accel_odr));
    st = AccelRead(kAccelConf, &rb);
    if ((st == XH_STATUS_OK) && (rb != conf)) {
      st = XH_STATUS_CHECK_ERR;
    }
  }

  BusUnlock();
  return st;
}

/* ------------------------------------------------------------------------- */
/* 数据读取                                                                  */
/* ------------------------------------------------------------------------- */

/* 陀螺三轴（假定已持锁）。 */
XH_Status BMI088::GyroAxes(float out[3]) const
{
  const float scale =
      GyroFullScaleDps(static_cast<int32_t>(cfg_.gyro_range)) * kDegToRad / kInt16Half;
  for (uint32_t axis = 0u; axis < 3u; ++axis) {
    uint8_t lsb = 0u;
    uint8_t msb = 0u;
    /* RATE LSB 读出后内部锁定对应 MSB：按 LSB→MSB 顺序读保证同组数据 */
    XH_Status st = GyroRead(static_cast<uint8_t>(kGyroRateXLsb + 2u * axis), &lsb);
    if (st == XH_STATUS_OK) {
      st = GyroRead(static_cast<uint8_t>(kGyroRateXLsb + 2u * axis + 1u), &msb);
    }
    if (st != XH_STATUS_OK) {
      return st;
    }
    out[axis] = static_cast<float>(AssembleLE(lsb, msb)) * scale;
  }
  return XH_STATUS_OK;
}

/* 加速度三轴（假定已持锁）。 */
XH_Status BMI088::AccelAxes(float out[3]) const
{
  const float scale =
      AccelFullScaleG(static_cast<int32_t>(cfg_.accel_range)) * kGravity / kInt16Half;
  for (uint32_t axis = 0u; axis < 3u; ++axis) {
    uint8_t lsb = 0u;
    uint8_t msb = 0u;
    XH_Status st = AccelRead(static_cast<uint8_t>(kAccelXLsb + 2u * axis), &lsb);
    if (st == XH_STATUS_OK) {
      st = AccelRead(static_cast<uint8_t>(kAccelXLsb + 2u * axis + 1u), &msb);
    }
    if (st != XH_STATUS_OK) {
      return st;
    }
    out[axis] = static_cast<float>(AssembleLE(lsb, msb)) * scale;
  }
  return XH_STATUS_OK;
}

/* 温度（假定已持锁；温度源在加速度 die 上）。 */
XH_Status BMI088::TemperatureLocked(float *out_c) const
{
  uint8_t msb = 0u;
  uint8_t lsb = 0u;
  XH_Status st = AccelRead(kAccelTempMsb, &msb);
  if (st == XH_STATUS_OK) {
    st = AccelRead(kAccelTempLsb, &lsb);
  }
  if (st != XH_STATUS_OK) {
    return st;
  }

  /* 11 位有符号：uint11 = (MSB<<3)|(LSB>>5)，>1023 减 2048 */
  const uint32_t uint11 =
      (static_cast<uint32_t>(msb) << 3) | (static_cast<uint32_t>(lsb) >> 5);
  int32_t int11 = static_cast<int32_t>(uint11);
  if (uint11 > 1023u) {
    int11 -= 2048;
  }
  *out_c = kTempOffsetC + static_cast<float>(int11) * kTempLsbC;
  return XH_STATUS_OK;
}

XH_Status BMI088::ReadGyro(float *gx, float *gy, float *gz)
{
  if ((gx == nullptr) || (gy == nullptr) || (gz == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  if (!Held()) {
    return XH_STATUS_BUSY;
  }

  const XH_Status st = BusLock();
  if (st != XH_STATUS_OK) {
    ++stats_.lock_timeouts;
    return st;
  }
  float out[3] = {0.0f, 0.0f, 0.0f};
  const XH_Status ret = GyroAxes(out);
  BusUnlock();

  if (ret != XH_STATUS_OK) {
    ++stats_.xfer_errors;
    return ret;
  }
  *gx = out[0];
  *gy = out[1];
  *gz = out[2];
  ++stats_.reads;
  return XH_STATUS_OK;
}

XH_Status BMI088::ReadAccel(float *ax, float *ay, float *az)
{
  if ((ax == nullptr) || (ay == nullptr) || (az == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  if (!Held()) {
    return XH_STATUS_BUSY;
  }

  const XH_Status st = BusLock();
  if (st != XH_STATUS_OK) {
    ++stats_.lock_timeouts;
    return st;
  }
  float out[3] = {0.0f, 0.0f, 0.0f};
  const XH_Status ret = AccelAxes(out);
  BusUnlock();

  if (ret != XH_STATUS_OK) {
    ++stats_.xfer_errors;
    return ret;
  }
  *ax = out[0];
  *ay = out[1];
  *az = out[2];
  ++stats_.reads;
  return XH_STATUS_OK;
}

XH_Status BMI088::ReadTemperature(float *out_c)
{
  if (out_c == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  if (!Held()) {
    return XH_STATUS_BUSY;
  }

  const XH_Status st = BusLock();
  if (st != XH_STATUS_OK) {
    ++stats_.lock_timeouts;
    return st;
  }
  float value = 0.0f;
  const XH_Status ret = TemperatureLocked(&value);
  BusUnlock();

  if (ret != XH_STATUS_OK) {
    ++stats_.xfer_errors;
    return ret;
  }
  *out_c = value;
  ++stats_.reads;
  return XH_STATUS_OK;
}

XH_Status BMI088::Read(Sample *out)
{
  if (out == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  if (!Held()) {
    return XH_STATUS_BUSY;
  }

  /* 整组读只取/放一次总线锁 */
  const XH_Status st = BusLock();
  if (st != XH_STATUS_OK) {
    ++stats_.lock_timeouts;
    return st;
  }

  XH_Status ret = GyroAxes(&out->gx);
  if (ret == XH_STATUS_OK) {
    ret = AccelAxes(&out->ax);
  }
  if (ret == XH_STATUS_OK) {
    ret = TemperatureLocked(&out->temperature);
  }
  BusUnlock();

  if (ret != XH_STATUS_OK) {
    ++stats_.xfer_errors;
    return ret;
  }
  ++stats_.reads;
  return XH_STATUS_OK;
}

XH_Status BMI088::GetStats(Stats *out)
{
  if (out == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  *out = stats_;
  return XH_STATUS_OK;
}

XH_Status BMI088::ChipIds(uint8_t *gyro_id, uint8_t *accel_id) const
{
  if ((gyro_id == nullptr) || (accel_id == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  *gyro_id = gyro_id_;
  *accel_id = accel_id_;
  return ((gyro_id_ == kGyroIdValue) && (accel_id_ == kAccelIdValue)) ? XH_STATUS_OK
                                                                       : XH_STATUS_INIT_ERR;
}

}  // namespace v1
}  // namespace IMU
}  // namespace XH
