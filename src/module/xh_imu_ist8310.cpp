/**
 * @file    xh_imu_ist8310.cpp
 * @brief   IST8310 三轴磁力计（I2C）实现：初始化序列、单次测量触发、磁场换算。
 *
 * 寄存器（数据手册）：
 *   0x00 WHO_AM_I（0x10）
 *   0x02 STATUS（bit0 = 数据就绪）
 *   0x03..0x08 X/Y/Z 各 16 位小端
 *   0x0A CNTL1（0x0B = 单次测量模式 + 相关位）
 *   0x0B CNTL2（0x08 = 软复位/模式位）
 *   0x41 平均采样（0x09 = 16 次平均）
 *   0x42 脉冲时长（0xC0）
 *
 * 数值：1 LSB = 0.3 uT。
 */
#include "xh_imu_ist8310.hpp"

namespace XH {
namespace IMU {
inline namespace v1 {

namespace {

constexpr uint8_t kRegWhoAmI = 0x00u;
constexpr uint8_t kRegStatus = 0x02u;
constexpr uint8_t kRegDataStart = 0x03u;
constexpr uint8_t kRegCntl1 = 0x0Au;
constexpr uint8_t kRegCntl2 = 0x0Bu;
constexpr uint8_t kRegAvg = 0x41u;
constexpr uint8_t kRegPd = 0x42u;

constexpr uint8_t kWhoAmIValue = 0x10u;
constexpr uint8_t kStatusDataReady = 0x01u;

/** 单次测量模式的 CNTL1 写值（同参考实现：0x0B）。 */
constexpr uint8_t kCntl1Single = 0x0Bu;

/** 初始化写入表：寄存器、值；每写一条即回读校验。 */
struct InitEntry {
  uint8_t reg;
  uint8_t val;
};
constexpr InitEntry kInitTable[] = {
    {kRegCntl2, 0x08u},
    {kRegAvg, 0x09u},
    {kRegPd, 0xC0u},
    {kRegCntl1, kCntl1Single},
};

/** 1 LSB = 0.3 uT */
constexpr float kUtPerLsb = 0.3f;

/** 复位脉宽（毫秒）：RSTN 低电平保持时间与释放后稳定时间。 */
constexpr uint32_t kResetHoldMs = 50u;

constexpr uint32_t kDataBytes = 6u;

}  // namespace

IST8310::IST8310(const Config &cfg)
    : Device(cfg.i2c, cfg.lock_timeout_ms),
      reset_(cfg.reset),
      measure_timeout_ms_(cfg.measure_timeout_ms),
      poll_interval_ms_(cfg.poll_interval_ms),
      who_am_i_(0u),
      stats_()
{
}

IST8310::IST8310(IST8310 &&other) noexcept
    : Device(static_cast<Device &&>(other)),
      reset_(other.reset_),
      measure_timeout_ms_(other.measure_timeout_ms_),
      poll_interval_ms_(other.poll_interval_ms_),
      who_am_i_(other.who_am_i_),
      stats_(other.stats_)
{
  other.who_am_i_ = 0u;
  other.stats_ = Stats{};
}

IST8310 &IST8310::operator=(IST8310 &&other) noexcept
{
  if (this == &other) {
    return *this;
  }
  Device::operator=(static_cast<Device &&>(other));
  reset_ = other.reset_;
  measure_timeout_ms_ = other.measure_timeout_ms_;
  poll_interval_ms_ = other.poll_interval_ms_;
  who_am_i_ = other.who_am_i_;
  stats_ = other.stats_;
  other.who_am_i_ = 0u;
  other.stats_ = Stats{};
  return *this;
}

XH_Status IST8310::ReadRegsLocked(uint8_t reg, uint8_t *buf, uint32_t n) const
{
  const XH_Status st = I2cReadRegs(reg, buf, n);
  if (st != XH_STATUS_OK) {
    const_cast<IST8310 *>(this)->stats_.xfer_errors++;
  }
  return st;
}

XH_Status IST8310::WriteRegLocked(uint8_t reg, uint8_t val) const
{
  const XH_Status st = I2cWriteReg(reg, val);
  if (st != XH_STATUS_OK) {
    const_cast<IST8310 *>(this)->stats_.xfer_errors++;
  }
  return st;
}

XH_Status IST8310::WriteVerifyLocked(uint8_t reg, uint8_t val)
{
  XH_Status st = WriteRegLocked(reg, val);
  if (st != XH_STATUS_OK) {
    return st;
  }
  I2cDelayMs(1u);
  uint8_t rb = 0u;
  st = ReadRegsLocked(reg, &rb, 1u);
  if (st != XH_STATUS_OK) {
    return st;
  }
  I2cDelayMs(1u);
  if (rb != val) {
    return XH_STATUS_CHECK_ERR; /* 写不进/被器件改写：明确报错，不静默继续 */
  }
  return XH_STATUS_OK;
}

XH_Status IST8310::Init()
{
  if (!Held()) {
    return XH_STATUS_BUSY;
  }
  const XH_Status lock = I2cLock();
  if (lock != XH_STATUS_OK) {
    stats_.lock_timeouts++;
    return lock;
  }

  /* 1) 硬件复位（复位脚已接时才会真正动作；未接则依赖器件上电默认态） */
  if (reset_.write != nullptr) {
    reset_.write(reset_.ctx, false); /* 拉低 = 复位有效 */
    I2cDelayMs(kResetHoldMs);
    reset_.write(reset_.ctx, true); /* 释放 */
    I2cDelayMs(kResetHoldMs);
  }

  /* 2) WHO_AM_I 校验：认不出器件就不要继续写配置 */
  uint8_t id = 0u;
  XH_Status st = ReadRegsLocked(kRegWhoAmI, &id, 1u);
  if (st != XH_STATUS_OK) {
    I2cUnlock();
    return st;
  }
  who_am_i_ = id;
  if (id != kWhoAmIValue) {
    stats_.id_mismatch++;
    I2cUnlock();
    return XH_STATUS_NOT_SUPPORT;
  }

  /* 3) 逐条写配置并回读校验 */
  for (const InitEntry &e : kInitTable) {
    st = WriteVerifyLocked(e.reg, e.val);
    if (st != XH_STATUS_OK) {
      I2cUnlock();
      return st;
    }
  }

  I2cUnlock();
  return XH_STATUS_OK;
}

XH_Status IST8310::TriggerAndWaitLocked()
{
  /* 单次测量：重写 CNTL1 触发一次新转换（器件转换完自动结束，不连续采样） */
  XH_Status st = WriteRegLocked(kRegCntl1, kCntl1Single);
  if (st != XH_STATUS_OK) {
    return st;
  }
  const uint32_t interval = poll_interval_ms_;
  const uint32_t limit = measure_timeout_ms_;
  for (uint32_t waited = 0u;; waited += interval) {
    if (interval != 0u) {
      I2cDelayMs(interval);
    }
    uint8_t status = 0u;
    st = ReadRegsLocked(kRegStatus, &status, 1u);
    if (st != XH_STATUS_OK) {
      return st;
    }
    if ((status & kStatusDataReady) != 0u) {
      return XH_STATUS_OK;
    }
    if ((interval == 0u) || (waited >= limit)) {
      return XH_STATUS_TIMEOUT;
    }
  }
}

XH_Status IST8310::ReadMag(float *mx, float *my, float *mz)
{
  if ((mx == nullptr) || (my == nullptr) || (mz == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  if (!Held()) {
    return XH_STATUS_BUSY;
  }
  const XH_Status lock = I2cLock();
  if (lock != XH_STATUS_OK) {
    stats_.lock_timeouts++;
    return lock;
  }

  XH_Status st = TriggerAndWaitLocked();
  if (st != XH_STATUS_OK) {
    I2cUnlock();
    return st;
  }

  uint8_t buf[kDataBytes] = {0};
  st = ReadRegsLocked(kRegDataStart, buf, kDataBytes);
  if (st != XH_STATUS_OK) {
    I2cUnlock();
    return st;
  }
  I2cUnlock();

  /* 16 位小端（低字节在前），按 0.3 uT/LSB 换算 */
  const int16_t rx = static_cast<int16_t>(static_cast<uint16_t>(buf[0]) |
                                          (static_cast<uint16_t>(buf[1]) << 8));
  const int16_t ry = static_cast<int16_t>(static_cast<uint16_t>(buf[2]) |
                                          (static_cast<uint16_t>(buf[3]) << 8));
  const int16_t rz = static_cast<int16_t>(static_cast<uint16_t>(buf[4]) |
                                          (static_cast<uint16_t>(buf[5]) << 8));
  *mx = static_cast<float>(rx) * kUtPerLsb;
  *my = static_cast<float>(ry) * kUtPerLsb;
  *mz = static_cast<float>(rz) * kUtPerLsb;
  stats_.reads++;
  return XH_STATUS_OK;
}

XH_Status IST8310::Read(Sample *out)
{
  (void)out;
  /* 磁力计不提供加速度/角速度：明确报不支持，而不是填 0 让人误读 */
  return XH_STATUS_NOT_SUPPORT;
}

XH_Status IST8310::GetStats(Stats *out)
{
  if (out == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  *out = stats_;
  return XH_STATUS_OK;
}

XH_Status IST8310::ChipId(uint8_t *who_am_i) const
{
  if (who_am_i == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  *who_am_i = who_am_i_;
  return XH_STATUS_OK;
}

}  // namespace v1
}  // namespace IMU
}  // namespace XH
