/**
 * @file    xh_imu.cpp
 * @brief   X-HiBer-Driver-IMU 模块层：独占登记 + Device 基类实现 + C 兼容层。
 *
 * 独占登记（"一个 IMU 只能被一个对象持有"）的实现：
 *   - 静态登记表，每个条目记录 (bus.transfer, bus.ctx) 与全部 (cs.set, cs.ctx)；
 *   - 冲突判定：总线相同 **且** 任一片选相同 → 视为同一物理器件 → 拒绝登记；
 *   - 同一 SPI 总线上挂不同 IMU（片选不同）是合法的，不冲突；
 *   - 登记表操作用 XH_IrqSave/XH_IrqRestore 保护（任务/启动阶段皆可）。
 */
#include "xh_imu.h"
#include "xh_imu.hpp"
#include "xh_imu_bmi088.hpp"
#include "xh_imu_ist8310.hpp"

#include <new>

namespace {

constexpr uint32_t kMaxDevices = 4u;
constexpr uint32_t kMaxCsPerDevice = 2u;

/** @brief 一个已登记对象的物理身份。 */
struct ClaimEntry {
  bool used;
  uint8_t kind; /**< 0 = SPI（片选身份），1 = I2C（总线+地址身份） */
  const void *owner;
  XH_Status (*bus_fn)(void *, const uint8_t *, uint8_t *, uint32_t);
  void *bus_ctx;
  void (*cs_fn[kMaxCsPerDevice])(void *, bool);
  void *cs_ctx[kMaxCsPerDevice];
  uint32_t cs_count;
  /* I2C 身份：同一总线（写入口+上下文）上的同一 7 位地址 = 同一物理器件 */
  XH_Status (*i2c_write_regs)(void *, uint8_t, uint8_t, const uint8_t *, uint32_t);
  uint8_t i2c_addr;
};

ClaimEntry s_claims[kMaxDevices];

/** @brief 条目与给定片选是否指向同一物理引脚（写入口 + 上下文都相同）。 */
bool CsMatches(const ClaimEntry &e, const XH::IMU::v1::CsOps &cs)
{
  for (uint32_t i = 0u; i < e.cs_count; ++i) {
    if ((e.cs_fn[i] == cs.set) && (e.cs_ctx[i] == cs.ctx)) {
      return true;
    }
  }
  return false;
}

/** @brief 两个对象是否指向同一物理 IMU（总线相同且片选有交集）。 */
bool Conflicts(const ClaimEntry &e, const XH::IMU::v1::BusOps &bus,
               const XH::IMU::v1::CsOps &cs0, const XH::IMU::v1::CsOps &cs1, uint32_t cs_count)
{
  if (e.kind != 0u) {
    return false; /* 另一个是 I2C 器件，身份空间不相交 */
  }
  if ((e.bus_fn != bus.transfer) || (e.bus_ctx != bus.ctx)) {
    return false;
  }
  if (CsMatches(e, cs0)) {
    return true;
  }
  if ((cs_count > 1u) && CsMatches(e, cs1)) {
    return true;
  }
  return false;
}

/** @brief 同一 I2C 总线（写入口 + 上下文）上的同一地址即同一物理器件。 */
bool ConflictsI2c(const ClaimEntry &e, const XH::IMU::v1::I2cOps &i2c)
{
  if (e.kind != 1u) {
    return false; /* 另一个是 SPI 器件，身份空间不相交 */
  }
  return (e.i2c_write_regs == i2c.write_regs) && (e.bus_ctx == i2c.ctx) &&
         (e.i2c_addr == i2c.dev_addr);
}

/** @brief 释放 owner 名下的登记（析构与移动赋值共用）。 */
void ReleaseClaim(const void *owner)
{
  const uint32_t token = XH_IrqSave();
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (s_claims[i].used && (s_claims[i].owner == owner)) {
      s_claims[i] = ClaimEntry{};
      break;
    }
  }
  XH_IrqRestore(token);
}

/** @brief 把登记表项的持有者从 from 移交给 to；成功返回 true。 */
bool TransferClaim(const void *from, void *to)
{
  bool moved = false;
  const uint32_t token = XH_IrqSave();
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (s_claims[i].used && (s_claims[i].owner == from)) {
      s_claims[i].owner = to;
      moved = true;
      break;
    }
  }
  XH_IrqRestore(token);
  return moved;
}

}  // namespace

namespace XH {
namespace IMU {
inline namespace v1 {

/* ------------------------------------------------------------------------- */
/* Device 基类                                                               */
/* ------------------------------------------------------------------------- */
Device::Device(const BusOps &bus, const CsOps &cs0, const CsOps &cs1, uint32_t cs_count,
               uint32_t lock_timeout_ms)
    : held_(false), is_i2c_(false), lock_timeout_ms_(lock_timeout_ms), ops_()
{
  ops_.bus = bus;
  /* 参数校验：transfer/delay_ms 必填；片选 1..2 个且 set 必填 */
  if ((ops_.bus.transfer == nullptr) || (ops_.bus.delay_ms == nullptr) ||
      (cs_count == 0u) || (cs_count > kMaxCsPerDevice)) {
    return;
  }
  const CsOps cs[kMaxCsPerDevice] = {cs0, cs1};
  for (uint32_t i = 0u; i < cs_count; ++i) {
    if (cs[i].set == nullptr) {
      return;
    }
  }

  const uint32_t token = XH_IrqSave();

  /* 冲突检查：同一物理器件已被别的对象持有 → 登记失败 */
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (s_claims[i].used && Conflicts(s_claims[i], ops_.bus, cs0, cs1, cs_count)) {
      XH_IrqRestore(token);
      return;
    }
  }
  /* 找空位登记 */
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (!s_claims[i].used) {
      s_claims[i] = ClaimEntry{};
      s_claims[i].used = true;
      s_claims[i].kind = 0u;
      s_claims[i].owner = this;
      s_claims[i].bus_fn = ops_.bus.transfer;
      s_claims[i].bus_ctx = ops_.bus.ctx;
      s_claims[i].cs_count = cs_count;
      for (uint32_t j = 0u; j < cs_count; ++j) {
        s_claims[i].cs_fn[j] = cs[j].set;
        s_claims[i].cs_ctx[j] = cs[j].ctx;
      }
      held_ = true;
      break;
    }
  }

  XH_IrqRestore(token);
}

Device::Device(const I2cOps &i2c, uint32_t lock_timeout_ms)
    : held_(false), is_i2c_(true), lock_timeout_ms_(lock_timeout_ms), ops_()
{
  ops_.i2c = i2c;
  /* write_regs/read_regs/delay_ms 必填；7 位地址有效（0 表示未填） */
  if ((ops_.i2c.write_regs == nullptr) || (ops_.i2c.read_regs == nullptr) ||
      (ops_.i2c.delay_ms == nullptr) || (ops_.i2c.dev_addr == 0u)) {
    return;
  }

  const uint32_t token = XH_IrqSave();
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (s_claims[i].used && ConflictsI2c(s_claims[i], ops_.i2c)) {
      XH_IrqRestore(token);
      return; /* 同一 I2C 地址已被别的对象持有 */
    }
  }
  for (uint32_t i = 0u; i < kMaxDevices; ++i) {
    if (!s_claims[i].used) {
      s_claims[i] = ClaimEntry{};
      s_claims[i].used = true;
      s_claims[i].kind = 1u;
      s_claims[i].owner = this;
      s_claims[i].bus_ctx = ops_.i2c.ctx;
      s_claims[i].i2c_write_regs = ops_.i2c.write_regs;
      s_claims[i].i2c_addr = ops_.i2c.dev_addr;
      held_ = true;
      break;
    }
  }
  XH_IrqRestore(token);
}

Device::~Device()
{
  ReleaseClaim(static_cast<const void *>(this));
}

Device::Device(Device &&other) noexcept
    : held_(false),
      is_i2c_(other.is_i2c_),
      lock_timeout_ms_(other.lock_timeout_ms_),
      ops_()
{
  /* 联合体只能复制"活着"的那一半：按 other 的总线类型选一个成员 */
  if (other.is_i2c_) {
    ops_.i2c = other.ops_.i2c;
  } else {
    ops_.bus = other.ops_.bus;
  }
  /* 接管 other 的登记：登记表里存的是对象地址，这里显式改写持有者 */
  if (other.held_ && TransferClaim(static_cast<const void *>(&other), this)) {
    held_ = true;
    other.held_ = false;
  }
  /* 移动源立即失效：所有公开入口都以 Held() 把门，它从此只剩析构是安全的 */
  /* 移动源已失效：把操作存储显式清零即可（此后 is_i2c_ 为 false，union 不再被使用） */
  other.ops_.bus = BusOps{};
  other.is_i2c_ = false;
  other.lock_timeout_ms_ = 0u;
}

Device &Device::operator=(Device &&other) noexcept
{
  if (this == &other) {
    return *this;
  }
  /* 1) 释放自己原有的登记（若持有另一颗 IMU） */
  ReleaseClaim(static_cast<const void *>(this));
  held_ = false;

  /* 2) 接管 other 的登记与操作（联合体按总线类型复制对应成员） */
  is_i2c_ = other.is_i2c_;
  if (other.is_i2c_) {
    ops_.i2c = other.ops_.i2c;
  } else {
    ops_.bus = other.ops_.bus;
  }
  lock_timeout_ms_ = other.lock_timeout_ms_;
  if (other.held_ && TransferClaim(static_cast<const void *>(&other), this)) {
    held_ = true;
    other.held_ = false;
  }
  /* 移动源已失效：把操作存储显式清零即可（此后 is_i2c_ 为 false，union 不再被使用） */
  other.ops_.bus = BusOps{};
  other.is_i2c_ = false;
  other.lock_timeout_ms_ = 0u;
  return *this;
}

XH_Status Device::BusLock() const
{
  if (ops_.bus.lock == nullptr) {
    return XH_STATUS_OK;
  }
  return ops_.bus.lock(ops_.bus.ctx, lock_timeout_ms_);
}

void Device::BusUnlock() const
{
  if (ops_.bus.unlock != nullptr) {
    ops_.bus.unlock(ops_.bus.ctx);
  }
}

void Device::BusDelayMs(uint32_t ms) const
{
  ops_.bus.delay_ms(ops_.bus.ctx, ms);
}

XH_Status Device::BusByte(uint8_t tx, uint8_t *rx) const
{
  return ops_.bus.transfer(ops_.bus.ctx, &tx, rx, 1u);
}

/* ---- I2C 原语（寄存器地址拼在首字节，等价 HAL_I2C_Mem_Write/Mem_Read） ---- */

XH_Status Device::I2cWriteReg(uint8_t reg, uint8_t val) const
{
  if (ops_.i2c.write_regs == nullptr) {
    return XH_STATUS_STATE_ERR;
  }
  return ops_.i2c.write_regs(ops_.i2c.ctx, ops_.i2c.dev_addr, reg, &val, 1u);
}

XH_Status Device::I2cReadRegs(uint8_t reg, uint8_t *buf, uint32_t n) const
{
  if ((ops_.i2c.read_regs == nullptr) || (buf == nullptr) || (n == 0u)) {
    return XH_STATUS_ARG_ERR;
  }
  return ops_.i2c.read_regs(ops_.i2c.ctx, ops_.i2c.dev_addr, reg, buf, n);
}

XH_Status Device::I2cReadReg(uint8_t reg, uint8_t *val) const
{
  return I2cReadRegs(reg, val, 1u);
}

XH_Status Device::I2cLock() const
{
  if (ops_.i2c.lock == nullptr) {
    return XH_STATUS_OK;
  }
  return ops_.i2c.lock(ops_.i2c.ctx, lock_timeout_ms_);
}

void Device::I2cUnlock() const
{
  if (ops_.i2c.unlock != nullptr) {
    ops_.i2c.unlock(ops_.i2c.ctx);
  }
}

void Device::I2cDelayMs(uint32_t ms) const
{
  if (ops_.i2c.delay_ms != nullptr) {
    ops_.i2c.delay_ms(ops_.i2c.ctx, ms);
  }
}

}  // namespace v1
}  // namespace IMU
}  // namespace XH

/* =========================================================================== */
/* C 兼容层                                                                    */
/* =========================================================================== */
extern "C" {

const char *XH_IMU_v1_Version(void)
{
  return XH_IMU_VERSION_STRING_VALUE;
}

uint32_t XH_IMU_v1_SizeOf(int32_t type)
{
  if (type == (int32_t)XH_IMU_v1_TYPE_BMI088) {
    return static_cast<uint32_t>(sizeof(XH::IMU::v1::BMI088));
  }
  if (type == (int32_t)XH_IMU_v1_TYPE_IST8310) {
    return static_cast<uint32_t>(sizeof(XH::IMU::v1::IST8310));
  }
  return 0u;
}

XH_Status XH_IMU_v1_Create(void *storage, size_t storage_size,
                           const XH_IMU_v1_Config *cfg, XH_IMU_v1_Handle *out)
{
  if ((cfg == nullptr) || (out == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  if ((cfg->type != (int32_t)XH_IMU_v1_TYPE_BMI088) &&
      (cfg->type != (int32_t)XH_IMU_v1_TYPE_IST8310)) {
    return XH_STATUS_NOT_SUPPORT;
  }
  if (storage == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  if ((reinterpret_cast<uintptr_t>(storage) % XH_IMU_v1_STORAGE_ALIGN) != 0u) {
    return XH_STATUS_ARG_ERR;
  }
  if (storage_size < XH_IMU_v1_SizeOf(cfg->type)) {
    return XH_STATUS_SIZE_ERR;
  }

  if (cfg->type == (int32_t)XH_IMU_v1_TYPE_IST8310) {
    /* I2C 磁力计：总线 + 可选复位脚 */
    XH::IMU::v1::IST8310::Config ic;
    ic.i2c = cfg->i2c;
    ic.reset = cfg->reset;
    ic.lock_timeout_ms = cfg->lock_timeout_ms;
    auto *mag = new (storage) XH::IMU::v1::IST8310(ic);
    *out = reinterpret_cast<XH_IMU_v1_Handle>(static_cast<XH::IMU::v1::Device *>(mag));
    return XH_STATUS_OK;
  }

  /* C 配置 → C++ 配置（BMI088） */
  XH::IMU::v1::BMI088::Config cc;
  cc.bus = cfg->bus;
  cc.gyro_cs = cfg->cs0;
  cc.accel_cs = cfg->cs1;
  cc.accel_range = static_cast<XH::IMU::v1::AccelRange>(cfg->accel_range);
  cc.gyro_range = static_cast<XH::IMU::v1::GyroRange>(cfg->gyro_range);
  cc.gyro_odr = static_cast<XH::IMU::v1::GyroOdr>(cfg->gyro_odr);
  cc.accel_odr = static_cast<XH::IMU::v1::AccelOdr>(cfg->accel_odr);
  cc.lock_timeout_ms = cfg->lock_timeout_ms;
  cc.bus_kind = static_cast<XH::IMU::v1::BusKind>(cfg->bus_kind);
  cc.cs0_kind = static_cast<XH::IMU::v1::CsKind>(cfg->cs0_kind);
  cc.cs1_kind = static_cast<XH::IMU::v1::CsKind>(cfg->cs1_kind);

  /* placement 构造：不做任何动态分配 */
  auto *imu = new (storage) XH::IMU::v1::BMI088(cc);
  *out = reinterpret_cast<XH_IMU_v1_Handle>(static_cast<XH::IMU::v1::Device *>(imu));
  return XH_STATUS_OK;
}

void XH_IMU_v1_Destroy(XH_IMU_v1_Handle imu)
{
  if (imu != nullptr) {
    auto *dev = reinterpret_cast<XH::IMU::v1::Device *>(imu);
    dev->~Device(); /* 显式虚析构：释放登记；存储是调用者的，绝不 free/delete */
  }
}

uint32_t XH_IMU_v1_Held(XH_IMU_v1_Handle imu)
{
  if (imu == nullptr) {
    return 0u;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->Held() ? 1u : 0u;
}

XH_Status XH_IMU_v1_Init(XH_IMU_v1_Handle imu)
{
  if (imu == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->Init();
}

XH_Status XH_IMU_v1_Read(XH_IMU_v1_Handle imu, XH_IMU_v1_Sample *out)
{
  if (imu == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->Read(out);
}

XH_Status XH_IMU_v1_GetStats(XH_IMU_v1_Handle imu, XH_IMU_v1_Stats *out)
{
  if (imu == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->GetStats(out);
}

const char *XH_IMU_v1_Model(XH_IMU_v1_Handle imu)
{
  if (imu == nullptr) {
    return nullptr;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->Model();
}

XH_Status XH_IMU_v1_BMI088_ChipIds(XH_IMU_v1_Handle imu, uint8_t *gyro_id, uint8_t *accel_id)
{
  /* 本函数只对 XH_IMU_v1_TYPE_BMI088 建立的句柄有意义；
     Create 时型号已定，这里直接按登记型号解释（无 RTTI 依赖）。 */
  if ((imu == nullptr) || (gyro_id == nullptr) || (accel_id == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  auto *bmi = reinterpret_cast<XH::IMU::v1::BMI088 *>(imu);
  return bmi->ChipIds(gyro_id, accel_id);
}

XH_Status XH_IMU_v1_ReadMag(XH_IMU_v1_Handle imu, float *mx, float *my, float *mz)
{
  if ((imu == nullptr) || (mx == nullptr) || (my == nullptr) || (mz == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->ReadMag(mx, my, mz);
}

uint32_t XH_IMU_v1_GetCaps(XH_IMU_v1_Handle imu)
{
  if (imu == nullptr) {
    return 0u;
  }
  return reinterpret_cast<XH::IMU::v1::Device *>(imu)->Caps();
}

XH_Status XH_IMU_v1_IST8310_ChipId(XH_IMU_v1_Handle imu, uint8_t *who_am_i)
{
  if ((imu == nullptr) || (who_am_i == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  auto *mag = reinterpret_cast<XH::IMU::v1::IST8310 *>(imu);
  return mag->ChipId(who_am_i);
}

}  // extern "C"
