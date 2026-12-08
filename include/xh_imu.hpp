/**
 * @file    xh_imu.hpp
 * @brief   X-HiBer-Driver-IMU 的权威接口（C++）：通用 Device 基类。
 *
 * 这是**默认接口**：用户直接用这里的类；xh_imu.h 里的 C 函数是浅封装兼容层。
 * 约定：无异常、无 RTTI、无动态分配（允许虚函数 —— 型号多态本来就是本库的
 * 设计要求：通用持有类 + 覆写基类的型号子类）。
 *
 * 持有模型：
 * @code
 *   XH::IMU::v1::BMI088::Config cfg;
 *   cfg.bus = ...; cfg.gyro_cs = ...; cfg.accel_cs = ...;
 *   XH::IMU::v1::BMI088 imu(cfg);          // 含参构造 + 独占登记
 *   if (imu.Init() != XH_STATUS_OK) { ... }
 *   XH::IMU::v1::Sample s;
 *   imu.Read(&s);
 * @endcode
 *
 * 通用持有（多态）：
 * @code
 *   XH::IMU::v1::Device &imu = bmi088_object;
 *   imu.Read(&s);
 * @endcode
 */
#ifndef XH_IMU_HPP
#define XH_IMU_HPP

#include "xh_imu.h"

namespace XH {
namespace IMU {
/** @brief 当前默认 API 版本；将来加 v2 时把 inline 从 v1 换成 v2 即可切换。 */
inline namespace v1 {

/* C 兼容层定义的 POD 在 C++ 命名空间里以别名复用（同一布局）。 */
using Sample = XH_IMU_v1_Sample;
using Stats = XH_IMU_v1_Stats;
using BusOps = XH_IMU_v1_BusOps;
using CsOps = XH_IMU_v1_CsOps;
using AccelRange = XH_IMU_v1_AccelRange;
using GyroRange = XH_IMU_v1_GyroRange;
using GyroOdr = XH_IMU_v1_GyroOdr;
using AccelOdr = XH_IMU_v1_AccelOdr;
using BusKind = XH_IMU_v1_BusKind;
using CsKind = XH_IMU_v1_CsKind;

/**
 * @brief 通用 IMU 基类（持有类）。
 *
 * 唯一性与独占：
 *   - 一个物理 IMU 由（总线事务入口 + 总线上下文 + 片选写入口 + 片选上下文）
 *     唯一确定；
 *   - 构造时登记：若已有对象持有相同（总线 + 任一片选），本次登记失败，
 *     Held() 为 false，Init() 返回 XH_STATUS_BUSY；
 *   - 析构时释放登记。
 *
 * 拷贝被禁止（会产生第二个持有者）。
 * 移动是**持有权移交**：编译器默认的移动只会搬 POD 字段，登记表里存的是
 * 对象地址，必须显式实现——移交登记表项，移动源立即失效（Held()=false），
 * 任何时刻仍然只有一个持有者。
 */
class Device {
 public:
  Device(const Device &) = delete;
  Device &operator=(const Device &) = delete;

  /** @brief 移动构造：接管 other 的独占登记与总线操作；other 立即失效。 */
  Device(Device &&other) noexcept;
  /** @brief 移动赋值：先释放自己原有的登记，再接管 other 的；自赋值无操作。 */
  Device &operator=(Device &&other) noexcept;

  /** @brief 析构：释放独占登记（虚析构，经由基类指针销毁也正确）。 */
  virtual ~Device();

  /** @brief 构造时的独占登记是否成功。 */
  bool Held() const { return held_; }

  /** @brief 硬件初始化（软复位、CHIP_ID 校验、量程/ODR 配置）。 */
  virtual XH_Status Init() = 0;

  /** @brief 读一组完整采样（物理单位）。 */
  virtual XH_Status Read(Sample *out) = 0;

  /** @brief 读运行统计（方法名用 GetStats：成员名 Stats 会遮蔽同名类型别名）。 */
  virtual XH_Status GetStats(Stats *out) = 0;

  /** @brief 型号名（静态字符串）。 */
  virtual const char *Model() const = 0;

 protected:
  /**
   * @brief 基类构造：校验操作指针并登记独占。
   * @param bus              总线操作（transfer/delay_ms 必填）
   * @param cs0              片选 0（BMI088：陀螺 die）
   * @param cs1              片选 1（cs_count=2 时必填；BMI088：加速度 die）
   * @param cs_count         片选个数（1..2）
   * @param lock_timeout_ms  bus.lock 非空时的等待上限
   */
  Device(const BusOps &bus, const CsOps &cs0, const CsOps &cs1, uint32_t cs_count,
         uint32_t lock_timeout_ms);

  /* ---- 子类可用的总线原语（一律不动片选；片选由子类管理） ---- */

  /** @brief 取总线锁（bus.lock 为空时恒成功）。超时原样返回状态码。 */
  XH_Status BusLock() const;
  /** @brief 放总线锁（bus.unlock 为空时空操作）。 */
  void BusUnlock() const;
  /** @brief 毫秒延时（Init 时序用；bus.delay_ms 必填）。 */
  void BusDelayMs(uint32_t ms) const;
  /** @brief 单字节全双工事务。 */
  XH_Status BusByte(uint8_t tx, uint8_t *rx) const;

  bool held_;               /**< 独占登记是否成功 */
  BusOps bus_;              /**< 总线操作副本 */
  uint32_t lock_timeout_ms_; /**< bus.lock 等待上限 */
};

}  // namespace v1
}  // namespace IMU
}  // namespace XH

#endif /* XH_IMU_HPP */
