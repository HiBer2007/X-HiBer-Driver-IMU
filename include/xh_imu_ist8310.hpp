/**
 * @file    xh_imu_ist8310.hpp
 * @brief   X-HiBer-Driver-IMU：iSentek IST8310 三轴磁力计（I2C 模式）。
 *
 * 器件契约（以 IST8310 数据手册与 RoboMaster 参考实现为准）：
 *   - 7 位 I2C 地址 0x0E，最高 400 kHz，支持 8 位寄存器地址的 Mem 读写；
 *   - WHO_AM_I(0x00) = 0x10；
 *   - 初始化：写 CNTL2(0x0B)=0x08、AVG(0x41)=0x09、PD(0x42)=0xC0、
 *     CNTL1(0x0A)=0x0B，**每条写后回读校验**（写不进去就报错，不静默忽略）；
 *   - 数据：从 0x03 起连续 6 字节，X/Y/Z 各 16 位**小端**（低字节在前），
 *     灵敏度 0.3 uT/LSB；
 *   - 状态：STATUS(0x02) bit0 = 单次转换完成（data ready）；
 *   - 工作方式：单次测量——每次读数前重写 CNTL1 触发一次新转换，
 *     再轮询 STATUS 等待完成，因此每次 `ReadMag` 都是**新数据**，不是缓存值。
 *
 * 与惯性器件的差异：本器件只提供磁场，`Read()` 返回
 * XH_STATUS_NOT_SUPPORT；磁场走 `ReadMag()`（uT）。能力位为 CAP_MAG。
 *
 * 用法：
 * @code
 *   IST8310::Config cfg;
 *   cfg.i2c      = i2c_ops;            // 必填：write/read/delay_ms + dev_addr=0x0E
 *   cfg.reset    = rstn_ops;           // 可选：RSTN 脚（低有效复位）
 *   IST8310 mag(cfg);
 *   if (mag.Init() != XH_STATUS_OK) { ... }
 *   float mx, my, mz;
 *   mag.ReadMag(&mx, &my, &mz);        // uT
 * @endcode
 */
#ifndef XH_IMU_IST8310_HPP
#define XH_IMU_IST8310_HPP

#include "xh_imu.hpp"

namespace XH {
namespace IMU {
inline namespace v1 {

/** @brief iSentek IST8310 三轴磁力计（I2C）。 */
class IST8310 : public Device {
 public:
  /** @brief 配置（对象结构体传参）。 */
  struct Config {
    /* 默认零初始化：`Config cfg;` 之后不赋值也不会拿到野指针，
       未填的 i2c 会在构造时被判为参数非法（Held()=false），
       未填的 reset 视为"没有复位脚"。 */
    I2cOps i2c{};   /**< 必填：read_regs/write_regs/delay_ms 非空，dev_addr = 0x0E */
    PinOps reset{}; /**< 可选：RSTN 复位脚（write(false) 拉低复位） */
    uint32_t lock_timeout_ms = 50u;
    /** @brief 单次转换等待上限（16 次平均 + 200us 脉冲下典型 < 10 ms）。 */
    uint32_t measure_timeout_ms = 20u;
    /** @brief 轮询间隔（毫秒）；0 表示只查一次，不等待。 */
    uint32_t poll_interval_ms = 1u;
  };

  /** @brief 含参构造（登记独占；失败时 Held()=false，Init 返回 BUSY）。 */
  explicit IST8310(const Config &cfg);

  /** @brief 移动构造：连同独占登记与全部状态一起移交；源对象立即失效。 */
  IST8310(IST8310 &&other) noexcept;
  /** @brief 移动赋值：释放自己的登记后接管 other 的；自赋值无操作。 */
  IST8310 &operator=(IST8310 &&other) noexcept;

  XH_Status Init() override;
  /** @brief 本型号无惯性量：恒返回 XH_STATUS_NOT_SUPPORT。 */
  XH_Status Read(Sample *out) override;
  XH_Status ReadMag(float *mx, float *my, float *mz) override;
  XH_Status GetStats(Stats *out) override;
  const char *Model() const override { return "IST8310"; }
  /** @brief 能力：仅磁力计（无加速度/角速度/温度）。 */
  uint32_t Caps() const override { return XH_IMU_v1_CAP_MAG; }

  /* ---- 型号专属接口 ---- */

  /** @brief Init 校验通过后缓存的 WHO_AM_I（应为 0x10）。 */
  XH_Status ChipId(uint8_t *who_am_i) const;

 private:
  /* 私有寄存器访问：**假定调用方已持总线锁**，自身不加锁。 */
  XH_Status ReadRegsLocked(uint8_t reg, uint8_t *buf, uint32_t n) const;
  XH_Status WriteRegLocked(uint8_t reg, uint8_t val) const;
  /** @brief 写并回读校验（Init 用）。 */
  XH_Status WriteVerifyLocked(uint8_t reg, uint8_t val);
  /** @brief 触发一次单次测量并等待数据就绪。 */
  XH_Status TriggerAndWaitLocked();

  /* 只保留运行期真正需要的量：总线操作在基类的联合体里（与 SPI 共用一份），
     这里不再复存整份 Config，否则每个对象的存储开销白白翻倍。 */
  PinOps reset_;                /**< 可选复位脚副本 */
  uint32_t measure_timeout_ms_; /**< 单次转换等待上限 */
  uint32_t poll_interval_ms_;   /**< 状态轮询间隔 */
  uint8_t who_am_i_;            /**< Init 校验通过的 WHO_AM_I */
  Stats stats_;
};

}  // namespace v1
}  // namespace IMU
}  // namespace XH

#endif /* XH_IMU_IST8310_HPP */
