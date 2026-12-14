/**
 * @file    xh_imu_bmi088.hpp
 * @brief   X-HiBer-Driver-IMU：BMI088 适配（覆写 Device 基类的型号子类）。
 *
 * BMI088 是双 die 器件（陀螺 + 加速度各自独立片选与寄存器空间）：
 *   - 陀螺 die（CSB1）：CHIP_ID=0x0F；读时序 reg|0x80 后数据在第二拍；
 *   - 加速度 die（CSB2）：CHIP_ID=0x1E；读时序 reg|0x80 后**必须先送一个哑
 *     字节**，数据在第三拍（数据手册 "SPI interface of accelerometer part"）。
 *
 * 关键实测结论（RM C 板）：**必须逐字节事务**——一次多字节 HAL 事务两颗 die
 * 都只回 0xFF；本驱动按 1 字节/次调用 BusByte。
 */
#ifndef XH_IMU_BMI088_HPP
#define XH_IMU_BMI088_HPP

#include "xh_imu.hpp"

namespace XH {
namespace IMU {
inline namespace v1 {

/**
 * @brief Bosch BMI088 六轴 IMU。
 *
 * 用法：
 * @code
 *   BMI088::Config cfg;
 *   cfg.bus = spi1_bus_ops;             // 见 BSP 或自行注入
 *   cfg.gyro_cs = gyro_cs_ops;          // CSB1
 *   cfg.accel_cs = accel_cs_ops;        // CSB2
 *   BMI088 imu(cfg);
 *   if (imu.Init() != XH_STATUS_OK) { ... }
 *   Sample s;
 *   imu.Read(&s);                       // m/s^2, rad/s, degC
 * @endcode
 */
class BMI088 : public Device {
 public:
  /** @brief 配置（对象结构体传参）。 */
  struct Config {
    /* 默认零初始化：`Config cfg;` 之后忘记赋值只会得到"参数非法"
       （Held()=false），而不是调用野指针。 */
    BusOps bus{};      /**< 必填：transfer/delay_ms 非空 */
    CsOps gyro_cs{};   /**< 必填：陀螺 die 片选（CSB1） */
    CsOps accel_cs{};  /**< 必填：加速度 die 片选（CSB2） */
    AccelRange accel_range = XH_IMU_v1_ACCEL_RANGE_3G;
    GyroRange gyro_range = XH_IMU_v1_GYRO_RANGE_2000DPS;
    GyroOdr gyro_odr = XH_IMU_v1_GYRO_ODR1000_BW116;
    AccelOdr accel_odr = XH_IMU_v1_ACCEL_ODR1600;
    uint32_t lock_timeout_ms = 50u;
    /* 通道类型必须显式标注：硬件外设快得多，软件模拟是兜底。
       软件总线用 X-HiBer-Driver-SoftwareSPI 注入。 */
    BusKind bus_kind = XH_IMU_v1_BUS_KIND_HARDWARE;
    CsKind cs0_kind = XH_IMU_v1_CS_KIND_HARDWARE;
    CsKind cs1_kind = XH_IMU_v1_CS_KIND_HARDWARE;
  };

  /** @brief 含参构造（登记独占；失败时 Held()=false，Init 返回 BUSY）。 */
  explicit BMI088(const Config &cfg);

  /** @brief 移动构造：连同独占登记与全部状态一起移交；源对象立即失效。 */
  BMI088(BMI088 &&other) noexcept;
  /** @brief 移动赋值：释放自己的登记后接管 other 的；自赋值无操作。 */
  BMI088 &operator=(BMI088 &&other) noexcept;

  XH_Status Init() override;
  XH_Status Read(Sample *out) override;
  XH_Status GetStats(Stats *out) override;
  const char *Model() const override { return "BMI088"; }
  /** @brief 能力：加速度 + 角速度 + 温度（无磁力计）。 */
  uint32_t Caps() const override
  {
    return XH_IMU_v1_CAP_ACCEL | XH_IMU_v1_CAP_GYRO | XH_IMU_v1_CAP_TEMP;
  }

  /* ---- 型号专属接口 ---- */

  /** @brief 只读陀螺（rad/s）。 */
  XH_Status ReadGyro(float *gx, float *gy, float *gz);

  /** @brief 只读加速度（m/s^2）。 */
  XH_Status ReadAccel(float *ax, float *ay, float *az);

  /** @brief 只读温度（degC；温度源在加速度 die 上）。 */
  XH_Status ReadTemperature(float *out_c);

  /**
   * @brief Init 校验通过后缓存的 CHIP_ID（陀螺应 0x0F，加速度应 0x1E）。
   * @note  Init 成功前返回 0。
   */
  XH_Status ChipIds(uint8_t *gyro_id, uint8_t *accel_id) const;

 private:
  /* 私有寄存器访问：**假定调用方已持总线锁**，自身不加锁（公开入口统一加）。 */
  XH_Status GyroRead(uint8_t reg, uint8_t *val) const;
  XH_Status AccelRead(uint8_t reg, uint8_t *val) const;
  XH_Status GyroWrite(uint8_t reg, uint8_t val) const;
  XH_Status AccelWrite(uint8_t reg, uint8_t val) const;

  /* 分量组读取（假定调用方已持总线锁）：拼装 + 物理单位换算。 */
  XH_Status GyroAxes(float out[3]) const;
  XH_Status AccelAxes(float out[3]) const;
  XH_Status TemperatureLocked(float *out_c) const;

  Config cfg_;
  uint8_t gyro_id_;
  uint8_t accel_id_;
  Stats stats_;
};

}  // namespace v1
}  // namespace IMU
}  // namespace XH

#endif /* XH_IMU_BMI088_HPP */
