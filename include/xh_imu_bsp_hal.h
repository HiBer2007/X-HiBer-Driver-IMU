/**
 * @file    xh_imu_bsp_hal.h
 * @brief   X-HiBer-Driver-IMU 的 STM32 HAL1 BSP：现成的 SPI 总线/片选操作。
 *
 * 用法（上下文存储由调用者持有，BSP 只填函数指针）：
 * @code
 *   static XH_IMU_BSP_v1_SpiCtx spi_ctx = { &hspi1, 10u };
 *   static XH_IMU_BSP_v1_CsCtx  gyro_cs_ctx  = { CS1_GYRO_GPIO_Port,  CS1_GYRO_Pin };
 *   static XH_IMU_BSP_v1_CsCtx  accel_cs_ctx = { CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin };
 *   XH_IMU_v1_BusOps bus;
 *   XH_IMU_v1_CsOps  gyro_cs, accel_cs;
 *   XH_IMU_BSP_v1_SpiBus(&spi_ctx, &bus);
 *   XH_IMU_BSP_v1_Cs(&gyro_cs_ctx, &gyro_cs);
 *   XH_IMU_BSP_v1_Cs(&accel_cs_ctx, &accel_cs);
 *   // 多线程共享总线时自行替换 bus.lock / bus.unlock
 * @endcode
 *
 * 只有工程里能找到 stm32f4xx_hal.h 时本头文件才暴露内容（纯模块工程包含它
 * 不会引入 HAL 依赖）。
 */
#ifndef XH_IMU_BSP_HAL_H
#define XH_IMU_BSP_HAL_H

#include "xh_imu.h"

#if defined(__has_include)
#  if __has_include("stm32f4xx_hal.h")
#    include "stm32f4xx_hal.h"
#    define XH_IMU_BSP_HAL 1
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef XH_IMU_BSP_HAL

/** @brief SPI 总线上下文（调用者持有）。 */
typedef struct XH_IMU_BSP_v1_SpiCtx {
  SPI_HandleTypeDef *hspi;   /**< HAL 句柄 */
  uint32_t byte_timeout_ms;  /**< 单次事务超时 */
} XH_IMU_BSP_v1_SpiCtx;

/** @brief 片选上下文（调用者持有）。 */
typedef struct XH_IMU_BSP_v1_CsCtx {
  GPIO_TypeDef *port;
  uint16_t pin;
} XH_IMU_BSP_v1_CsCtx;

/** @brief I2C 总线上下文（调用者持有）。 */
typedef struct XH_IMU_BSP_v1_I2cCtx {
  I2C_HandleTypeDef *hi2c;  /**< HAL 句柄 */
  uint8_t dev_addr;         /**< 7 位从机地址（IST8310 = 0x0E） */
  uint32_t timeout_ms;      /**< 单次事务超时 */
} XH_IMU_BSP_v1_I2cCtx;

/** @brief 复位脚上下文（调用者持有）。 */
typedef struct XH_IMU_BSP_v1_PinCtx {
  GPIO_TypeDef *port;
  uint16_t pin;
} XH_IMU_BSP_v1_PinCtx;

/**
 * @brief 填充 BusOps：transfer = HAL_SPI_TransmitReceive（一次调用完成 len 字节），
 *        delay_ms = HAL_Delay，lock/unlock 置空（单线程）。
 * @note  BMI088 驱动按 1 字节/次调用 transfer，因此 HAL 侧不会出现多字节事务。
 *        多线程共享总线时把 lock/unlock 换成自己的互斥。
 */
void XH_IMU_BSP_v1_SpiBus(const XH_IMU_BSP_v1_SpiCtx *ctx, XH_IMU_v1_BusOps *out);

/** @brief 填充 CsOps：低有效片选。 */
void XH_IMU_BSP_v1_Cs(const XH_IMU_BSP_v1_CsCtx *ctx, XH_IMU_v1_CsOps *out);

/**
 * @brief 填充 I2cOps：read_regs/write_regs = HAL_I2C_Mem_Read / Mem_Write
 *        （8 位寄存器地址），delay_ms = HAL_Delay，lock/unlock 置空。
 * @note  多线程共享 I2C 时把 lock/unlock 换成自己的互斥。
 */
void XH_IMU_BSP_v1_I2cBus(const XH_IMU_BSP_v1_I2cCtx *ctx, XH_IMU_v1_I2cOps *out);

/** @brief 填充 PinOps：通用电平控制（用于 RSTN 这类非片选信号）。 */
void XH_IMU_BSP_v1_Pin(const XH_IMU_BSP_v1_PinCtx *ctx, XH_IMU_v1_PinOps *out);

#endif /* XH_IMU_BSP_HAL */

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XH_IMU_BSP_HAL_H */
