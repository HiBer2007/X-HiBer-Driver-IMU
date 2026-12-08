/**
 * @file    xh_imu_bsp_sspi.h
 * @brief   X-HiBer-Driver-IMU 的软件模拟通道 BSP：把 X-HiBer-Driver-SoftwareSPI
 *          的总线/片选包装成 IMU 的 BusOps/CsOps（通道类型标 SOFTWARE）。
 *
 * 这是 IMU 对 X-HiBer-Driver-SoftwareSPI 的**依赖点**：工程里同时引入两个库时
 * 才有实体；只引入 IMU 时包含本头文件无副作用。
 *
 * 用法：
 * @code
 *   XH_SSPI_v1_Handle soft_bus;      // 先建好并 XH_SSPI_v1_Init()
 *   XH_IMU_v1_BusOps bus;
 *   XH_IMU_BSP_v1_SoftSpiBus(soft_bus, &bus);
 *   bus.delay_ms = my_delay_ms;      // **必填**：IMU Init 的软复位时序需要
 *   bus.lock = my_lock;              // 可选：多线程共享时补互斥
 *   // 片选（软件模拟引擎同样直接写 BSRR）
 *   static XH_SSPI_v1_Pin gyro_pin = {CS1_GYRO_GPIO_Port, CS1_GYRO_Pin};
 *   XH_IMU_v1_CsOps gyro_cs;
 *   XH_IMU_BSP_v1_SoftCs(&gyro_pin, &gyro_cs);
 *   // 配置里记得：bus_kind/cs*_kind = *_KIND_SOFTWARE
 * @endcode
 */
#ifndef XH_IMU_BSP_SSPI_H
#define XH_IMU_BSP_SSPI_H

#include "xh_imu.h"

#if defined(__has_include)
#  if __has_include("xh_sspi.h")
#    include "xh_sspi.h"
#    define XH_IMU_BSP_SSPI 1
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef XH_IMU_BSP_SSPI

/**
 * @brief 把软件模拟 SPI 总线包装成 IMU 的 BusOps（transfer = XH_SSPI_v1_Transfer）。
 * @note  只填 transfer/ctx；**delay_ms 必须由调用方补齐**（本适配器不知道你的
 *        延时来源），否则构造时独占登记会失败（Held()==false）。
 */
XH_Status XH_IMU_BSP_v1_SoftSpiBus(XH_SSPI_v1_Handle bus, XH_IMU_v1_BusOps *out);

/**
 * @brief 软件模拟片选（低有效，直接写 BSRR），包装成 IMU 的 CsOps。
 * @param pin 调用者持有（通常 static）
 */
XH_Status XH_IMU_BSP_v1_SoftCs(const XH_SSPI_v1_Pin *pin, XH_IMU_v1_CsOps *out);

#endif /* XH_IMU_BSP_SSPI */

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XH_IMU_BSP_SSPI_H */
