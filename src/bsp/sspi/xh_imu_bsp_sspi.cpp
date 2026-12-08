/**
 * @file    xh_imu_bsp_sspi.cpp
 * @brief   X-HiBer-Driver-IMU 的软件模拟通道 BSP：X-HiBer-Driver-SoftwareSPI 适配。
 *
 * XH_SSPI_v1_Transfer 与 XH_IMU_v1_BusOps.transfer、XH_SSPI_v1_PinSet 与
 * XH_IMU_v1_CsOps.set 签名天然一致，这里只是薄封装 + 通道类型标注说明。
 */
#include "xh_imu_bsp_sspi.h"

#ifdef XH_IMU_BSP_SSPI

extern "C" {

XH_Status XH_IMU_BSP_v1_SoftSpiBus(XH_SSPI_v1_Handle bus, XH_IMU_v1_BusOps *out)
{
  if ((bus == nullptr) || (out == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  out->transfer = XH_SSPI_v1_Transfer;
  out->lock = nullptr;   /* 调用方按需补互斥 */
  out->unlock = nullptr;
  out->delay_ms = nullptr; /* 调用方必填：IMU Init 软复位时序需要 */
  out->ctx = bus;
  return XH_STATUS_OK;
}

XH_Status XH_IMU_BSP_v1_SoftCs(const XH_SSPI_v1_Pin *pin, XH_IMU_v1_CsOps *out)
{
  if ((pin == nullptr) || (out == nullptr)) {
    return XH_STATUS_PTR_NULL;
  }
  out->set = XH_SSPI_v1_PinSet;
  out->ctx = const_cast<XH_SSPI_v1_Pin *>(pin);
  return XH_STATUS_OK;
}

}  // extern "C"

#endif /* XH_IMU_BSP_SSPI */
