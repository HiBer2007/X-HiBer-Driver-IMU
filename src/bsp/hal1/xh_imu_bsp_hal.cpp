/**
 * @file    xh_imu_bsp_hal.cpp
 * @brief   X-HiBer-Driver-IMU 的 STM32 HAL1 BSP 实现。
 *
 * HAL1 现役；HAL2 出现后在此目录旁建 hal2/ 并用 XH_IMU_HAL_VERSION 选择。
 */
#include "xh_imu_bsp_hal.h"

#ifdef XH_IMU_BSP_HAL

extern "C" {

static XH_Status SpiTransfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
  const auto *c = static_cast<const XH_IMU_BSP_v1_SpiCtx *>(ctx);
  if ((c == nullptr) || (c->hspi == nullptr) || (tx == nullptr) || (rx == nullptr) ||
      (len == 0u) || (len > 0xFFFFu)) {
    return XH_STATUS_ARG_ERR;
  }
  /* HAL 的 pTxData 不带 const：只读使用，这里去 const 是安全的 */
  if (HAL_SPI_TransmitReceive(c->hspi, const_cast<uint8_t *>(tx), rx,
                              static_cast<uint16_t>(len), c->byte_timeout_ms) == HAL_OK) {
    return XH_STATUS_OK;
  }
  return XH_STATUS_FAILED;
}

static void HalDelayMs(void *ctx, uint32_t ms)
{
  (void)ctx;
  HAL_Delay(ms);
}

static void CsSet(void *ctx, bool active)
{
  const auto *c = static_cast<const XH_IMU_BSP_v1_CsCtx *>(ctx);
  if ((c == nullptr) || (c->port == nullptr)) {
    return;
  }
  HAL_GPIO_WritePin(c->port, c->pin, active ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void XH_IMU_BSP_v1_SpiBus(const XH_IMU_BSP_v1_SpiCtx *ctx, XH_IMU_v1_BusOps *out)
{
  if ((ctx == nullptr) || (out == nullptr)) {
    return;
  }
  out->transfer = SpiTransfer;
  out->lock = nullptr;   /* 单线程默认；多线程共享总线时应用自行替换 */
  out->unlock = nullptr;
  out->delay_ms = HalDelayMs;
  out->ctx = const_cast<XH_IMU_BSP_v1_SpiCtx *>(ctx);
}

void XH_IMU_BSP_v1_Cs(const XH_IMU_BSP_v1_CsCtx *ctx, XH_IMU_v1_CsOps *out)
{
  if ((ctx == nullptr) || (out == nullptr)) {
    return;
  }
  out->set = CsSet;
  out->ctx = const_cast<XH_IMU_BSP_v1_CsCtx *>(ctx);
}

}  // extern "C"

#endif /* XH_IMU_BSP_HAL */
