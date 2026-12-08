# X-HiBer-Driver-IMU

通用 IMU 驱动库：一个 IMU 一个对象、独占持有、不可拷贝；C++ 类封装为权威接口，附 C 兼容层。当前内置 Bosch BMI088 适配，其他型号通过继承基类覆写扩展。

## 定位

- 上层（控制算法、滤波）拿到的直接是物理单位数据（m/s²、rad/s、degC）；
- 器件访问细节（片选、逐字节事务、上电时序、量程换算）封装在库内；
- 总线来源不绑定：通过注入 `BusOps`/`CsOps` 走硬件 SPI 外设（HAL1 BSP）或软件模拟通道（X-HiBer-Driver-SoftwareSPI）。

## 对象模型

| 性质 | 规则 |
| --- | --- |
| 一个 IMU 一个对象 | `BMI088 imu(cfg)`：含参构造，对象即器件 |
| 独占持有 | 构造时按 **(总线事务入口+上下文, 片选写入口+上下文)** 登记独占；同一物理器件（总线相同且任一片选相同）二次构造 → `Held()==false`、`Init()` 返回 `XH_STATUS_BUSY`；析构释放。同总线不同片选的另一颗 IMU 合法共存 |
| 拷贝 | 构造与赋值均 `= delete` |
| 移动 | 显式实现的持有权移交：登记表持有者改写到新对象，源对象立即失效（`Held()=false`）；移动赋值先释放自己原有的登记再接管，自赋值无操作 |
| 通道类型 | Config 必须显式标注 `bus_kind` / `cs0_kind` / `cs1_kind`（`HARDWARE` 硬件外设，快；`SOFTWARE` 软件模拟，兜底），非法值 `Init` 直接拒绝 |
| 型号扩展 | 继承 `XH::IMU::v1::Device` 覆写 `Init/Read/GetStats/Model`；应用可用 `Device&` 通用持有 |

## 集成

```cmake
add_subdirectory(submodules/X-HiBer-Driver-IMU)
target_link_libraries(app PRIVATE xhiber_imu)
```

依赖仅 `xh_def.h`（X-HiBer-OS 接口头）。存在 `stm32cubemx` 目标时自动编入 HAL1 BSP；存在 `xhiber_sspi` 目标时自动编入软件模拟通道适配层。

## 快速上手（C++）

```cpp
#include "xh_imu.hpp"
#include "xh_imu_bmi088.hpp"
#include "xh_imu_bsp_hal.h"

static XH_IMU_BSP_v1_SpiCtx spi_ctx = {&hspi1, 10u};
static XH_IMU_BSP_v1_CsCtx  gyro_pin  = {CS1_GYRO_GPIO_Port,  CS1_GYRO_Pin};
static XH_IMU_BSP_v1_CsCtx  accel_pin = {CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin};

XH::IMU::v1::BusOps bus;
XH::IMU::v1::CsOps  gyro_cs, accel_cs;
XH_IMU_BSP_v1_SpiBus(&spi_ctx, &bus);      /* transfer/delay_ms 由 BSP 填 */
XH_IMU_BSP_v1_Cs(&gyro_pin, &gyro_cs);
XH_IMU_BSP_v1_Cs(&accel_pin, &accel_cs);
bus.lock = my_lock; bus.unlock = my_unlock; /* 多线程共享总线时补互斥 */

XH::IMU::v1::BMI088::Config cfg;
cfg.bus = bus;  cfg.gyro_cs = gyro_cs;  cfg.accel_cs = accel_cs;
XH::IMU::v1::BMI088 imu(cfg);
if (imu.Init() != XH_STATUS_OK) { /* Held()==false 时为 BUSY：已被其他对象持有 */ }

XH::IMU::v1::Sample s;   /* ax/ay/az: m/s^2, gx/gy/gz: rad/s, temperature: degC */
imu.Read(&s);
```

C 兼容层：调用者提供对齐存储，`XH_IMU_v1_Create` placement 构造，`XH_IMU_v1_Destroy` 只做显式析构、**不做任何 free**：

```c
static uint8_t storage[XH_IMU_v1_STORAGE_BYTES] __attribute__((aligned(XH_IMU_v1_STORAGE_ALIGN)));
XH_IMU_v1_Config ccfg = { .type = XH_IMU_v1_TYPE_BMI088, /* bus/cs/量程/ODR/kind */ };
XH_IMU_v1_Handle imu;
XH_IMU_v1_Create(storage, sizeof(storage), &ccfg, &imu);
XH_IMU_v1_Init(imu);
XH_IMU_v1_Sample s;
XH_IMU_v1_Read(imu, &s);
XH_IMU_v1_Destroy(imu);   /* 存储归还调用者 */
```

## 配置参考（`BMI088::Config` / `XH_IMU_v1_Config`）

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `bus` | 是 | `transfer`（不碰片选的 len 字节全双工事务）与 `delay_ms` 必填；`lock/unlock` 可空（单线程） |
| `gyro_cs` / `cs0` | 是 | 陀螺 die 片选（低有效） |
| `accel_cs` / `cs1` | 是 | 加速度 die 片选 |
| `accel_range` | — | ±3/6/12/24 g，默认 3 g |
| `gyro_range` | — | ±2000/1000/500/250/125 dps，默认 2000 |
| `gyro_odr` | — | 陀螺 ODR/带宽组合（取值 = GYRO_BANDWIDTH 寄存器写值），默认 1000 Hz/116 Hz |
| `accel_odr` | — | 加速度 ODR 码（ACC_CONF 低 4 位），默认 1600 Hz |
| `lock_timeout_ms` | — | `lock` 非空时的等待上限，默认 50 |
| `bus_kind` / `cs*_kind` | — | `HARDWARE`（默认）/ `SOFTWARE`，必须显式合法 |

## Init 行为（BMI088）

陀螺：软复位 → CHIP_ID 校验（期望 0x0F）→ 正常模式 → RANGE/BANDWIDTH → 回读校验。
加速度：软复位 → 丢弃首个访问 → CHIP_ID 校验（期望 0x1E）→ active 模式 → 电源开（PWR_CTRL=0x04）→ ACC_CONF/ACC_RANGE → 回读校验。
任何一步失败返回对应错误码（`INIT_ERR`/`CHECK_ERR`/…），统计字段记录原因（`id_mismatch`/`xfer_errors`/`lock_timeouts`）。

## 行为与约束

- **逐字节事务**：器件要求按 1 字节/次调用总线；驱动内部已按此实现，注入的 `transfer` 无需关心。
- 读时序差异：陀螺数据在地址拍后第二拍；加速度多一个哑字节拍、数据在第三拍。驱动内部处理。
- 公开入口（`Init/Read/ReadGyro/ReadAccel/ReadTemperature`）自动加总线锁（若提供）；器件访问不得在锁外与其他总线使用者并发。
- 温度源在加速度 die 上，分辨率 0.125 °C/LSB。
- 允许虚函数（型号多态是本库的设计要求）；无异常、无 RTTI、无动态分配。

## 性能与资源开销

链接期占用取自真实固件 Release 映像的逐库统计（`-Os`，含 BMI088 适配与 HAL1 BSP）：FLASH 2280 B / SRAM 300 B。

## 版本

CMake 项目版本即库版本；`XH_IMU_v1_Version()` 返回字符串。API 命名空间 `XH::IMU::v1`，加 v2 时把 inline namespace 切换即可。
