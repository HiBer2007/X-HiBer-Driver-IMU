# X-HiBer-Driver-IMU

通用 IMU 驱动库：一个器件一个对象、独占持有、不可拷贝；C++ 类封装为权威接口，附 C 兼容层。

当前内置两种型号，覆盖两种总线：

| 型号 | 器件 | 总线 | 提供的物理量 |
| --- | --- | --- | --- |
| `BMI088` | Bosch 六轴（陀螺 + 加速度，双 die） | SPI + 双片选 | 加速度 m/s²、角速度 rad/s、温度 °C |
| `IST8310` | iSentek 三轴磁力计 | I2C（7 位地址 0x0E） | 磁场 uT |

其他型号通过继承 `XH::IMU::v1::Device` 覆写扩展。

## 定位

- 上层（控制算法、滤波）拿到的直接是物理单位数据，不需要关心寄存器码、量程换算与上电时序；
- 总线来源不绑定：SPI 通过注入 `BusOps`/`CsOps` 走硬件外设（HAL1 BSP）或软件模拟通道（X-HiBer-Driver-SoftwareSPI）；I2C 通过注入 `I2cOps` 走硬件 I2C 或任意实现；
- 物理量按语义分开：`Read()` 返回惯性量（`Sample`），磁力计走 `ReadMag()`，`Caps()` 说明本型号具备哪些量。**不把"没测的量"填 0** 混进同一个结构。

## 对象模型

| 性质 | 规则 |
| --- | --- |
| 一个器件一个对象 | `BMI088 imu(cfg)` / `IST8310 mag(cfg)`：含参构造，对象即器件 |
| 独占持有（SPI） | 按 **(总线事务入口+上下文, 片选写入口+上下文)** 登记；同一物理器件（总线相同且任一片选相同）二次构造 → `Held()==false`、`Init()` 返回 `XH_STATUS_BUSY`。同总线不同片选合法共存 |
| 独占持有（I2C） | 按 **(I2C 写入口+上下文, 7 位地址)** 登记；同总线同地址二次构造 → 登记失败。同总线不同地址合法共存 |
| 拷贝 | 构造与赋值均 `= delete` |
| 移动 | 显式实现的持有权移交：登记表持有者改写到新对象，源对象立即失效（`Held()=false`）；移动赋值先释放自己原有的登记再接管，自赋值无操作 |
| 通道类型（SPI） | Config 必须显式标注 `bus_kind` / `cs0_kind` / `cs1_kind`（`HARDWARE` 硬件外设，快；`SOFTWARE` 软件模拟，兜底），非法值 `Init` 直接拒绝 |
| 配置安全默认 | 所有 Config 的指针字段默认零初始化：`Config cfg;` 后漏赋值只会得到"参数非法"（`Held()=false`），不会调用野指针 |
| 型号扩展 | 继承 `Device` 覆写 `Init/Read/ReadMag/GetStats/Model/Caps`；应用可用 `Device&` 通用持有 |

`ReadMag()` 在基类有默认实现（返回 `XH_STATUS_NOT_SUPPORT`），惯性型号无需关心；`Read()` 对磁力计同样返回 `NOT_SUPPORT`。

## 集成

```cmake
add_subdirectory(submodules/X-HiBer-Driver-IMU)
target_link_libraries(app PRIVATE xhiber_imu)
```

依赖仅 `xh_def.h`（X-HiBer-OS 接口头）。存在 `stm32cubemx` 目标时自动编入 HAL1 BSP（SPI 与 I2C 两套操作）；存在 `xhiber_sspi` 目标时自动编入软件模拟 SPI 适配层。

## 快速上手

### SPI 惯性器件（BMI088）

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

### I2C 磁力计（IST8310）

```cpp
#include "xh_imu_ist8310.hpp"
#include "xh_imu_bsp_hal.h"

static XH_IMU_BSP_v1_I2cCtx i2c_ctx = {&hi2c3, 0x0Eu, 100u};   /* 7 位地址 */
static XH_IMU_BSP_v1_PinCtx rstn    = {RSTN_IST8310_GPIO_Port, RSTN_IST8310_Pin};

XH::IMU::v1::I2cOps i2c;
XH::IMU::v1::PinOps pin;
XH_IMU_BSP_v1_I2cBus(&i2c_ctx, &i2c);   /* read_regs/write_regs/delay_ms */
XH_IMU_BSP_v1_Pin(&rstn, &pin);         /* 复位脚可省：不接就不要赋 cfg.reset */

XH::IMU::v1::IST8310::Config cfg;
cfg.i2c   = i2c;
cfg.reset = pin;
XH::IMU::v1::IST8310 mag(cfg);
if (mag.Init() != XH_STATUS_OK) { /* NOT_SUPPORT = WHO_AM_I 不是 0x10 */ }

float mx, my, mz;
mag.ReadMag(&mx, &my, &mz);        /* uT，每次都是新转换的结果 */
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

磁力计用同一套入口，只需把型号与总线字段换掉：

```c
XH_IMU_v1_Config mcfg = { .type = XH_IMU_v1_TYPE_IST8310, .i2c = i2c_ops, .reset = rstn_ops };
XH_IMU_v1_Create(storage, sizeof(storage), &mcfg, &mag);
XH_IMU_v1_Init(mag);
float mx, my, mz;
XH_IMU_v1_ReadMag(mag, &mx, &my, &mz);
```

`XH_IMU_v1_STORAGE_BYTES` 取 32 位目标上最大型号（BMI088 = 128 B）并留余量，定为 160 B；`XH_IMU_v1_SizeOf(type)` 给出型号真实大小，`Create` 按它校验传入存储（不足返回 `SIZE_ERR`）。

## 配置参考

### `BMI088::Config`（SPI）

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

### `IST8310::Config`（I2C）

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `i2c` | 是 | `read_regs` / `write_regs` / `delay_ms` 必填，`dev_addr` 为 7 位地址（0x0E）；`lock/unlock` 可空 |
| `reset` | 否 | RSTN 复位脚：`write(ctx,false)` 拉低复位。未接则留空，Init 退化为纯寄存器配置 |
| `lock_timeout_ms` | — | `i2c.lock` 非空时的等待上限，默认 50 |
| `measure_timeout_ms` | — | 单次转换等待上限，默认 20（16 次平均 + 200 µs 脉冲下典型 < 10 ms） |
| `poll_interval_ms` | — | 状态轮询间隔，默认 1；置 0 表示只查一次不等待 |

### 总线操作结构

| 结构 | 字段 | 语义 |
| --- | --- | --- |
| `BusOps` | `transfer` | 一次不碰片选的 len 字节全双工事务 |
| | `lock` / `unlock` | 可空；非空时驱动在每个公开事务外包一层 |
| | `delay_ms` | 必填 |
| `I2cOps` | `read_regs(ctx, dev, reg, buf, len)` | 写 8 位寄存器地址 + 重复起始 + 连续读，等价 `HAL_I2C_Mem_Read` |
| | `write_regs(ctx, dev, reg, data, len)` | 写 8 位寄存器地址 + 连续写，等价 `HAL_I2C_Mem_Write` |
| | `dev_addr` | 7 位从机地址（不含读写位） |
| `PinOps` | `write(ctx, high)` | 通用电平控制，用于 RSTN 这类非片选信号 |

I2C 特意把寄存器地址做成显式参数，而不是"写地址一包、读数据一包"：后者依赖器件在
STOP 之后仍保持地址指针，跨厂商不可靠。

## Init 行为

**BMI088** —— 陀螺：软复位 → CHIP_ID 校验（期望 0x0F）→ 正常模式 → RANGE/BANDWIDTH → 回读校验；
加速度：软复位 → 丢弃首个访问 → CHIP_ID 校验（期望 0x1E）→ active 模式 → 电源开（PWR_CTRL=0x04）→ ACC_CONF/ACC_RANGE → 回读校验。

**IST8310** —— 可选硬件复位（RSTN 低 50 ms、释放后再等 50 ms）→ WHO_AM_I 校验（0x00 应为 0x10）→
写 `CNTL2(0x0B)=0x08`、`AVG(0x41)=0x09`、`PD(0x42)=0xC0`、`CNTL1(0x0A)=0x0B`，
**每条写完立即回读比对**，不一致返回 `CHECK_ERR` 而不是带着错误配置继续跑。

任何一步失败返回对应错误码（`INIT_ERR` / `CHECK_ERR` / `NOT_SUPPORT` / …），统计字段记录原因
（`id_mismatch` / `xfer_errors` / `lock_timeouts`）。

## 行为与约束

### 通用

- 公开入口（`Init` / `Read` / `ReadMag` / `ReadGyro` / `ReadAccel` / `ReadTemperature`）自动加总线锁（若提供）；器件访问不得在锁外与其他总线使用者并发。
- 允许虚函数（型号多态是本库的设计要求）；无异常、无 RTTI、无动态分配。
- `GetCaps()`（C++：`Caps()`）返回能力位：`ACCEL` / `GYRO` / `MAG` / `TEMP`，调用方据此决定读哪个接口。

### BMI088 专属

- **逐字节事务**：器件要求按 1 字节/次调用总线；驱动内部已按此实现，注入的 `transfer` 无需关心。
- 读时序差异：陀螺数据在地址拍后第二拍；加速度多一个哑字节拍、数据在第三拍。驱动内部处理。
- 温度源在加速度 die 上，分辨率 0.125 °C/LSB。

### IST8310 专属

- **单次测量**：器件不做连续采样。每次 `ReadMag()` 都重写 `CNTL1` 触发一次新转换，再轮询
  `STATUS(0x02)` 的 bit0 等待完成，因此返回值一定是新数据而不是缓存值；轮询受
  `measure_timeout_ms` 约束，不就绪返回 `TIMEOUT`（绝不死等）。
- **数据布局**：从 `0x03` 起连续 6 字节，X/Y/Z 各 16 位**小端**（低字节在前），
  灵敏度 **0.3 µT/LSB**，满量程约 ±4912 µT。
- **无温度通道**：`Caps()` 不含 `TEMP`；`Read()` 返回 `NOT_SUPPORT`。
- 复位脚可选：未接时依赖器件上电默认态，驱动只用寄存器序列配置（寄存器写与回读校验仍会执行）。
- 总线速率：器件支持到 400 kHz；`I2C_HandleTypeDef.Init.ClockSpeed` 由工程侧决定。

## 性能与资源开销

按构成评估，不随型号固定：

- 每个驱动对象 ~76–128 B（32 位目标，`IST8310` 较小、`BMI088` 较大，含一份总线操作副本与运行统计）；
- SPI 与 I2C 的总线操作存放在同一联合体内，一个对象只占其中一份；
- C 层存储块 `XH_IMU_v1_STORAGE_BYTES = 160` 一次性覆盖所有型号；
- HAL1 BSP 的 SPI/I2C 适配层只做函数指针填充与 HAL 调用透传，无状态。

## 版本

CMake 项目版本即库版本；`XH_IMU_v1_Version()` 返回字符串。API 命名空间 `XH::IMU::v1`，加 v2 时把 inline namespace 切换即可。

## 测试

`tests/test_ist8310.cpp` 用假 I2C 器件做确定性验证（初始化写入序列与回读校验、WHO_AM_I 不匹配、
触发与轮询、小端换算含负值、超时、独占冲突、C 兼容层），不依赖硬件：

```bash
g++ -std=c++17 -O1 -Iinclude -I../X-HiBer-OS/Interface/include \
    tests/test_ist8310.cpp src/module/xh_imu.cpp src/module/xh_imu_bmi088.cpp \
    src/module/xh_imu_ist8310.cpp -o tests/test_ist8310.exe
./tests/test_ist8310.exe
```

## 许可证

本项目采用 **OH IT'S HiBer'S SHIT 私有许可证（OIHS）版本 1.1**。OIHS 是私有、源码可用的许可证，不是开源许可证，不向公众授予使用许可。

除 OIHS 1.1 明确允许的情形外，任何使用均须取得单独的书面 OIHS-UAL；商业使用须取得明确允许商业使用的 UAL。官方发布的二进制发行文件可无需 UAL 用于非商业用途。贡献受 OIHS-CLA 管辖（参见 https://github.com/HiBer2007/OIHS）。

- 英文正式文本：[LICENSE](LICENSE)
- 中文译本：[LICENSE.CN](LICENSE.CN)

SPDX-License-Identifier: LicenseRef-OIHS-1.1
