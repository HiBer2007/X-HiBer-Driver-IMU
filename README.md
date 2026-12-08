# X-HiBer-Driver-IMU

通用 IMU 驱动库（X-HiBer 库群成员）。**C++ 类封装为权威接口，附 C 兼容层**；当前内置 Bosch **BMI088** 适配，其他型号通过继承基类覆写扩展。

## 设计（已向用户汇报的取舍）

| 要求 | 实现 |
| --- | --- |
| 一个 IMU 视作一个对象 | `XH::IMU::v1::BMI088 imu(cfg)`：含参构造，对象即器件 |
| 一个 IMU 只能被一个对象持有 | 构造时静态登记表登记 **(总线 transfer+ctx, 片选 set+ctx)**；同一物理器件（总线相同且任一片选相同）二次构造 → `Held()==false`，`Init()` 返回 `XH_STATUS_BUSY`；析构释放。同总线不同片选的**另一颗** IMU 合法共存 |
| 禁用拷贝构造/拷贝赋值 | `= delete`；拷贝会产生第二个持有者 |
| 移动构造/移动赋值 | **已实现**：移动是持有权移交——登记表项的持有者改写到新对象，源对象立即失效（`Held()=false`）。编译器默认移动只搬 POD 字段、搬不动登记表，所以必须显式实现 |
| 传参用对象结构体 | `BMI088::Config`（bus/两颗片选/量程/ODR/锁超时/**通道类型**） |
| 通道类型显式标注 | `bus_kind/cs0_kind/cs1_kind`：HARDWARE（硬件 SPI 外设，快得多）vs SOFTWARE（X-HiBer-Driver-SoftwareSPI 兜底），非法值 Init 直接拒绝 |
| 持有类通用 + 覆写扩展 | 基类 `XH::IMU::v1::Device`（纯虚 `Init/Read/GetStats/Model`）；型号子类覆写。应用可拿 `Device&` 通用持有 |
| C 兼容层 | `XH_IMU_v1_*`：调用者提供对齐存储，`Create` placement 构造，`Destroy` 只做显式析构（**不做任何 free**） |

允许虚函数（型号多态是本库的立库要求）；无异常、无 RTTI、无动态分配。

## BMI088 适配的硬结论

- 双 die：陀螺（CSB1，CHIP_ID=0x0F）与加速度（CSB2，CHIP_ID=0x1E）各自独立片选；
- **逐字节事务**：一次多字节 `HAL_SPI_TransmitReceive` 会让两颗 die 都只回 0xFF（RM C 板实测；驱动按 1 字节/次调用 `BusByte`）；
- 读时序差异：陀螺 `reg|0x80 → 0x55 →` 数据在第二拍；加速度 `reg|0x80 → 哑字节 → 0x55 →` 数据在第三拍；
- Init 序列（数据手册 BST-BMI088-DS001，经 PX4/Linux IIO/Bosch SensorAPI 交叉核对）：
  陀螺 softreset(0x14←0xB6) → CHIP_ID 校验 → LPM1(0x11←0x00) → RANGE/BANDWIDTH → 回读校验；
  加速度 softreset(0x7E←0xB6) → 丢弃首个访问（接口稳定） → CHIP_ID 校验 →
  PWR_CONF(0x7C←0x00) → PWR_CTRL(0x7D←**0x04**，Bosch/Linux/PX4 同值) → ACC_CONF(0x40=(0x0A<<4)|odr)/ACC_RANGE(0x41) → 回读校验；
- 数据寄存器：陀螺 RATE_X/Y/Z = **0x02..0x07**（LSB 先读，内部锁定同组 MSB）；
  加速度 ACC_X/Y/Z = 0x12..0x17；温度 = 0x22/0x23（11 位有符号，0.125 °C/LSB，+23 °C 偏置）；
- 单位换算：陀螺 rad/s = raw × 量程dps × π/180 / 32768；加速度 m/s² = raw × 量程g × 9.80665 / 32768。

## 总线操作注入（模块层不碰 HAL）

`BusOps{transfer, lock, unlock, delay_ms, ctx}` + `CsOps{set, ctx}` 由应用注入；
HAL1 现成绑定见 `include/xh_imu_bsp_hal.h`（`XH_IMU_BSP_v1_SpiBus / XH_IMU_BSP_v1_Cs`）。
多线程共享总线时把 `lock/unlock` 换成自己的互斥即可——驱动对每个公开事务自动加锁。

## 用法（C++）

```cpp
XH::IMU::v1::BusOps bus;   // XH_IMU_BSP_v1_SpiBus(&ctx, &bus) 或自行注入
XH::IMU::v1::CsOps  gcs, acs;  // XH_IMU_BSP_v1_Cs(...)

XH::IMU::v1::BMI088::Config cfg;
cfg.bus = bus;  cfg.gyro_cs = gcs;  cfg.accel_cs = acs;   // SPI1 + PB0/PA4
XH::IMU::v1::BMI088 imu(cfg);
if (imu.Init() != XH_STATUS_OK) { /* 看 Held()：BUSY=已被别的对象持有 */ }
XH::IMU::v1::Sample s;   // m/s^2, rad/s, degC
imu.Read(&s);
```

## 用法（C）

```c
static uint8_t storage[XH_IMU_v1_STORAGE_BYTES] __attribute__((aligned(XH_IMU_v1_STORAGE_ALIGN)));
XH_IMU_v1_Config cfg = { .type = XH_IMU_v1_TYPE_BMI088, /* bus/cs0/cs1/量程/ODR */ };
XH_IMU_v1_Handle imu;
XH_IMU_v1_Create(storage, sizeof(storage), &cfg, &imu);
XH_IMU_v1_Init(imu);
XH_IMU_v1_Sample s;
XH_IMU_v1_Read(imu, &s);
/* ... */ XH_IMU_v1_Destroy(imu);   /* 只析构，storage 归调用者 */
```

## 构建

```sh
set(XH_IMU_LIB_TYPE "STATIC")   # 或 OBJECT
add_subdirectory(submodules/X-HiBer-Driver-IMU)
target_link_libraries(app PRIVATE xhiber_imu)
```

依赖：仅 X-HiBer 公共定义（`xh_def.h`）。HAL1 BSP 在存在 `stm32cubemx` 目标时自动编入。

## 实测记录（RM C 板 × 3，2026-12-08）

| 项 | 板A（硬件 SPI1） | 板B（硬件 SPI1） | 板C（**软件模拟 SPI**，X-HiBer-Driver-SoftwareSPI） |
| --- | --- | --- | --- |
| 独占登记 `Held()` | 1 | 1 | 1 |
| `Init()`（含 PWR_CONF/PWR_CTRL/ACC_CONF 回读校验） | 0 (OK) | 0 (OK) | 0 (OK) |
| CHIP_ID | 陀螺 0x0F / 加速度 0x1E | 陀螺 0x0F / 加速度 0x1E | 陀螺 0x0F / 加速度 0x1E |
| 加速度（重力） | az=+9.74 m/s²（板平放） | ax=-0.03~-0.07（非零噪声） | 板斜放：ax=-7.14、az=+6.50，合矢量 9.66 m/s² |
| 陀螺静止噪声 | ≤ 5e-3 rad/s | ≤ 5e-3 rad/s | ≤ 6e-3 rad/s |
| 温度 | 29.1 → 30.4 °C | 41.4 → 42.5 °C | 28.1 °C |
| 运行错误（xfer/id/lock） | 0/0/0 | 0/0/0 | 0/0/0 |

配套验证：板B 作为 SPIStream MASTER 经 CAN 透传读板A 陀螺 die，
CHIP_ID 往返 0x0F，30 s 窗口 171 次请求 170 次应答（99.4%），
往返延迟 min 3.99 ms / 窗口均值 8.7 ms（详见 X-HiBer-SPIStream README）。

勘误史（为什么板A 曾被误判“IMU 读 0xFF”）：
1. SERVANT 事务泵片选用错（用了标注为加速度的 PA4，还按陀螺时序对话）；
2. SPIStream 旧 Read 语义从未把 reg 变成总线命令（实际打出去全 0）；
3. 加速度 PWR_CTRL 打开值写成 0x01（正确值 0x04，Bosch/Linux/PX4 同值），
   症状是寄存器可访问但三轴数据恒 0。
三处都修掉后，板A 与板B 的 BMI088 全功能正常——**硬件从未损坏**。
