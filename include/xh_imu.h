/**
 * @file    xh_imu.h
 * @brief   X-HiBer-Driver-IMU —— 通用 IMU 驱动库：共享类型定义 + C 兼容层。
 *
 * 定位与设计约定（与库群一致）：
 *   - C++ 接口（xh_imu.hpp / xh_imu_bmi088.hpp）是**权威接口**，
 *     本文件里的 C 函数是浅封装兼容层；
 *   - 一个物理 IMU 由（总线事务入口 + 总线上下文 + 片选写入口 + 片选上下文）
 *     唯一确定，**同一时刻只能被一个驱动对象持有**：
 *     构造时登记，若已有对象持有相同（总线 + 任一片选）则本次登记失败，
 *     之后 Init() 返回 XH_STATUS_BUSY；析构时释放登记；
 *   - 驱动对象不可拷贝、不可移动（拷贝/移动构造与赋值均被 delete）；
 *   - 初始化通过**含参构造函数**完成，参数一律放在对象结构体（Config）里；
 *   - 型号扩展：继承 XH::IMU::v1::Device 并覆写其虚接口（当前内置 BMI088）。
 *
 * C 兼容层的使用方式：调用者提供一块对齐存储（XH_IMU_v1_STORAGE_BYTES /
 * XH_IMU_v1_STORAGE_ALIGN），XH_IMU_v1_Create 在其中放置构造好的对象并返回
 * 不透明句柄；XH_IMU_v1_Destroy 只调用析构（显式析构，不做任何内存释放），
 * 存储归还调用者。
 */
#ifndef XH_IMU_H
#define XH_IMU_H

#include "xh_def.h"

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* 版本                                                                      */
/* ------------------------------------------------------------------------- */
/** @brief 版本字符串（CMake 注入；非 CMake 工程用兜底值），形如 "0.1.0"。 */
#ifndef XH_IMU_VERSION_STRING_VALUE
#define XH_IMU_VERSION_STRING_VALUE "0.1.0"
#endif

const char *XH_IMU_v1_Version(void);

/* ------------------------------------------------------------------------- */
/* 共享类型（C++ 侧以别名复用，保证两种语言同一布局）                        */
/* ------------------------------------------------------------------------- */

/** @brief 一组完整采样（物理单位，Read 填充）。 */
typedef struct XH_IMU_v1_Sample {
  float ax;         /**< 加速度 X，m/s^2 */
  float ay;         /**< 加速度 Y，m/s^2 */
  float az;         /**< 加速度 Z，m/s^2 */
  float gx;         /**< 角速度 X，rad/s */
  float gy;         /**< 角速度 Y，rad/s */
  float gz;         /**< 角速度 Z，rad/s */
  float temperature; /**< 温度，degC */
} XH_IMU_v1_Sample;

/** @brief 运行统计。 */
typedef struct XH_IMU_v1_Stats {
  uint32_t reads;        /**< Read/ReadGyro/ReadAccel/ReadTemperature 成功次数（一次完整 Read 计 1 次） */
  uint32_t xfer_errors;   /**< 总线事务失败次数 */
  uint32_t id_mismatch;  /**< CHIP_ID 校验失败次数 */
  uint32_t lock_timeouts; /**< 总线锁等待超时次数 */
} XH_IMU_v1_Stats;

/**
 * @brief 总线操作（注入：驱动不关心 SPI/I2C 的具体来源）。
 *
 * 约定：
 *   - transfer 完成一次 **不碰片选** 的 len 字节全双工事务（片选由驱动管理）；
 *   - lock/unlock 可空（单线程使用时），非空时驱动在每个公开事务外包一层；
 *   - delay_ms 必填（Init 阶段的软复位/上电时序需要毫秒延时）。
 *
 * 这是 **SPI** 语义；I2C 器件（如 IST8310）用下面的 `XH_IMU_v1_I2cOps`。
 */
typedef struct XH_IMU_v1_BusOps {
  XH_Status (*transfer)(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len);
  XH_Status (*lock)(void *ctx, uint32_t timeout_ms); /**< 可空 = 无锁 */
  void (*unlock)(void *ctx);                          /**< 可空 = 无锁 */
  void (*delay_ms)(void *ctx, uint32_t ms);           /**< 必填 */
  void *ctx;
} XH_IMU_v1_BusOps;

/**
 * @brief I2C 总线操作（注入：驱动不关心是硬件 I2C 还是软件模拟）。
 *
 * 约定（与 HAL 的 Mem 接口一一对应，避免"写地址 + 停止 + 读"这种依赖器件
 * 地址指针保持性的不可靠做法）：
 *   - `read_regs(ctx, dev, reg, buf, len)`：写 8 位寄存器地址 + 重复起始 +
 *     连续读 len 字节，等价 `HAL_I2C_Mem_Read(..., reg, I2C_MEMADD_SIZE_8BIT, ...)`；
 *   - `write_regs(ctx, dev, reg, data, len)`：写 8 位寄存器地址 + 连续写
 *     len 字节，等价 `HAL_I2C_Mem_Write(...)`；
 *   - `dev_addr` 为 **7 位**地址（不含读/写位）；IST8310 为 0x0E；
 *   - lock/unlock 可空（单线程使用时），非空时驱动在每个公开事务外包一层；
 *   - delay_ms 必填（复位与单次转换等待需要毫秒延时）。
 */
typedef struct XH_IMU_v1_I2cOps {
  XH_Status (*read_regs)(void *ctx, uint8_t dev_addr, uint8_t reg, uint8_t *buf,
                         uint32_t len);
  XH_Status (*write_regs)(void *ctx, uint8_t dev_addr, uint8_t reg,
                          const uint8_t *data, uint32_t len);
  XH_Status (*lock)(void *ctx, uint32_t timeout_ms); /**< 可空 = 无锁 */
  void (*unlock)(void *ctx);                          /**< 可空 = 无锁 */
  void (*delay_ms)(void *ctx, uint32_t ms);           /**< 必填 */
  void *ctx;
  uint8_t dev_addr; /**< 7 位从机地址，如 IST8310 的 0x0E */
} XH_IMU_v1_I2cOps;

/**
 * @brief 通用引脚控制（电平语义明确，用于复位脚这类**非片选**信号）。
 *
 * IST8310 的 RSTN 为低有效复位：`write(ctx, true)` = 拉高（释放复位），
 * `write(ctx, false)` = 拉低（保持复位）。未接复位脚时该字段留空，
 * 驱动退化为纯软复位。
 */
typedef struct XH_IMU_v1_PinOps {
  void (*write)(void *ctx, bool high); /**< true = 高电平 */
  void *ctx;
} XH_IMU_v1_PinOps;

/** @brief 片选控制（低有效）。 */
typedef struct XH_IMU_v1_CsOps {
  void (*set)(void *ctx, bool active); /**< true = 选中（拉低） */
  void *ctx;
} XH_IMU_v1_CsOps;

/**
 * @brief 总线通道类型：显式标注"硬件外设"还是"软件模拟"。
 *        硬件 SPI 外设快得多（硬件移位 + 高位速率）；软件模拟
 *        （X-HiBer-Driver-SoftwareSPI）用于外设不可用的兜底场景。
 *        标注本身是声明性元数据——实际行为由注入的 transfer 决定，
 *        但配置必须写明意图，Init 校验合法性。
 */
typedef enum XH_IMU_v1_BusKind : int32_t {
  XH_IMU_v1_BUS_KIND_HARDWARE = 0, /**< 硬件 SPI 外设（如 HAL1 BSP 绑定的 hspi） */
  XH_IMU_v1_BUS_KIND_SOFTWARE = 1  /**< 软件模拟 SPI（X-HiBer-Driver-SoftwareSPI） */
} XH_IMU_v1_BusKind;

/** @brief 片选通道类型（同 BusKind 语义：硬件 GPIO 还是软件模拟引擎驱动）。 */
typedef enum XH_IMU_v1_CsKind : int32_t {
  XH_IMU_v1_CS_KIND_HARDWARE = 0,
  XH_IMU_v1_CS_KIND_SOFTWARE = 1
} XH_IMU_v1_CsKind;

/** @brief 支持的 IMU 型号。 */
typedef enum XH_IMU_v1_Type : int32_t {
  XH_IMU_v1_TYPE_BMI088 = 1, /**< Bosch BMI088（双 die：陀螺 + 加速度，SPI） */
  XH_IMU_v1_TYPE_IST8310 = 2 /**< iSentek IST8310（三轴磁力计，I2C，7 位地址 0x0E） */
} XH_IMU_v1_Type;

/**
 * @brief 器件能力位掩码：说明该型号能提供哪些物理量。
 *
 * `Read(Sample*)` 只对惯性量（加速度/角速度/温度）有意义，
 * 磁力计必须走 `XH_IMU_v1_ReadMag()`——不同物理量不混在同一个结构里，
 * 避免"没测的量填 0"被误当成真实读数。
 */
typedef enum XH_IMU_v1_Caps : uint32_t {
  XH_IMU_v1_CAP_ACCEL = 0x01u,
  XH_IMU_v1_CAP_GYRO = 0x02u,
  XH_IMU_v1_CAP_MAG = 0x04u,
  XH_IMU_v1_CAP_TEMP = 0x08u
} XH_IMU_v1_Caps;

/** @brief 加速度量程（BMI088 语义：±3/6/12/24 g）。 */
typedef enum XH_IMU_v1_AccelRange : int32_t {
  XH_IMU_v1_ACCEL_RANGE_3G = 0,
  XH_IMU_v1_ACCEL_RANGE_6G = 1,
  XH_IMU_v1_ACCEL_RANGE_12G = 2,
  XH_IMU_v1_ACCEL_RANGE_24G = 3
} XH_IMU_v1_AccelRange;

/** @brief 陀螺量程（BMI088 语义：±2000/1000/500/250/125 dps）。 */
typedef enum XH_IMU_v1_GyroRange : int32_t {
  XH_IMU_v1_GYRO_RANGE_2000DPS = 0,
  XH_IMU_v1_GYRO_RANGE_1000DPS = 1,
  XH_IMU_v1_GYRO_RANGE_500DPS = 2,
  XH_IMU_v1_GYRO_RANGE_250DPS = 3,
  XH_IMU_v1_GYRO_RANGE_125DPS = 4
} XH_IMU_v1_GyroRange;

/**
 * @brief 陀螺输出数据率 / 滤波带宽。
 *        取值与 BMI088 GYRO_BANDWIDTH(0x10) 寄存器写值一致（数据手册 Table）。
 */
typedef enum XH_IMU_v1_GyroOdr : int32_t {
  XH_IMU_v1_GYRO_ODR2000_BW532 = 0x00, /**< ODR 2000 Hz，滤波带宽 532 Hz */
  XH_IMU_v1_GYRO_ODR2000_BW230 = 0x01, /**< ODR 2000 Hz，滤波带宽 230 Hz */
  XH_IMU_v1_GYRO_ODR1000_BW116 = 0x02, /**< ODR 1000 Hz，滤波带宽 116 Hz */
  XH_IMU_v1_GYRO_ODR400_BW47 = 0x03,   /**< ODR 400 Hz，滤波带宽 47 Hz */
  XH_IMU_v1_GYRO_ODR200_BW23 = 0x04,   /**< ODR 200 Hz，滤波带宽 23 Hz */
  XH_IMU_v1_GYRO_ODR100_BW12 = 0x05,   /**< ODR 100 Hz，滤波带宽 12 Hz */
  XH_IMU_v1_GYRO_ODR200_BW64 = 0x06,   /**< ODR 200 Hz，滤波带宽 64 Hz */
  XH_IMU_v1_GYRO_ODR100_BW32 = 0x07    /**< ODR 100 Hz，滤波带宽 32 Hz */
} XH_IMU_v1_GyroOdr;

/**
 * @brief 加速度输出数据率。
 *        取值为 BMI088 ACC_CONF(0x40) 低 4 位 ODR 码；滤波固定用 normal 档。
 */
typedef enum XH_IMU_v1_AccelOdr : int32_t {
  XH_IMU_v1_ACCEL_ODR12_5 = 0x05,  /**< 12.5 Hz */
  XH_IMU_v1_ACCEL_ODR25 = 0x06,    /**< 25 Hz */
  XH_IMU_v1_ACCEL_ODR50 = 0x07,    /**< 50 Hz */
  XH_IMU_v1_ACCEL_ODR100 = 0x08,   /**< 100 Hz */
  XH_IMU_v1_ACCEL_ODR200 = 0x09,   /**< 200 Hz */
  XH_IMU_v1_ACCEL_ODR400 = 0x0A,   /**< 400 Hz */
  XH_IMU_v1_ACCEL_ODR800 = 0x0B,   /**< 800 Hz */
  XH_IMU_v1_ACCEL_ODR1600 = 0x0C,  /**< 1600 Hz */
  XH_IMU_v1_ACCEL_ODR3200 = 0x0D   /**< 3200 Hz */
} XH_IMU_v1_AccelOdr;

/**
 * @brief 配置（对象结构体传参）。
 *
 * BMI088 是双 die 器件：cs0 = 陀螺 die 片选，cs1 = 加速度 die 片选。
 * IST8310 是 I2C 器件：用 `i2c` 提供总线原语，`reset` 可选（RSTN 脚）。
 * bus_kind / cs0_kind / cs1_kind 必须显式标注通道类型（硬件外设 vs 软件模拟）。
 */
typedef struct XH_IMU_v1_Config {
  int32_t type; /**< XH_IMU_v1_Type */
  XH_IMU_v1_BusOps bus;
  XH_IMU_v1_CsOps cs0;
  XH_IMU_v1_CsOps cs1;
  int32_t accel_range; /**< XH_IMU_v1_AccelRange */
  int32_t gyro_range;  /**< XH_IMU_v1_GyroRange */
  int32_t gyro_odr;    /**< XH_IMU_v1_GyroOdr */
  int32_t accel_odr;   /**< XH_IMU_v1_AccelOdr */
  uint32_t lock_timeout_ms; /**< bus.lock / i2c.lock 非空时的等待上限 */
  int32_t bus_kind;   /**< XH_IMU_v1_BusKind */
  int32_t cs0_kind;   /**< XH_IMU_v1_CsKind */
  int32_t cs1_kind;   /**< XH_IMU_v1_CsKind */
  XH_IMU_v1_I2cOps i2c;   /**< I2C 型号必填（IST8310） */
  XH_IMU_v1_PinOps reset; /**< 可选：复位脚（IST8310 的 RSTN） */
} XH_IMU_v1_Config;

/* ------------------------------------------------------------------------- */
/* C 兼容层：不透明句柄 + 调用者提供存储                                      */
/* ------------------------------------------------------------------------- */
typedef struct XH_IMU_v1_Device XH_IMU_v1_Device;
typedef XH_IMU_v1_Device *XH_IMU_v1_Handle;

/**
 * @brief 存放一个 IMU 对象所需的字节数（按型号取最大，含裕量）。
 *
 * 取值依据 32 位目标实测：BMI088 = 128 B（最大）、IST8310 = 76 B，
 * 留出后续字段增长的余量取 160。C 层 Create 会按 XH_IMU_v1_SizeOf(type)
 * 校验传入存储，超出即返回 XH_STATUS_SIZE_ERR。
 *
 * @note 64 位主机上指针变宽、对象更大，做主机测试时请按平台的
 *       sizeof(void*) 放大该缓冲（宏面向目标板）。
 */
#define XH_IMU_v1_STORAGE_BYTES 160u
/** @brief 存储对齐要求。 */
#define XH_IMU_v1_STORAGE_ALIGN 8u

/** @brief 某型号对象实际需要的字节数；未知型号返回 0。 */
uint32_t XH_IMU_v1_SizeOf(int32_t type);

/**
 * @brief 在调用者提供的存储上构造 IMU 对象（placement 构造，不分配内存）。
 *
 * 独占登记失败不在这里报错（构造函数无法返回状态）：
 * 用 XH_IMU_v1_Held() 查询，失败时 XH_IMU_v1_Init() 返回 XH_STATUS_BUSY。
 *
 * @param storage      调用者提供的存储（按 XH_IMU_v1_STORAGE_ALIGN 对齐）
 * @param storage_size 存储字节数（≥ XH_IMU_v1_SizeOf(type)）
 * @param cfg           配置
 * @param out           出参：不透明句柄
 */
XH_Status XH_IMU_v1_Create(void *storage, size_t storage_size,
                           const XH_IMU_v1_Config *cfg, XH_IMU_v1_Handle *out);

/**
 * @brief 调用析构并释放独占登记。
 * @note  只做显式析构，**不做任何 free/delete**；存储归还调用者，可复用。
 *        每个句柄只能调用一次。
 */
void XH_IMU_v1_Destroy(XH_IMU_v1_Handle imu);

/** @brief 独占登记是否成功（同一物理 IMU 只能被一个对象持有）。 */
uint32_t XH_IMU_v1_Held(XH_IMU_v1_Handle imu);

/** @brief 硬件初始化：软复位、CHIP_ID 校验、量程/ODR 配置与回读校验。 */
XH_Status XH_IMU_v1_Init(XH_IMU_v1_Handle imu);

/** @brief 读一组完整采样（物理单位，仅惯性量；磁力计用 ReadMag）。 */
XH_Status XH_IMU_v1_Read(XH_IMU_v1_Handle imu, XH_IMU_v1_Sample *out);

/**
 * @brief 读三轴磁场强度（uT）。
 * @retval XH_STATUS_NOT_SUPPORT 该型号不是磁力计
 */
XH_Status XH_IMU_v1_ReadMag(XH_IMU_v1_Handle imu, float *mx, float *my, float *mz);

/** @brief 能力位掩码（XH_IMU_v1_Caps 的按位或）。 */
uint32_t XH_IMU_v1_GetCaps(XH_IMU_v1_Handle imu);

/** @brief 读运行统计。 */
XH_Status XH_IMU_v1_GetStats(XH_IMU_v1_Handle imu, XH_IMU_v1_Stats *out);

/** @brief 型号名（静态字符串，如 "BMI088"、"IST8310"）。 */
const char *XH_IMU_v1_Model(XH_IMU_v1_Handle imu);

/** @brief BMI088 专属：Init 校验通过后缓存的 CHIP_ID（陀螺应 0x0F，加速度应 0x1E）。 */
XH_Status XH_IMU_v1_BMI088_ChipIds(XH_IMU_v1_Handle imu, uint8_t *gyro_id, uint8_t *accel_id);

/** @brief IST8310 专属：Init 校验通过后缓存的 WHO_AM_I（应为 0x10）。 */
XH_Status XH_IMU_v1_IST8310_ChipId(XH_IMU_v1_Handle imu, uint8_t *who_am_i);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XH_IMU_H */
