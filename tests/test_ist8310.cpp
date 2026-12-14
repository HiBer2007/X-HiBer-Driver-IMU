/**
 * @file    test_ist8310.cpp
 * @brief   IST8310 驱动主机测试：用假 I2C 器件做确定性验证（不依赖硬件）。
 *
 * 覆盖：
 *   1) Init 的寄存器写入序列与回读校验；
 *   2) WHO_AM_I 不匹配 → NOT_SUPPORT + id_mismatch 计数；
 *   3) ReadMag 的单次测量触发、STATUS 轮询、6 字节小端换算（含负值）；
 *   4) 数据不就绪 → TIMEOUT（不死等）；
 *   5) 同一 I2C 总线的独占登记（同地址冲突、异地址共存）；
 *   6) 能力位 / 型号名 / Read 对磁力计返回 NOT_SUPPORT。
 *
 * 构建运行（MinGW，与家族约定一致）：
 *   g++ -std=c++17 -O1 -I../include test_ist8310.cpp \
 *       ../src/module/xh_imu.cpp ../src/module/xh_imu_bmi088.cpp \
 *       ../src/module/xh_imu_ist8310.cpp -I../../X-HiBer-OS/Interface/include -o test_ist8310.exe
 */
#include "xh_imu_ist8310.hpp"

#include <cstdio>
#include <cstring>
#include <new>

namespace {

int g_failures = 0;

void Check(bool cond, const char *what)
{
  if (!cond) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

/* ------------------------------------------------------------------------- */
/* 假 I2C 器件：256 字节寄存器堆 + 写序列记录                                 */
/* ------------------------------------------------------------------------- */
struct FakeI2c {
  uint8_t regs[256];
  uint8_t addr = 0x0Eu;
  uint32_t delay_ms_total = 0u;
  /* 写序列（寄存器值），用于断言初始化确实按表写 */
  uint8_t wrote_reg[16];
  uint8_t wrote_val[16];
  uint32_t wrote_count = 0u;
  bool auto_ready = true;   /* CNTL1 写后自动置“数据就绪” */
  uint8_t trigger_count = 0u;
  uint32_t lock_count = 0u;
};

XH_Status FakeReadRegs(void *ctx, uint8_t dev, uint8_t reg, uint8_t *buf, uint32_t len)
{
  auto *d = static_cast<FakeI2c *>(ctx);
  if ((d == nullptr) || (buf == nullptr) || (dev != d->addr) || ((reg + len) > 256u)) {
    return XH_STATUS_ARG_ERR;
  }
  for (uint32_t i = 0u; i < len; ++i) {
    buf[i] = d->regs[reg + i];
  }
  return XH_STATUS_OK;
}

XH_Status FakeWriteRegs(void *ctx, uint8_t dev, uint8_t reg, const uint8_t *data,
                        uint32_t len)
{
  auto *d = static_cast<FakeI2c *>(ctx);
  if ((d == nullptr) || (data == nullptr) || (dev != d->addr)) {
    return XH_STATUS_ARG_ERR;
  }
  for (uint32_t i = 0u; i < len; ++i) {
    if ((reg + i) < 256u) {
      d->regs[reg + i] = data[i];
    }
  }
  if (d->wrote_count < 16u) {
    d->wrote_reg[d->wrote_count] = reg;
    d->wrote_val[d->wrote_count] = data[0];
    d->wrote_count++;
  }
  /* 触发单次测量（CNTL1）：模拟转换完成后置 data-ready */
  if ((reg == 0x0Au) && (len == 1u)) {
    d->trigger_count++;
    if (d->auto_ready) {
      d->regs[0x02] |= 0x01u;
    }
  }
  return XH_STATUS_OK;
}

XH_Status FakeLock(void *ctx, uint32_t /*timeout_ms*/)
{
  auto *d = static_cast<FakeI2c *>(ctx);
  d->lock_count++;
  return XH_STATUS_OK;
}

void FakeUnlock(void *ctx) { (void)ctx; }

void FakeDelay(void *ctx, uint32_t ms)
{
  auto *d = static_cast<FakeI2c *>(ctx);
  d->delay_ms_total += ms;
}

/** @brief 组装一份可用的 I2cOps。 */
XH::IMU::v1::I2cOps MakeOps(FakeI2c *dev)
{
  XH::IMU::v1::I2cOps ops{};
  ops.read_regs = FakeReadRegs;
  ops.write_regs = FakeWriteRegs;
  ops.lock = FakeLock;
  ops.unlock = FakeUnlock;
  ops.delay_ms = FakeDelay;
  ops.ctx = dev;
  ops.dev_addr = dev->addr;
  return ops;
}

/** @brief 把假器件置成“一枚正常 IST8310”。 */
void PrimeDevice(FakeI2c *dev, uint8_t who_am_i = 0x10u)
{
  std::memset(dev->regs, 0, sizeof(dev->regs));
  dev->regs[0x00] = who_am_i;
  dev->wrote_count = 0u;
  dev->trigger_count = 0u;
  dev->delay_ms_total = 0u;
  dev->auto_ready = true;
}

}  // namespace

int main()
{
  /* 无缓冲：崩溃时也能看到最后执行到哪一步（定位用） */
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  using XH::IMU::v1::IST8310;

/* ---- 1) 正常初始化：写入序列与回读校验 ---- */
  {
    FakeI2c dev;
    PrimeDevice(&dev);
    IST8310::Config cfg;
    cfg.i2c = MakeOps(&dev);
    IST8310 mag(cfg);
    Check(mag.Held(), "首次登记应成功");
    Check(mag.Init() == XH_STATUS_OK, "正常 WF8310 初始化应成功");

    /* 初始化表：0x0B=0x08、0x41=0x09、0x42=0xC0、0x0A=0x0B */
    Check(dev.wrote_count >= 4u, "应至少写 4 个配置寄存器");
    Check(dev.regs[0x0B] == 0x08u, "CNTL2(0x0B) 应写 0x08");
    Check(dev.regs[0x41] == 0x09u, "AVG(0x41) 应写 0x09");
    Check(dev.regs[0x42] == 0xC0u, "PD(0x42) 应写 0xC0");
    Check(dev.regs[0x0A] == 0x0Bu, "CNTL1(0x0A) 应写 0x0B");
    Check(dev.lock_count >= 1u, "初始化应持总线锁");

    uint8_t id = 0u;
    Check(mag.ChipId(&id) == XH_STATUS_OK, "取缓存 WHO_AM_I 应成功");
    Check(id == 0x10u, "缓存 WHO_AM_I 应为 0x10");

    /* 能力/型号/Read 语义 */
    Check(mag.Caps() == XH_IMU_v1_CAP_MAG, "能力应仅 MAG");
    Check(std::strcmp(mag.Model(), "IST8310") == 0, "型号名应为 IST8310");
    XH::IMU::v1::Sample s{};
    Check(mag.Read(&s) == XH_STATUS_NOT_SUPPORT, "磁力计 Read() 应返回 NOT_SUPPORT");
  }

/* ---- 2) WHO_AM_I 不匹配 ---- */
  {
    FakeI2c dev;
    PrimeDevice(&dev, 0x55u);
    IST8310::Config cfg;
    cfg.i2c = MakeOps(&dev);
    IST8310 mag(cfg);
    Check(mag.Init() == XH_STATUS_NOT_SUPPORT, "ID 不符应返回 NOT_SUPPORT");
    XH::IMU::v1::Stats st{};
    Check(mag.GetStats(&st) == XH_STATUS_OK, "取统计应成功");
    Check(st.id_mismatch == 1u, "id_mismatch 应计 1 次");
    Check(dev.regs[0x0B] == 0x00u, "ID 不符时不应继续写配置");
  }

/* ---- 3) ReadMag：触发 + 轮询 + 小端换算 ---- */
  {
    FakeI2c dev;
    PrimeDevice(&dev);
    IST8310::Config cfg;
    cfg.i2c = MakeOps(&dev);
    IST8310 mag(cfg);
    Check(mag.Init() == XH_STATUS_OK, "初始化应成功");

    /* X=100(0.0064), Y=-100, Z=1：低字节在前 */
    dev.regs[0x03] = 0x64u;
    dev.regs[0x04] = 0x00u;
    dev.regs[0x05] = 0x9Cu;
    dev.regs[0x06] = 0xFFu;
    dev.regs[0x07] = 0x01u;
    dev.regs[0x08] = 0x00u;
    const uint32_t trig_before = dev.trigger_count;

    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    Check(mag.ReadMag(&mx, &my, &mz) == XH_STATUS_OK, "ReadMag 应成功");
    Check(dev.trigger_count == (trig_before + 1u), "每次读数应触发一次新转换");
    Check((mx > 29.99f) && (mx < 30.01f), "X 换算应为 +30.0 uT");
    Check((my < -29.99f) && (my > -30.01f), "Y 换算应为 -30.0 uT");
    Check((mz > 0.29f) && (mz < 0.31f), "Z 换算应为 +0.3 uT");

    XH::IMU::v1::Stats st{};
    Check(mag.GetStats(&st) == XH_STATUS_OK, "取统计应成功");
    Check(st.reads == 1u, "reads 应计 1 次");
    Check(st.xfer_errors == 0u, "不应有事务错误");
  }

/* ---- 4) 数据不就绪：应超时而不是死等 ---- */
  {
    FakeI2c dev;
    PrimeDevice(&dev);
    dev.auto_ready = false; /* 转换永不完成 */
    IST8310::Config cfg;
    cfg.i2c = MakeOps(&dev);
    cfg.measure_timeout_ms = 5u;
    cfg.poll_interval_ms = 1u;
    IST8310 mag(cfg);
    Check(mag.Init() == XH_STATUS_OK, "初始化应成功");
    dev.regs[0x02] = 0x00u;

    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    Check(mag.ReadMag(&mx, &my, &mz) == XH_STATUS_TIMEOUT, "不就绪应返回 TIMEOUT");
    Check(dev.delay_ms_total >= 5u, "应在超时窗口内轮询过");
  }

/* ---- 5) 独占登记：同地址冲突、异地址共存 ---- */
  {
    FakeI2c dev_a;
    FakeI2c dev_b;
    PrimeDevice(&dev_a);
    PrimeDevice(&dev_b);

    IST8310::Config cfg_a;
    cfg_a.i2c = MakeOps(&dev_a);
    IST8310 a(cfg_a);
    Check(a.Held(), "第一个对象应登记成功");

    /* 同一 ops（同 ctx、同地址）再来一个 → 冲突 */
    IST8310::Config cfg_dup;
    cfg_dup.i2c = MakeOps(&dev_a);
    IST8310 dup(cfg_dup);
    Check(!dup.Held(), "同总线同地址的第二个对象应登记失败");
    Check(dup.Init() == XH_STATUS_BUSY, "未登记对象 Init 应返回 BUSY");

    /* 另一颗器件（不同地址）→ 不冲突 */
    dev_b.addr = 0x0Cu;
    IST8310::Config cfg_b;
    cfg_b.i2c = MakeOps(&dev_b);
    IST8310 b(cfg_b);
    Check(b.Held(), "不同 I2C 地址应可共存");

    /* 地址为 0（未填）→ 参数非法，登记失败 */
    FakeI2c dev_bad;
    PrimeDevice(&dev_bad);
    dev_bad.addr = 0x00u;
    IST8310::Config cfg_bad;
    cfg_bad.i2c = MakeOps(&dev_bad);
    IST8310 bad(cfg_bad);
    Check(!bad.Held(), "地址为 0 应登记失败");
  }

/* ---- 6) C 兼容层：Create/SizeOf/ReadMag/GetCaps ---- */
  {
    FakeI2c dev;
    PrimeDevice(&dev);
    /* 存储块宏面向 32 位目标；64 位主机指针更宽、对象更大，按平台放大 */
    constexpr size_t kStorage =
        (sizeof(void *) == 4u) ? XH_IMU_v1_STORAGE_BYTES : (2u * XH_IMU_v1_STORAGE_BYTES);
    static_assert(sizeof(IST8310) <= kStorage, "IST8310 对象必须塞得进 C 层存储块");
    Check(XH_IMU_v1_SizeOf(XH_IMU_v1_TYPE_IST8310) == sizeof(IST8310),
          "SizeOf 应等于对象大小");

    XH_IMU_v1_Config c{};
    c.type = XH_IMU_v1_TYPE_IST8310;
    c.i2c = MakeOps(&dev);
    c.lock_timeout_ms = 50u;
    alignas(XH_IMU_v1_STORAGE_ALIGN) static unsigned char storage[kStorage];
    XH_IMU_v1_Handle h = nullptr;
    Check(XH_IMU_v1_Create(storage, sizeof(storage), &c, &h) == XH_STATUS_OK,
          "C 层 Create 应成功");
    Check(XH_IMU_v1_Held(h) == 1u, "C 层 Held 应为 1");
    Check(XH_IMU_v1_Init(h) == XH_STATUS_OK, "C 层 Init 应成功");
    Check(XH_IMU_v1_GetCaps(h) == XH_IMU_v1_CAP_MAG, "C 层能力应为 MAG");
    Check(std::strcmp(XH_IMU_v1_Model(h), "IST8310") == 0, "C 层型号名正确");

    dev.regs[0x03] = 0x0Au;
    dev.regs[0x04] = 0x00u;
    dev.regs[0x05] = 0x00u;
    dev.regs[0x06] = 0x00u;
    dev.regs[0x07] = 0x00u;
    dev.regs[0x08] = 0x00u;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    Check(XH_IMU_v1_ReadMag(h, &mx, &my, &mz) == XH_STATUS_OK, "C 层 ReadMag 应成功");
    Check((mx > 2.99f) && (mx < 3.01f), "C 层 X 换算应为 +3.0 uT");

    uint8_t id = 0u;
    Check(XH_IMU_v1_IST8310_ChipId(h, &id) == XH_STATUS_OK, "C 层取 WHO_AM_I 应成功");
    Check(id == 0x10u, "C 层 WHO_AM_I 应为 0x10");

    XH_IMU_v1_Destroy(h);
    /* 句柄在 Destroy 后即失效（文档要求每个句柄只 Destroy 一次），
       因此不能再去查它——用"同总线同地址能重新登记"来验证登记已释放。 */
    IST8310::Config again_cfg;
    again_cfg.i2c = MakeOps(&dev);
    IST8310 again(again_cfg);
    Check(again.Held(), "Destroy 后同 I2C 地址应可重新登记");
  }

  if (g_failures == 0) {
    std::printf("all IST8310 tests passed\n");
    return 0;
  }
  std::printf("%d check(s) failed\n", g_failures);
  return 1;
}
