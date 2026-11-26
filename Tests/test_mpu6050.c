#include "mpu6050.h"
#include "test_common.h"

#include <string.h>

typedef struct {
    uint8_t regs[256];
    uint8_t addr;
    uint8_t write_regs[8];
    uint8_t write_values[8];
    unsigned reads, writes, delays;
    unsigned fail_read, fail_write;
    uint32_t last_delay;
    int changing_samples;
} fake_bus_t;

static int fake_write(void *ctx, uint8_t addr, uint8_t reg,
                      const uint8_t *data, size_t len)
{
    fake_bus_t *bus = ctx;
    CHECK(addr == bus->addr);
    CHECK(len == 1);
    CHECK(bus->reads >= 1);
    ++bus->writes;
    if (bus->writes == bus->fail_write) {
        return -9;
    }
    CHECK(bus->writes <= 8);
    if (bus->writes <= 8) {
        bus->write_regs[bus->writes - 1] = reg;
        bus->write_values[bus->writes - 1] = data[0];
    }
    memcpy(bus->regs + reg, data, len);
    return 0;
}

static void set_raw(fake_bus_t *bus, unsigned word, int value)
{
    uint16_t bits = (uint16_t)value;
    bus->regs[MPU6050_REG_ACCEL_XOUT_H + word * 2] = (uint8_t)(bits >> 8);
    bus->regs[MPU6050_REG_ACCEL_XOUT_H + word * 2 + 1] = (uint8_t)bits;
}

static int fake_read(void *ctx, uint8_t addr, uint8_t reg,
                     uint8_t *data, size_t len)
{
    fake_bus_t *bus = ctx;
    CHECK(addr == bus->addr);
    CHECK((reg == MPU6050_REG_WHO_AM_I && len == 1 && bus->writes == 0) ||
          (reg == MPU6050_REG_ACCEL_XOUT_H && len == 14));
    ++bus->reads;
    if (bus->reads == bus->fail_read) {
        return 7;
    }
    if (reg == MPU6050_REG_ACCEL_XOUT_H && bus->changing_samples) {
        set_raw(bus, 0, bus->changing_samples * 512);
        ++bus->changing_samples;
    }
    memcpy(data, bus->regs + reg, len);
    return 0;
}

static void fake_delay(void *ctx, uint32_t ms)
{
    fake_bus_t *bus = ctx;
    ++bus->delays;
    bus->last_delay = ms;
}

static void setup(fake_bus_t *bus, mpu6050_config_t *cfg)
{
    *bus = (fake_bus_t){.addr = MPU6050_ADDR_AD0_LOW};
    bus->regs[MPU6050_REG_WHO_AM_I] = MPU6050_WHO_AM_I_VALUE;
    mpu6050_default_config(cfg);
    cfg->bus = (mpu6050_bus_t){fake_write, fake_read, fake_delay, bus};
}

TEST(defaults)
{
    mpu6050_config_t cfg;
    memset(&cfg, 0xff, sizeof(cfg));
    mpu6050_default_config(&cfg);
    CHECK(cfg.addr == MPU6050_ADDR_AD0_LOW);
    CHECK(cfg.accel_range == MPU6050_ACCEL_8G);
    CHECK(cfg.gyro_range == MPU6050_GYRO_500DPS);
    CHECK(cfg.dlpf_cfg == 3 && cfg.sample_div == 9);
    CHECK(cfg.bus.read == NULL && cfg.bus.write == NULL);
    CHECK(cfg.bus.delay_ms == NULL && cfg.bus.ctx == NULL);
    mpu6050_default_config(NULL);
}

TEST(init_ranges_and_order)
{
    const uint8_t regs[] = {0x6b, 0x19, 0x1a, 0x1b, 0x1c};
    const float accel[] = {16384, 8192, 4096, 2048};
    const float gyro[] = {131, 65.5f, 32.8f, 16.4f};
    for (unsigned a = 0; a < 4; ++a) {
        for (unsigned g = 0; g < 4; ++g) {
            fake_bus_t bus;
            mpu6050_config_t cfg;
            mpu6050_t dev = {0};
            setup(&bus, &cfg);
            cfg.accel_range = (mpu6050_accel_range_t)a;
            cfg.gyro_range = (mpu6050_gyro_range_t)g;
            cfg.addr = bus.addr = MPU6050_ADDR_AD0_HIGH;
            cfg.sample_div = 255;
            cfg.dlpf_cfg = 6;
            dev.accel_offset_g[0] = dev.gyro_offset_dps[0] = 9;
            CHECK(mpu6050_init(&dev, &cfg) == MPU6050_OK);
            CHECK(dev.initialized && bus.reads == 1 && bus.writes == 5);
            CHECK(memcmp(regs, bus.write_regs, sizeof(regs)) == 0);
            CHECK(bus.write_values[0] == 1 && bus.write_values[1] == 255);
            CHECK(bus.write_values[2] == 6);
            CHECK(bus.write_values[3] == (g << 3));
            CHECK(bus.write_values[4] == (a << 3));
            CHECK_NEAR(dev.accel_lsb_per_g, accel[a], 1e-6);
            CHECK_NEAR(dev.gyro_lsb_per_dps, gyro[g], 1e-6);
            for (unsigned i = 0; i < 3; ++i) {
                CHECK(dev.accel_offset_g[i] == 0 && dev.gyro_offset_dps[i] == 0);
            }
        }
    }
}

TEST(identity_and_init_bus_errors)
{
    for (unsigned fail = 0; fail <= 6; ++fail) {
        fake_bus_t bus;
        mpu6050_config_t cfg;
        mpu6050_t dev = {.initialized = true};
        mpu6050_data_t data;
        setup(&bus, &cfg);
        if (fail == 0) {
            bus.regs[MPU6050_REG_WHO_AM_I] = 0x69;
        } else if (fail == 1) {
            bus.fail_read = 1;
        } else {
            bus.fail_write = fail - 1;
        }
        CHECK(mpu6050_init(&dev, &cfg) ==
              (fail == 0 ? MPU6050_ERR_NOT_FOUND : MPU6050_ERR_BUS));
        CHECK(!dev.initialized);
        CHECK(bus.writes == (fail < 2 ? 0 : fail - 1));
        CHECK(mpu6050_read(&dev, &data) == MPU6050_ERR_NOT_INIT);
    }
}

TEST(conversion_all_ranges)
{
    const float accel[] = {16384, 8192, 4096, 2048};
    const float gyro[] = {131, 65.5f, 32.8f, 16.4f};
    for (unsigned r = 0; r < 4; ++r) {
        fake_bus_t bus;
        mpu6050_config_t cfg;
        mpu6050_t dev;
        mpu6050_data_t data;
        setup(&bus, &cfg);
        cfg.accel_range = (mpu6050_accel_range_t)r;
        cfg.gyro_range = (mpu6050_gyro_range_t)r;
        CHECK(mpu6050_init(&dev, &cfg) == 0);
        set_raw(&bus, 0, -32768);
        set_raw(&bus, 1, 32767);
        set_raw(&bus, 2, -257);
        set_raw(&bus, 3, -340);
        set_raw(&bus, 4, -12345);
        set_raw(&bus, 5, 23456);
        set_raw(&bus, 6, -1);
        CHECK(mpu6050_read(&dev, &data) == 0);
        CHECK_NEAR(data.ax_g, -32768 / accel[r], 1e-5);
        CHECK_NEAR(data.ay_g, 32767 / accel[r], 1e-5);
        CHECK_NEAR(data.az_g, -257 / accel[r], 1e-5);
        CHECK_NEAR(data.temp_c, 35.53, 1e-4);
        CHECK_NEAR(data.gx_dps, -12345 / gyro[r], 1e-4);
        CHECK_NEAR(data.gy_dps, 23456 / gyro[r], 1e-4);
        CHECK_NEAR(data.gz_dps, -1 / gyro[r], 1e-5);
    }
}

TEST(read_offsets_and_bus_error)
{
    fake_bus_t bus;
    mpu6050_config_t cfg;
    mpu6050_t dev;
    mpu6050_data_t data;
    setup(&bus, &cfg);
    CHECK(mpu6050_init(&dev, &cfg) == 0);
    for (unsigned i = 0; i < 3; ++i) {
        dev.accel_offset_g[i] = (float)i + 1;
        dev.gyro_offset_dps[i] = (float)i + 4;
    }
    CHECK(mpu6050_read(&dev, &data) == 0);
    CHECK(data.ax_g == -1 && data.ay_g == -2 && data.az_g == -3);
    CHECK(data.gx_dps == -4 && data.gy_dps == -5 && data.gz_dps == -6);
    CHECK_NEAR(data.temp_c, 36.53, 1e-4);
    bus.fail_read = bus.reads + 1;
    CHECK(mpu6050_read(&dev, &data) == MPU6050_ERR_BUS);
    CHECK(data.ax_g == -1 && data.gz_dps == -6);
}

TEST(calibration_and_repeat)
{
    fake_bus_t bus;
    mpu6050_config_t cfg;
    mpu6050_t dev;
    mpu6050_data_t data;
    const int words[] = {512, -256, 4608, -680, 655, -131, 262};
    setup(&bus, &cfg);
    CHECK(mpu6050_init(&dev, &cfg) == 0);
    for (unsigned i = 0; i < 7; ++i) {
        set_raw(&bus, i, words[i]);
    }
    for (unsigned repeat = 0; repeat < 2; ++repeat) {
        CHECK(mpu6050_calibrate(&dev, 4, 7) == 0);
        CHECK(mpu6050_read(&dev, &data) == 0);
        CHECK_NEAR(data.ax_g, 0, 1e-6);
        CHECK_NEAR(data.ay_g, 0, 1e-6);
        CHECK_NEAR(data.az_g, 1, 1e-6);
        CHECK_NEAR(data.gx_dps, 0, 1e-6);
        CHECK_NEAR(data.gy_dps, 0, 1e-6);
        CHECK_NEAR(data.gz_dps, 0, 1e-6);
        CHECK_NEAR(data.temp_c, 34.53, 1e-4);
        CHECK(bus.delays == (repeat + 1) * 3 && bus.last_delay == 7);
    }
    cfg = dev.cfg;
    cfg.bus.delay_ms = NULL;
    bus.writes = 0;
    CHECK(mpu6050_init(&dev, &cfg) == 0);
    CHECK(mpu6050_calibrate(&dev, 2, 10) == 0);
    CHECK(bus.delays == 6);
    CHECK(mpu6050_calibrate(&dev, 1, 10) == 0);
    CHECK(bus.delays == 6);
}

TEST(calibration_average_and_failure)
{
    fake_bus_t bus;
    mpu6050_config_t cfg;
    mpu6050_t dev;
    float old_accel[3], old_gyro[3];
    setup(&bus, &cfg);
    CHECK(mpu6050_init(&dev, &cfg) == 0);
    bus.changing_samples = 1;
    CHECK(mpu6050_calibrate(&dev, 3, 2) == 0);
    CHECK_NEAR(dev.accel_offset_g[0], 1024.0 / 4096, 1e-6);
    for (unsigned i = 0; i < 3; ++i) {
        dev.gyro_offset_dps[i] = (float)i + 2;
    }
    memcpy(old_accel, dev.accel_offset_g, sizeof(old_accel));
    memcpy(old_gyro, dev.gyro_offset_dps, sizeof(old_gyro));
    bus.fail_read = bus.reads + 2;
    CHECK(mpu6050_calibrate(&dev, 3, 5) == MPU6050_ERR_BUS);
    CHECK(memcmp(old_accel, dev.accel_offset_g, sizeof(old_accel)) == 0);
    CHECK(memcmp(old_gyro, dev.gyro_offset_dps, sizeof(old_gyro)) == 0);
    CHECK(bus.last_delay == 5);
}

TEST(invalid_arguments)
{
    fake_bus_t bus;
    mpu6050_config_t cfg;
    mpu6050_t dev = {0};
    mpu6050_data_t data;
    setup(&bus, &cfg);
    CHECK(mpu6050_init(NULL, &cfg) == MPU6050_ERR_ARG);
    CHECK(mpu6050_init(&dev, NULL) == MPU6050_ERR_ARG);
    CHECK(mpu6050_read(NULL, &data) == MPU6050_ERR_ARG);
    CHECK(mpu6050_read(&dev, NULL) == MPU6050_ERR_ARG);
    CHECK(mpu6050_read(&dev, &data) == MPU6050_ERR_NOT_INIT);
    CHECK(mpu6050_calibrate(NULL, 1, 0) == MPU6050_ERR_ARG);
    CHECK(mpu6050_calibrate(&dev, 0, 0) == MPU6050_ERR_ARG);
    CHECK(mpu6050_calibrate(&dev, 1, 0) == MPU6050_ERR_NOT_INIT);
    for (unsigned invalid = 0; invalid < 8; ++invalid) {
        setup(&bus, &cfg);
        switch (invalid) {
        case 0: cfg.bus.read = NULL; break;
        case 1: cfg.bus.write = NULL; break;
        case 2: cfg.addr = 0x70; break;
        case 3: cfg.accel_range = (mpu6050_accel_range_t)4; break;
        case 4: cfg.accel_range = (mpu6050_accel_range_t)-1; break;
        case 5: cfg.gyro_range = (mpu6050_gyro_range_t)4; break;
        case 6: cfg.gyro_range = (mpu6050_gyro_range_t)-1; break;
        default: cfg.dlpf_cfg = 7; break;
        }
        CHECK(mpu6050_init(&dev, &cfg) == MPU6050_ERR_ARG);
        CHECK(!dev.initialized && bus.reads == 0 && bus.writes == 0);
    }
}

int main(void)
{
    RUN(defaults);
    RUN(init_ranges_and_order);
    RUN(identity_and_init_bus_errors);
    RUN(conversion_all_ranges);
    RUN(read_offsets_and_bus_error);
    RUN(calibration_and_repeat);
    RUN(calibration_average_and_failure);
    RUN(invalid_arguments);
    return TEST_REPORT();
}
