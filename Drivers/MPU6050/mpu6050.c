#include "mpu6050.h"

void mpu6050_default_config(mpu6050_config_t *cfg)
{
    if (cfg != NULL) {
        *cfg = (mpu6050_config_t){
            .addr = MPU6050_ADDR_AD0_LOW,
            .accel_range = MPU6050_ACCEL_8G,
            .gyro_range = MPU6050_GYRO_500DPS,
            .dlpf_cfg = 3,
            .sample_div = 9
        };
    }
}

int mpu6050_init(mpu6050_t *dev, const mpu6050_config_t *cfg)
{
    static const float accel_scale[] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
    static const float gyro_scale[] = {131.0f, 65.5f, 32.8f, 16.4f};
    static const uint8_t regs[] = {
        MPU6050_REG_PWR_MGMT_1, MPU6050_REG_SMPLRT_DIV, MPU6050_REG_CONFIG,
        MPU6050_REG_GYRO_CONFIG, MPU6050_REG_ACCEL_CONFIG
    };
    uint8_t who;
    mpu6050_config_t config;

    if (dev == NULL) {
        return MPU6050_ERR_ARG;
    }
    dev->initialized = false;
    if (cfg == NULL || cfg->bus.write == NULL || cfg->bus.read == NULL ||
        (cfg->addr != MPU6050_ADDR_AD0_LOW && cfg->addr != MPU6050_ADDR_AD0_HIGH) ||
        (unsigned)cfg->accel_range > MPU6050_ACCEL_16G ||
        (unsigned)cfg->gyro_range > MPU6050_GYRO_2000DPS || cfg->dlpf_cfg > 6) {
        return MPU6050_ERR_ARG;
    }
    /* Sao chép trước khi reset để chấp nhận cfg == &dev->cfg. */
    config = *cfg;
    *dev = (mpu6050_t){.cfg = config};
    dev->accel_lsb_per_g = accel_scale[config.accel_range];
    dev->gyro_lsb_per_dps = gyro_scale[config.gyro_range];
    if (config.bus.read(config.bus.ctx, config.addr, MPU6050_REG_WHO_AM_I,
                        &who, 1) != 0) {
        return MPU6050_ERR_BUS;
    }
    if (who != MPU6050_WHO_AM_I_VALUE) {
        return MPU6050_ERR_NOT_FOUND;
    }
    {
        const uint8_t values[] = {1, config.sample_div, config.dlpf_cfg,
                                 (uint8_t)(config.gyro_range << 3),
                                 (uint8_t)(config.accel_range << 3)};
        for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i) {
            if (config.bus.write(config.bus.ctx, config.addr, regs[i],
                                 &values[i], 1) != 0) {
                return MPU6050_ERR_BUS;
            }
        }
    }
    dev->initialized = true;
    return MPU6050_OK;
}

static float signed_be(const uint8_t *bytes)
{
    int32_t value = ((int32_t)bytes[0] << 8) | bytes[1];
    if (value >= 32768) {
        value -= 65536;
    }
    return (float)value;
}

static int read_unadjusted(mpu6050_t *dev, mpu6050_data_t *out)
{
    uint8_t raw[14];
    if (dev->cfg.bus.read(dev->cfg.bus.ctx, dev->cfg.addr,
                          MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw)) != 0) {
        return MPU6050_ERR_BUS;
    }
    *out = (mpu6050_data_t){
        .ax_g = signed_be(raw) / dev->accel_lsb_per_g,
        .ay_g = signed_be(raw + 2) / dev->accel_lsb_per_g,
        .az_g = signed_be(raw + 4) / dev->accel_lsb_per_g,
        .temp_c = signed_be(raw + 6) / 340.0f + 36.53f,
        .gx_dps = signed_be(raw + 8) / dev->gyro_lsb_per_dps,
        .gy_dps = signed_be(raw + 10) / dev->gyro_lsb_per_dps,
        .gz_dps = signed_be(raw + 12) / dev->gyro_lsb_per_dps
    };
    return MPU6050_OK;
}

int mpu6050_read(mpu6050_t *dev, mpu6050_data_t *out)
{
    mpu6050_data_t data;
    int result;
    if (dev == NULL || out == NULL) {
        return MPU6050_ERR_ARG;
    }
    if (!dev->initialized) {
        return MPU6050_ERR_NOT_INIT;
    }
    result = read_unadjusted(dev, &data);
    if (result != MPU6050_OK) {
        return result;
    }
    data.ax_g -= dev->accel_offset_g[0];
    data.ay_g -= dev->accel_offset_g[1];
    data.az_g -= dev->accel_offset_g[2];
    data.gx_dps -= dev->gyro_offset_dps[0];
    data.gy_dps -= dev->gyro_offset_dps[1];
    data.gz_dps -= dev->gyro_offset_dps[2];
    *out = data;
    return MPU6050_OK;
}

int mpu6050_calibrate(mpu6050_t *dev, uint16_t samples, uint32_t delay_ms)
{
    float sums[6] = {0.0f};
    if (dev == NULL || samples == 0) {
        return MPU6050_ERR_ARG;
    }
    if (!dev->initialized) {
        return MPU6050_ERR_NOT_INIT;
    }
    for (uint16_t i = 0; i < samples; ++i) {
        mpu6050_data_t data;
        int result = read_unadjusted(dev, &data);
        if (result != MPU6050_OK) {
            return result;
        }
        sums[0] += data.ax_g;
        sums[1] += data.ay_g;
        sums[2] += data.az_g;
        sums[3] += data.gx_dps;
        sums[4] += data.gy_dps;
        sums[5] += data.gz_dps;
        if (i + 1u < samples && dev->cfg.bus.delay_ms != NULL) {
            dev->cfg.bus.delay_ms(dev->cfg.bus.ctx, delay_ms);
        }
    }
    /* Chỉ cập nhật offset khi toàn bộ mẫu đã đọc thành công. */
    for (size_t i = 0; i < 3; ++i) {
        dev->accel_offset_g[i] = sums[i] / (float)samples;
        dev->gyro_offset_dps[i] = sums[i + 3] / (float)samples;
    }
    dev->accel_offset_g[2] -= 1.0f;
    return MPU6050_OK;
}
