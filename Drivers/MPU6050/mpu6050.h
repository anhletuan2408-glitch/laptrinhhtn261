/**
 * @file mpu6050.h
 * @brief Driver MPU6050 (lớp Driver) — lõi C thuần, không phụ thuộc SDK.
 *
 * Truy cập I2C qua bảng con trỏ hàm mpu6050_bus_t nên test được trên PC bằng bus giả.
 * Port cho STM32F411 (HAL) nằm ở port/mpu6050_port_stm32.h.
 *
 * Hệ trục khi gắn trên xe: +X = phía trước, +Y = bên trái, +Z = hướng lên.
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Địa chỉ & thanh ghi ---- */
#define MPU6050_ADDR_AD0_LOW   0x68u
#define MPU6050_ADDR_AD0_HIGH  0x69u

#define MPU6050_REG_SMPLRT_DIV    0x19u
#define MPU6050_REG_CONFIG        0x1Au
#define MPU6050_REG_GYRO_CONFIG   0x1Bu
#define MPU6050_REG_ACCEL_CONFIG  0x1Cu
#define MPU6050_REG_ACCEL_XOUT_H  0x3Bu  /* 14 byte: AX,AY,AZ,TEMP,GX,GY,GZ (big-endian int16) */
#define MPU6050_REG_PWR_MGMT_1    0x6Bu
#define MPU6050_REG_WHO_AM_I      0x75u
#define MPU6050_WHO_AM_I_VALUE    0x68u

/* ---- Mã lỗi ---- */
#define MPU6050_OK             0
#define MPU6050_ERR_ARG       (-1)  /* tham số NULL / không hợp lệ */
#define MPU6050_ERR_BUS       (-2)  /* hàm bus trả lỗi */
#define MPU6050_ERR_NOT_FOUND (-3)  /* WHO_AM_I sai */
#define MPU6050_ERR_NOT_INIT  (-4)  /* chưa gọi mpu6050_init thành công */

/**
 * Lớp trừu tượng bus I2C. Mỗi hàm trả 0 nếu OK, khác 0 nếu lỗi.
 * delay_ms có thể NULL (khi đó không chờ).
 */
typedef struct {
    int  (*write)(void *ctx, uint8_t dev_addr, uint8_t reg, const uint8_t *data, size_t len);
    int  (*read)(void *ctx, uint8_t dev_addr, uint8_t reg, uint8_t *data, size_t len);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} mpu6050_bus_t;

typedef enum {
    MPU6050_ACCEL_2G  = 0,  /* 16384 LSB/g */
    MPU6050_ACCEL_4G  = 1,  /*  8192 LSB/g */
    MPU6050_ACCEL_8G  = 2,  /*  4096 LSB/g */
    MPU6050_ACCEL_16G = 3   /*  2048 LSB/g */
} mpu6050_accel_range_t;

typedef enum {
    MPU6050_GYRO_250DPS  = 0,  /* 131.0 LSB/(°/s) */
    MPU6050_GYRO_500DPS  = 1,  /*  65.5 */
    MPU6050_GYRO_1000DPS = 2,  /*  32.8 */
    MPU6050_GYRO_2000DPS = 3   /*  16.4 */
} mpu6050_gyro_range_t;

typedef struct {
    mpu6050_bus_t         bus;
    uint8_t               addr;         /* MPU6050_ADDR_AD0_LOW mặc định */
    mpu6050_accel_range_t accel_range;  /* mặc định ±8 g (đủ đo va chạm) */
    mpu6050_gyro_range_t  gyro_range;   /* mặc định ±500 °/s */
    uint8_t               dlpf_cfg;     /* 0..6 ghi vào CONFIG; mặc định 3 (~44 Hz) */
    uint8_t               sample_div;   /* SMPLRT_DIV; mặc định 9 (100 Hz khi DLPF bật) */
} mpu6050_config_t;

/** Dữ liệu đã đổi đơn vị và đã trừ offset hiệu chuẩn. */
typedef struct {
    float ax_g, ay_g, az_g;        /* gia tốc, đơn vị g */
    float gx_dps, gy_dps, gz_dps;  /* vận tốc góc, °/s */
    float temp_c;                  /* nhiệt độ chip = raw/340 + 36.53 */
} mpu6050_data_t;

typedef struct {
    mpu6050_config_t cfg;
    float accel_lsb_per_g;
    float gyro_lsb_per_dps;
    float accel_offset_g[3];   /* trừ vào ax,ay,az */
    float gyro_offset_dps[3];  /* trừ vào gx,gy,gz */
    bool  initialized;
} mpu6050_t;

/** Điền cấu hình mặc định (bus để trống — người gọi tự gán). */
void mpu6050_default_config(mpu6050_config_t *cfg);

/**
 * Kiểm tra WHO_AM_I (chấp nhận 0x68), đánh thức chip (PWR_MGMT_1 = 0x01: clock PLL gyro X),
 * ghi SMPLRT_DIV, CONFIG, GYRO_CONFIG (range<<3), ACCEL_CONFIG (range<<3).
 * Offset được reset về 0. Trả MPU6050_OK hoặc mã lỗi.
 */
int mpu6050_init(mpu6050_t *dev, const mpu6050_config_t *cfg);

/** Đọc burst 14 byte từ 0x3B, đổi đơn vị, trừ offset. */
int mpu6050_read(mpu6050_t *dev, mpu6050_data_t *out);

/**
 * Hiệu chuẩn khi xe đứng yên, nằm ngang: lấy trung bình `samples` mẫu (chờ delay_ms giữa các mẫu),
 * đặt offset sao cho sau hiệu chuẩn ax≈0, ay≈0, az≈+1 g, gyro≈0.
 * samples == 0 → MPU6050_ERR_ARG. Lỗi bus giữa chừng → giữ nguyên offset cũ, trả lỗi.
 */
int mpu6050_calibrate(mpu6050_t *dev, uint16_t samples, uint32_t delay_ms);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H */
