#include "mpu6050.h"

#include <stddef.h>
#include "../Bus/i2c_reg.h"
#include "../../Core/board_config.h"

#define REG_SMPLRT_DIV    0x19U
#define REG_CONFIG        0x1AU
#define REG_GYRO_CONFIG   0x1BU
#define REG_ACCEL_CONFIG  0x1CU
#define REG_ACCEL_XOUT_H  0x3BU
#define REG_PWR_MGMT_1    0x6BU
#define REG_WHO_AM_I      0x75U

// +/-8g -> 4096 LSB/g, +/-500 dps -> 65.5 LSB/dps
#define ACCEL_SCALE   4096.0f
#define GYRO_SCALE    65.5f

static bool mpu_write(uint8_t reg, uint8_t val)
{
    return CBB_I2C_WriteReg(CBB_MPU6050_ADDR, reg, &val, 1U);
}

bool CBB_MPU6050_Init(void)
{
    uint8_t who = 0;
    if (!CBB_I2C_ReadReg(CBB_MPU6050_ADDR, REG_WHO_AM_I, &who, 1U)) {
        return false;
    }
    if ((who & 0x7EU) != 0x68U) {
        return false;
    }

    // thoat sleep, DLPF ~44Hz, 100Hz, +/-500dps, +/-8g
    if (!mpu_write(REG_PWR_MGMT_1, 0x01U)) return false;
    if (!mpu_write(REG_CONFIG, 0x03U)) return false;
    if (!mpu_write(REG_SMPLRT_DIV, 9U)) return false;
    if (!mpu_write(REG_GYRO_CONFIG, 0x08U)) return false;
    if (!mpu_write(REG_ACCEL_CONFIG, 0x10U)) return false;
    return true;
}

bool CBB_MPU6050_ReadImu(CBB_ImuData *imu)
{
    uint8_t buf[14];
    int16_t ax, ay, az, gx, gy, gz;

    if (imu == NULL) return false;
    if (!CBB_I2C_ReadReg(CBB_MPU6050_ADDR, REG_ACCEL_XOUT_H, buf, 14U)) {
        return false;
    }

    ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    // buf[6..7] la nhiet do, bo qua
    gx = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
    gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    imu->accel_x_g = (float)ax / ACCEL_SCALE;
    imu->accel_y_g = (float)ay / ACCEL_SCALE;
    imu->accel_z_g = (float)az / ACCEL_SCALE;
    imu->gyro_x_dps = (float)gx / GYRO_SCALE;
    imu->gyro_y_dps = (float)gy / GYRO_SCALE;
    imu->gyro_z_dps = (float)gz / GYRO_SCALE;
    return true;
}

bool CBB_MPU6050_ReadAccel(CBB_Accel *accel)
{
    CBB_ImuData imu;
    if (accel == NULL) return false;
    if (!CBB_MPU6050_ReadImu(&imu)) return false;

    accel->x_g = imu.accel_x_g;
    accel->y_g = imu.accel_y_g;
    accel->z_g = imu.accel_z_g;
    return true;
}
