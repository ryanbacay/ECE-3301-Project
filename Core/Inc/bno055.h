#ifndef BNO055_H
#define BNO055_H
#include "stm32g4xx_hal.h"

#define BNO055_CALIBRATION_PROFILE_SIZE 22U

typedef struct {
    float heading_deg, roll_deg, pitch_deg;
    float mag_x_uT, mag_y_uT, mag_z_uT;
    float gravity_x_mps2, gravity_y_mps2, gravity_z_mps2;
    uint8_t calibration; /* Bits 7:6 system, 5:4 gyro, 3:2 accel, 1:0 mag. */
} BNO055_Data;
HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef BNO055_I2C_Test(I2C_HandleTypeDef *bus, uint8_t *chip_id);
HAL_StatusTypeDef BNO055_Read(I2C_HandleTypeDef *bus, BNO055_Data *out);
HAL_StatusTypeDef BNO055_ClearInterrupt(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef BNO055_GetCalibrationStatus(I2C_HandleTypeDef *bus, uint8_t *status);
HAL_StatusTypeDef BNO055_ReadCalibrationProfile(I2C_HandleTypeDef *bus, uint8_t *profile);
HAL_StatusTypeDef BNO055_ApplyCalibrationProfile(I2C_HandleTypeDef *bus, const uint8_t *profile);
#endif
