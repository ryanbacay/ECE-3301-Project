#ifndef CALIBRATION_H
#define CALIBRATION_H
#include "stm32g4xx_hal.h"
uint8_t Calibration_Load(uint8_t *profile);
HAL_StatusTypeDef Calibration_Run(I2C_HandleTypeDef *bus);
#endif
