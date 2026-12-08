#ifndef TELEMETRY_H
#define TELEMETRY_H
#include "bno055.h"
void Telemetry_Update(I2C_HandleTypeDef *bus, BNO055_Data *orientation,
                      HAL_StatusTypeDef (*read_orientation)(void));
#endif
