#include "telemetry.h"
#include <math.h>
#include <stdio.h>
#define TELEMETRY_PERIOD_MS 500U

void Telemetry_Update(I2C_HandleTypeDef *bus, BNO055_Data *orientation,
                      HAL_StatusTypeDef (*read_orientation)(void))
{
    static uint32_t last_tick;
    if ((HAL_GetTick() - last_tick) < TELEMETRY_PERIOD_MS) return;
    last_tick = HAL_GetTick();
    if (read_orientation() != HAL_OK) {
        printf("ANGLE read failed, I2C error=0x%08lX\r\n",
               (unsigned long)HAL_I2C_GetError(bus));
        return;
    }
    int32_t h = (int32_t)lroundf(orientation->heading_deg * 100.0f);
    int32_t r = (int32_t)lroundf(orientation->roll_deg * 100.0f);
    int32_t p = (int32_t)lroundf(orientation->pitch_deg * 100.0f);
    uint32_t ha = (uint32_t)(h < 0 ? -h : h);
    uint32_t ra = (uint32_t)(r < 0 ? -r : r);
    uint32_t pa = (uint32_t)(p < 0 ? -p : p);
    printf("ANGLES H=%s%lu.%02lu R=%s%lu.%02lu P=%s%lu.%02lu deg CAL=0x%02X SYS=%u GYR=%u ACC=%u MAG=%u\r\n",
           h < 0 ? "-" : "", (unsigned long)(ha / 100U), (unsigned long)(ha % 100U),
           r < 0 ? "-" : "", (unsigned long)(ra / 100U), (unsigned long)(ra % 100U),
           p < 0 ? "-" : "", (unsigned long)(pa / 100U), (unsigned long)(pa % 100U),
           (unsigned int)orientation->calibration,
           (unsigned int)((orientation->calibration >> 6) & 3U),
           (unsigned int)((orientation->calibration >> 4) & 3U),
           (unsigned int)((orientation->calibration >> 2) & 3U),
           (unsigned int)(orientation->calibration & 3U));
    last_tick = HAL_GetTick();
}

