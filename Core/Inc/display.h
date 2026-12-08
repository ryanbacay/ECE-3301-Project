#ifndef LEVEL_COMPASS_DISPLAY_H
#define LEVEL_COMPASS_DISPLAY_H

#include "main.h"

#define DISPLAY_WIDTH       240U
#define DISPLAY_HEIGHT      240U
#define DISPLAY_BUFFER_SIZE (DISPLAY_WIDTH * DISPLAY_HEIGHT / 2U)

/* Adafruit 4313, ST7789 TFT.
 * CS = PB0; reset = PA0; D/C = PA1; SPI1 SCK = PA5; MOSI = PA7.
 * No microSD support is needed.
 */
#define DISPLAY_TFT_CS_PORT Display_CS_GPIO_Port
#define DISPLAY_TFT_CS_PIN  Display_CS_Pin

/* Call once AFTER MX_GPIO_Init() and MX_SPI1_Init(), from main(), not an ISR.
 * Configures SPI1 for byte transfers at about 21.25 MHz on this 170 MHz MCU.
 * Returns the HAL error if initialization or any SPI transfer fails.
 */
HAL_StatusTypeDef Display_Init(void);

/* Draw into the EXISTING main.c frame_buffer: two palette pixels per byte.
 * These functions do not allocate another framebuffer or send SPI data.
 * Level input: signed roll in degrees, positive toward the right.
 * Compass input: degrees clockwise from north (0=N, 90=E, 180=S, 270=W).
 */
void Display_DrawLevel(uint8_t *buffer, float angle_deg);
void Display_DrawCompass(uint8_t *buffer, float heading_deg);

/* Rotate the next and subsequent frames by 180 degrees when flipped is nonzero. */
void Display_SetFlipped(uint8_t flipped);

/* Convert the packed buffer to RGB565 one row at a time and send to the TFT.
 * Call from main(), not an ISR. A zero-filled buffer (or NULL) clears to black.
 * Drawing and transfer must not run concurrently; this is a blocking driver.
 */
HAL_StatusTypeDef Display_Update(const uint8_t *buffer);

#endif
