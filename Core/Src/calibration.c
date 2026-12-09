#include "calibration.h"
#include "bno055.h"
#include <stdio.h>
#include <string.h>

#define CALIBRATION_FLASH_MAGIC 0x43414C32U
#define CALIBRATION_RECORD_SIZE 32U
#define CALIBRATION_PROFILE_OFFSET 4U
#define CALIBRATION_CHECKSUM_OFFSET 28U
extern IWDG_HandleTypeDef hiwdg;
extern const uint8_t __calibration_flash_start[FLASH_PAGE_SIZE];
#define CALIBRATION_FLASH_ADDRESS ((uint32_t)(uintptr_t)__calibration_flash_start)

static uint32_t calibration_checksum(const uint8_t *profile)
{
    uint32_t checksum = CALIBRATION_FLASH_MAGIC;
    for (uint8_t i = 0; i < BNO055_CALIBRATION_PROFILE_SIZE; i++)
        checksum = (checksum << 5) - checksum + profile[i];
    return checksum;
}

uint8_t Calibration_Load(uint8_t *profile)
{
    const uint8_t *stored = (const uint8_t *)CALIBRATION_FLASH_ADDRESS;
    uint32_t magic;
    uint32_t checksum;

    memcpy(&magic, stored, sizeof(magic));
    memcpy(profile, stored + CALIBRATION_PROFILE_OFFSET, BNO055_CALIBRATION_PROFILE_SIZE);
    memcpy(&checksum, stored + CALIBRATION_CHECKSUM_OFFSET, sizeof(checksum));
    return magic == CALIBRATION_FLASH_MAGIC &&
           checksum == calibration_checksum(profile);
}

static HAL_StatusTypeDef save_calibration_profile(const uint8_t *profile)
{
    uint8_t record[CALIBRATION_RECORD_SIZE] = {0};
    uint32_t magic = CALIBRATION_FLASH_MAGIC;
    uint32_t checksum = calibration_checksum(profile);
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0;

    memcpy(record, &magic, sizeof(magic));
    memcpy(record + CALIBRATION_PROFILE_OFFSET, profile, BNO055_CALIBRATION_PROFILE_SIZE);
    memcpy(record + CALIBRATION_CHECKSUM_OFFSET, &checksum, sizeof(checksum));

    if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = (CALIBRATION_FLASH_ADDRESS - FLASH_BASE) / FLASH_PAGE_SIZE;
    erase.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase, &error) != HAL_OK) {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }
    for (uint32_t offset = 0; offset < sizeof(record); offset += 8U) {
        uint64_t word;
        memcpy(&word, record + offset, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              CALIBRATION_FLASH_ADDRESS + offset, word) != HAL_OK) {
            HAL_FLASH_Lock();
            return HAL_ERROR;
        }
    }
    HAL_FLASH_Lock();
    return HAL_OK;
}

HAL_StatusTypeDef Calibration_Run(I2C_HandleTypeDef *bus)
{
    uint8_t status = 0;
    uint8_t profile[BNO055_CALIBRATION_PROFILE_SIZE];
    uint32_t report = HAL_GetTick();

    printf("Calibration started: hold sensor still, then move through six faces and a figure-eight.\r\n");
    while (status != 0xFFU) {
        if (BNO055_GetCalibrationStatus(bus, &status) != HAL_OK)
            return HAL_ERROR;
        /* Calibration may take minutes; refresh only after a successful read. */
        HAL_IWDG_Refresh(&hiwdg);
        if ((HAL_GetTick() - report) >= 1000U) {
            report = HAL_GetTick();
            printf("Calibration status: 0x%02X\r\n", status);
        }
        HAL_Delay(100);
    }
    if (BNO055_ReadCalibrationProfile(bus, profile) != HAL_OK)
        return HAL_ERROR;
    return save_calibration_profile(profile);
}

