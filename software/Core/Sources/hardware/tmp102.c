/*
 * tmp102.c
 *
 *  Created on: Nov 10, 2026
 *      Author: gustj
 */


/**
 * @file    tmp102.c
 * @brief   TMP102-Treiber. Aufbau: 1. Registerdefinitionen, 2. Hardwarezugriff,
 *          3. Temperaturumrechnung, 4. öffentliche API.
 */
#include "hardware/tmp102.h"
#include <stddef.h>

/* Mit 0 deaktivierbar, falls das Formatbit-Prüfen im Temperaturwort stört. */
#ifndef TMP102_STRICT_FORMAT_CHECK
#define TMP102_STRICT_FORMAT_CHECK (1)
#endif

/* ========================================================================== */
/* 1. Registerdefinitionen (Datenblatt SBOS397)                               */
/* ========================================================================== */
#define TMP102_REG_TEMPERATURE   (0x00U)  /* Pointer-Wert, nur lesen */
#define TMP102_REG_CONFIG        (0x01U)  /* Pointer-Wert, lesen/schreiben */

/* Configuration Register als 16-Bit-Wert (MSB-Byte = Byte 1) */
#define CFG_OS_MASK        (0x8000U)  /* D15 One-Shot / Conversion Ready */
#define CFG_R_MASK         (0x6000U)  /* D14:D13 R1:R0, read-only, Reset 11 */
#define CFG_F_SHIFT        (11U)
#define CFG_F_MASK         (0x1800U)  /* D12:D11 F1:F0 */
#define CFG_POL_MASK       (0x0400U)  /* D10 */
#define CFG_TM_MASK        (0x0200U)  /* D9  */
#define CFG_SD_MASK        (0x0100U)  /* D8  */
#define CFG_CR_SHIFT       (6U)
#define CFG_CR_MASK        (0x00C0U)  /* D7:D6 CR1:CR0 */
#define CFG_AL_MASK        (0x0020U)  /* D5  Alert, read-only, Reset 1 */
#define CFG_EM_MASK        (0x0010U)  /* D4  Extended Mode */
#define CFG_RSVD_MASK      (0x000FU)  /* D3:D0 immer 0 */
#define CFG_WRITABLE_MASK  (CFG_F_MASK | CFG_POL_MASK | CFG_TM_MASK | \
                            CFG_SD_MASK | CFG_CR_MASK | CFG_EM_MASK)

/* Temperaturformat */
#define TEMP_12BIT_SHIFT      (4U)
#define TEMP_12BIT_SIGN       (0x0800U)
#define TEMP_12BIT_MODULUS    (0x1000)
#define TEMP_12BIT_UNUSED     (0x000FU)  /* D3:D0 = 0 */
#define TEMP_13BIT_SHIFT      (3U)
#define TEMP_13BIT_SIGN       (0x1000U)
#define TEMP_13BIT_MODULUS    (0x2000)
#define TEMP_13BIT_FMT_MASK   (0x0007U)  /* D2:D0 */
#define TEMP_13BIT_FMT_VALUE  (0x0001U)  /* D2:D1 = 0, D0 = 1 (EM-Kennung) */

#define TMP102_PROBE_TRIALS   (2U)

/* ========================================================================== */
/* 2. Hardwarezugriff (HAL)                                                   */
/* ========================================================================== */
static Tmp102_Status_t tmp102_map_hal_status(I2C_HandleTypeDef *hi2c,
                                             HAL_StatusTypeDef hal_status)
{
    Tmp102_Status_t status;
    uint32_t err;

    if (hal_status == HAL_OK)
    {
        status = TMP102_OK;
    }
    else if (hal_status == HAL_BUSY)
    {
        status = TMP102_ERR_I2C_BUSY;
    }
    else
    {
        err = HAL_I2C_GetError(hi2c);
        if ((err & HAL_I2C_ERROR_AF) != 0U)
        {
            status = TMP102_ERR_I2C_NACK;
        }
        else if ((err & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO)) != 0U)
        {
            status = TMP102_ERR_I2C_BUS;
        }
        else if ((hal_status == HAL_TIMEOUT) || ((err & HAL_I2C_ERROR_TIMEOUT) != 0U))
        {
            status = TMP102_ERR_I2C_TIMEOUT;
        }
        else
        {
            status = TMP102_ERR_I2C_OTHER;
        }
    }
    return status;
}

static Tmp102_Status_t tmp102_check_dev(const Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = TMP102_OK;

    if (dev == NULL)
    {
        status = TMP102_ERR_PARAM;
    }
    else if (!dev->initialized)
    {
        status = TMP102_ERR_NOT_INITIALIZED;
    }
    else
    {
        /* nichts */
    }
    return status;
}

/* Pointer schreiben, dann 2 Byte lesen: START, ADDR+W, Pointer, RESTART, ADDR+R, 2 Byte */
static Tmp102_Status_t tmp102_read_reg16(const Tmp102_Handle_t *dev, uint8_t reg,
                                         uint16_t *value)
{
    uint8_t buf[2] = { 0U, 0U };
    HAL_StatusTypeDef hal_status;
    Tmp102_Status_t status;

    hal_status = HAL_I2C_Mem_Read(dev->hi2c, dev->addr8, (uint16_t)reg,
                                  I2C_MEMADD_SIZE_8BIT, buf, 2U, dev->timeout_ms);
    status = tmp102_map_hal_status(dev->hi2c, hal_status);
    if (status == TMP102_OK)
    {
        *value = (uint16_t)(((uint16_t)buf[0] << 8U) | (uint16_t)buf[1]);  /* MSB zuerst */
    }
    return status;
}

/* START, ADDR+W, Pointer, MSB, LSB, STOP */
static Tmp102_Status_t tmp102_write_reg16(const Tmp102_Handle_t *dev, uint8_t reg,
                                          uint16_t value)
{
    uint8_t buf[2];
    HAL_StatusTypeDef hal_status;

    buf[0] = (uint8_t)(value >> 8U);
    buf[1] = (uint8_t)(value & 0xFFU);
    hal_status = HAL_I2C_Mem_Write(dev->hi2c, dev->addr8, (uint16_t)reg,
                                   I2C_MEMADD_SIZE_8BIT, buf, 2U, dev->timeout_ms);
    return tmp102_map_hal_status(dev->hi2c, hal_status);
}

static void tmp102_update_mirror(Tmp102_Handle_t *dev, uint16_t cfg_word)
{
    dev->extended_mode = ((cfg_word & CFG_EM_MASK) != 0U);
    dev->shutdown      = ((cfg_word & CFG_SD_MASK) != 0U);
}

static Tmp102_Status_t tmp102_read_config(Tmp102_Handle_t *dev, uint16_t *cfg_word)
{
    Tmp102_Status_t status = tmp102_read_reg16(dev, TMP102_REG_CONFIG, cfg_word);

    if (status == TMP102_OK)
    {
        tmp102_update_mirror(dev, *cfg_word);
    }
    return status;
}

static uint16_t tmp102_build_config(const Tmp102_Config_t *cfg)
{
    /* R1:R0 und AL sind read-only; es werden die Reset-Werte geschrieben. OS bleibt 0. */
    uint16_t word = (uint16_t)(CFG_R_MASK | CFG_AL_MASK);

    word |= (uint16_t)(((uint16_t)cfg->fault_queue << CFG_F_SHIFT) & CFG_F_MASK);
    word |= (uint16_t)(((uint16_t)cfg->conv_rate << CFG_CR_SHIFT) & CFG_CR_MASK);
    if (cfg->alert_polarity == TMP102_ALERT_ACTIVE_HIGH) { word |= CFG_POL_MASK; }
    if (cfg->thermostat_mode == TMP102_THERMOSTAT_INTERRUPT) { word |= CFG_TM_MASK; }
    if (cfg->shutdown)      { word |= CFG_SD_MASK; }
    if (cfg->extended_mode) { word |= CFG_EM_MASK; }
    return word;
}

/* ========================================================================== */
/* 3. Temperaturumrechnung (ohne Hardwarezugriff)                             */
/* ========================================================================== */
Tmp102_Status_t Tmp102_DecodeTemperature(uint16_t raw_word, bool extended,
                                         int16_t *lsb16)
{
    Tmp102_Status_t status = TMP102_OK;
    int32_t value = 0;

    if (lsb16 == NULL)
    {
        status = TMP102_ERR_PARAM;
    }
    else if (!extended)
    {
        /* 12 Bit: T11..T0 in D15..D4, D3..D0 = 0 */
#if (TMP102_STRICT_FORMAT_CHECK != 0)
        if ((raw_word & TEMP_12BIT_UNUSED) != 0U)
        {
            status = TMP102_ERR_DATA_INVALID;   /* z. B. D0 = 1: 13-Bit-Daten */
        }
#endif
        if (status == TMP102_OK)
        {
            value = (int32_t)(raw_word >> TEMP_12BIT_SHIFT);
            if (value >= (int32_t)TEMP_12BIT_SIGN) { value -= TEMP_12BIT_MODULUS; }
        }
    }
    else
    {
        /* 13 Bit: T12..T0 in D15..D3, D2:D1 = 0, D0 = 1 */
#if (TMP102_STRICT_FORMAT_CHECK != 0)
        if ((raw_word & TEMP_13BIT_FMT_MASK) != TEMP_13BIT_FMT_VALUE)
        {
            status = TMP102_ERR_DATA_INVALID;   /* z. B. D0 = 0: 12-Bit-Daten */
        }
#endif
        if (status == TMP102_OK)
        {
            value = (int32_t)(raw_word >> TEMP_13BIT_SHIFT);
            if (value >= (int32_t)TEMP_13BIT_SIGN) { value -= TEMP_13BIT_MODULUS; }
        }
    }

    if (status == TMP102_OK)
    {
        *lsb16 = (int16_t)value;   /* 1 LSB = 0,0625 °C */
    }
    return status;
}

int32_t Tmp102_LsbToMilliCelsius(int16_t lsb16)
{
    /* lsb * 62,5 m°C = lsb * 125 / 2, kaufmännisch gerundet (weg von Null) */
    int32_t t = (int32_t)lsb16 * 125;
    return (t >= 0) ? ((t + 1) / 2) : ((t - 1) / 2);
}

float Tmp102_LsbToCelsius(int16_t lsb16)
{
    return (float)lsb16 * 0.0625F;   /* exakt darstellbar */
}

/* ========================================================================== */
/* 4. Öffentliche API                                                         */
/* ========================================================================== */
Tmp102_Status_t Tmp102_Init(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c,
                            uint8_t addr7, const Tmp102_Config_t *cfg)
{
    Tmp102_Status_t status = TMP102_OK;
    HAL_StatusTypeDef hal_status;
    uint16_t cfg_word = 0U;

    if ((dev == NULL) || (hi2c == NULL) ||
        (addr7 < TMP102_ADDR_ADD0_GND) || (addr7 > TMP102_ADDR_ADD0_SCL))
    {
        status = TMP102_ERR_PARAM;
    }
    else
    {
        dev->hi2c          = hi2c;
        dev->addr8         = (uint16_t)((uint16_t)addr7 << 1U);
        dev->timeout_ms    = TMP102_DEFAULT_TIMEOUT_MS;
        dev->extended_mode = false;
        dev->shutdown      = false;
        dev->initialized   = false;

        /* 1. Präsenz: Adresse senden, ACK abwarten */
        hal_status = HAL_I2C_IsDeviceReady(hi2c, dev->addr8, TMP102_PROBE_TRIALS,
                                           dev->timeout_ms);
        if (hal_status == HAL_BUSY)         { status = TMP102_ERR_I2C_BUSY; }
        else if (hal_status == HAL_TIMEOUT) { status = TMP102_ERR_I2C_TIMEOUT; }
        else if (hal_status != HAL_OK)      { status = TMP102_ERR_I2C_NACK; }
        else                                { /* Gerät antwortet */ }
    }

    /* 2. Plausibilität: der TMP102 hat kein ID-Register. R1:R0 lesen immer 11,
     *    D3:D0 immer 0. Das schließt andere Geräte nicht sicher aus. */
    if (status == TMP102_OK)
    {
        status = tmp102_read_reg16(dev, TMP102_REG_CONFIG, &cfg_word);
    }
    if (status == TMP102_OK)
    {
        if (((cfg_word & CFG_R_MASK) != CFG_R_MASK) || ((cfg_word & CFG_RSVD_MASK) != 0U))
        {
            status = TMP102_ERR_DEVICE_MISMATCH;
        }
    }
    if (status == TMP102_OK)
    {
        tmp102_update_mirror(dev, cfg_word);
        dev->initialized = true;

        /* 3. Optional: Konfiguration schreiben und verifizieren */
        if (cfg != NULL)
        {
            status = Tmp102_SetConfig(dev, cfg);
            if (status != TMP102_OK)
            {
                dev->initialized = false;
            }
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_SetConfig(Tmp102_Handle_t *dev, const Tmp102_Config_t *cfg)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);
    uint16_t word = 0U;
    uint16_t readback = 0U;

    if ((status == TMP102_OK) &&
        ((cfg == NULL) ||
         ((uint32_t)cfg->conv_rate > (uint32_t)TMP102_RATE_8HZ) ||
         ((uint32_t)cfg->fault_queue > (uint32_t)TMP102_FAULTS_6)))
    {
        status = TMP102_ERR_PARAM;
    }
    if (status == TMP102_OK)
    {
        word   = tmp102_build_config(cfg);
        status = tmp102_write_reg16(dev, TMP102_REG_CONFIG, word);
    }
    if (status == TMP102_OK)
    {
        status = tmp102_read_config(dev, &readback);   /* aktualisiert auch den Spiegel */
    }
    if (status == TMP102_OK)
    {
        if ((readback & CFG_WRITABLE_MASK) != (word & CFG_WRITABLE_MASK))
        {
            status = TMP102_ERR_VERIFY;
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_ReadConfigRaw(Tmp102_Handle_t *dev, uint16_t *cfg_raw)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);

    if ((status == TMP102_OK) && (cfg_raw == NULL))
    {
        status = TMP102_ERR_PARAM;
    }
    if (status == TMP102_OK)
    {
        status = tmp102_read_config(dev, cfg_raw);
    }
    return status;
}

Tmp102_Status_t Tmp102_WriteConfigRaw(Tmp102_Handle_t *dev, uint16_t cfg_raw)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);

    if ((status == TMP102_OK) && ((cfg_raw & CFG_RSVD_MASK) != 0U))
    {
        status = TMP102_ERR_PARAM;   /* D3:D0 müssen 0 sein */
    }
    if (status == TMP102_OK)
    {
        status = tmp102_write_reg16(dev, TMP102_REG_CONFIG, cfg_raw);
    }
    if (status == TMP102_OK)
    {
        tmp102_update_mirror(dev, cfg_raw);
    }
    return status;
}

Tmp102_Status_t Tmp102_ReadTemperatureRaw(const Tmp102_Handle_t *dev, int16_t *lsb16)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);
    uint16_t word = 0U;

    if ((status == TMP102_OK) && (lsb16 == NULL))
    {
        status = TMP102_ERR_PARAM;
    }
    if (status == TMP102_OK)
    {
        status = tmp102_read_reg16(dev, TMP102_REG_TEMPERATURE, &word);
    }
    if (status == TMP102_OK)
    {
        status = Tmp102_DecodeTemperature(word, dev->extended_mode, lsb16);
    }
    return status;
}

Tmp102_Status_t Tmp102_StartOneShot(Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);
    uint16_t word = 0U;

    if (status == TMP102_OK)
    {
        status = tmp102_read_config(dev, &word);
    }
    if (status == TMP102_OK)
    {
        if ((word & CFG_SD_MASK) == 0U)
        {
            status = TMP102_ERR_MODE;       /* OS wirkt laut Datenblatt nur im Shutdown */
        }
        else if ((word & CFG_OS_MASK) == 0U)
        {
            status = TMP102_NOT_READY;      /* es läuft noch eine Konvertierung */
        }
        else
        {
            status = tmp102_write_reg16(dev, TMP102_REG_CONFIG,
                                        (uint16_t)(word | CFG_OS_MASK));
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_PollOneShot(Tmp102_Handle_t *dev, int16_t *lsb16)
{
    Tmp102_Status_t status = tmp102_check_dev(dev);
    uint16_t word = 0U;

    if ((status == TMP102_OK) && (lsb16 == NULL))
    {
        status = TMP102_ERR_PARAM;
    }
    if (status == TMP102_OK)
    {
        status = tmp102_read_config(dev, &word);
    }
    if (status == TMP102_OK)
    {
        if ((word & CFG_SD_MASK) == 0U)
        {
            status = TMP102_ERR_MODE;
        }
        else if ((word & CFG_OS_MASK) == 0U)
        {
            status = TMP102_NOT_READY;      /* OS = 0: Konvertierung läuft */
        }
        else
        {
            status = Tmp102_ReadTemperatureRaw(dev, lsb16);
        }
    }
    return status;
}
