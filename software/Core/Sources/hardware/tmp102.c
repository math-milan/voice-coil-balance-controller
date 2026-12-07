/*
 * tmp102.c
 *
 *  Created on: Nov 10, 2026
 *      Author: gustj
 */


/**
 * @file    tmp102.c
 * @brief   Asynchroner TMP102-Treiber. Aufbau: 1. Registerdefinitionen,
 *          2. Hardwarezugriff (IT-Transfers), 3. Temperaturumrechnung,
 *          4. Ablaufsteuerung, 5. oeffentliche API.
 */
#include "hardware/tmp102.h"
#include <stddef.h>

/* Mit 0 deaktivierbar, falls das Formatbit-Pruefen im Temperaturwort stoert. */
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

/* ========================================================================== */
/* 2. Hardwarezugriff (HAL, Interrupt-Betrieb)                                */
/* ========================================================================== */
static Tmp102_Status_t tmp102_map_i2c_error(uint32_t err)
{
    Tmp102_Status_t status;

    if ((err & HAL_I2C_ERROR_AF) != 0U)
    {
        status = TMP102_ERR_I2C_NACK;
    }
    else if ((err & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO)) != 0U)
    {
        status = TMP102_ERR_I2C_BUS;
    }
    else if ((err & HAL_I2C_ERROR_TIMEOUT) != 0U)
    {
        status = TMP102_ERR_I2C_TIMEOUT;
    }
    else
    {
        status = TMP102_ERR_I2C_OTHER;
    }
    return status;
}

/*
 * HAL_I2C_Mem_Read_IT()/Mem_Write_IT() warten bei gesetztem BUSY-Flag bis zu
 * 25 ms aktiv (I2C_TIMEOUT_BUSY_FLAG). Damit kein Aufruf blockiert, wird nur
 * gestartet, wenn Peripherie und Bus frei sind.
 */
static bool tmp102_bus_free(const Tmp102_Handle_t *dev)
{
    return (dev->hi2c->State == HAL_I2C_STATE_READY) &&
           (__HAL_I2C_GET_FLAG(dev->hi2c, I2C_FLAG_BUSY) == RESET);
}

/* Pointer schreiben, dann 2 Byte lesen (START, ADDR+W, Pointer, RESTART, ADDR+R, 2 Byte) */
static Tmp102_Status_t tmp102_start_read(Tmp102_Handle_t *dev, uint8_t reg)
{
    HAL_StatusTypeDef hal_status;

    if (!tmp102_bus_free(dev))
    {
        return TMP102_ERR_I2C_BUSY;
    }

    dev->xfer = TMP102_XFER_PENDING;
    hal_status = HAL_I2C_Mem_Read_IT(dev->hi2c, dev->addr8, (uint16_t)reg,
                                     I2C_MEMADD_SIZE_8BIT, dev->buf, 2U);
    if (hal_status != HAL_OK)
    {
        dev->xfer = TMP102_XFER_IDLE;
        return (hal_status == HAL_BUSY) ? TMP102_ERR_I2C_BUSY : TMP102_ERR_I2C_OTHER;
    }
    return TMP102_OK;
}

/* START, ADDR+W, Pointer, MSB, LSB, STOP */
static Tmp102_Status_t tmp102_start_write(Tmp102_Handle_t *dev, uint8_t reg, uint16_t value)
{
    HAL_StatusTypeDef hal_status;

    if (!tmp102_bus_free(dev))
    {
        return TMP102_ERR_I2C_BUSY;
    }

    dev->buf[0] = (uint8_t)(value >> 8U);
    dev->buf[1] = (uint8_t)(value & 0xFFU);
    dev->xfer = TMP102_XFER_PENDING;
    hal_status = HAL_I2C_Mem_Write_IT(dev->hi2c, dev->addr8, (uint16_t)reg,
                                      I2C_MEMADD_SIZE_8BIT, dev->buf, 2U);
    if (hal_status != HAL_OK)
    {
        dev->xfer = TMP102_XFER_IDLE;
        return (hal_status == HAL_BUSY) ? TMP102_ERR_I2C_BUSY : TMP102_ERR_I2C_OTHER;
    }
    return TMP102_OK;
}

static uint16_t tmp102_buf_word(const Tmp102_Handle_t *dev)
{
    return (uint16_t)(((uint16_t)dev->buf[0] << 8U) | (uint16_t)dev->buf[1]);  /* MSB zuerst */
}

/*
 * Haengender Transfer: HAL_I2C_Master_Abort_IT() greift fuer Mem-Transfers
 * nicht. Die Peripherie wird daher neu initialisiert; HAL_I2C_Init() fuehrt
 * dabei einen Software-Reset (SWRST) aus und blockiert nicht.
 */
static void tmp102_recover_bus(Tmp102_Handle_t *dev)
{
    I2C_HandleTypeDef *hi2c = dev->hi2c;

    dev->xfer = TMP102_XFER_IDLE;
    (void)HAL_I2C_DeInit(hi2c);
    (void)HAL_I2C_Init(hi2c);
}

static void tmp102_update_mirror(Tmp102_Handle_t *dev, uint16_t cfg_word)
{
    dev->cfg_word      = cfg_word;
    dev->extended_mode = ((cfg_word & CFG_EM_MASK) != 0U);
    dev->shutdown      = ((cfg_word & CFG_SD_MASK) != 0U);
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
Tmp102_Status_t Tmp102_DecodeTemperature(uint16_t raw_word, bool extended, int16_t *lsb16)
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
    /* lsb * 62,5 m°C = lsb * 125 / 2, kaufmaennisch gerundet (weg von Null) */
    int32_t t = (int32_t)lsb16 * 125;
    return (t >= 0) ? ((t + 1) / 2) : ((t - 1) / 2);
}

float Tmp102_LsbToCelsius(int16_t lsb16)
{
    return (float)lsb16 * 0.0625F;   /* exakt darstellbar */
}

/* ========================================================================== */
/* 4. Ablaufsteuerung                                                         */
/* ========================================================================== */
static Tmp102_Status_t tmp102_finish(Tmp102_Handle_t *dev, Tmp102_Status_t status)
{
    dev->op   = TMP102_OP_NONE;
    dev->step = 0U;
    dev->xfer = TMP102_XFER_IDLE;
    return status;
}

static Tmp102_Status_t tmp102_begin(Tmp102_Handle_t *dev, Tmp102_Op_t op)
{
    dev->op            = op;
    dev->step          = 0U;
    dev->op_start_tick = HAL_GetTick();
    return TMP102_OK;
}

static Tmp102_Status_t tmp102_decode_result(Tmp102_Handle_t *dev)
{
    return Tmp102_DecodeTemperature(tmp102_buf_word(dev), dev->extended_mode,
                                    &dev->result_lsb16);
}

/*
 * Wertet den abgeschlossenen Teilschritt aus und startet ggf. den naechsten.
 * Rueckgabe TMP102_BUSY: Operation laeuft weiter; sonst Endstatus.
 */
/* Ein erfolgreich gestarteter Folgetransfer haelt die Operation offen:
 * TMP102_OK des Starts bedeutet hier "laeuft noch" (TMP102_BUSY). */
static Tmp102_Status_t tmp102_continue(Tmp102_Status_t start_status)
{
    return (start_status == TMP102_OK) ? TMP102_BUSY : start_status;
}

static Tmp102_Status_t tmp102_step_done(Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = TMP102_BUSY;
    uint16_t word;

    dev->xfer = TMP102_XFER_IDLE;

    switch (dev->op)
    {
    case TMP102_OP_CONFIGURE:
        if (dev->step == 0U)
        {
            /* Plausibilitaet: der TMP102 hat kein ID-Register. R1:R0 lesen
             * immer 11, D3:D0 immer 0. Das schliesst andere Geraete nicht
             * sicher aus. */
            word = tmp102_buf_word(dev);
            if (((word & CFG_R_MASK) != CFG_R_MASK) || ((word & CFG_RSVD_MASK) != 0U))
            {
                status = TMP102_ERR_DEVICE_MISMATCH;
            }
            else
            {
                tmp102_update_mirror(dev, word);
                dev->step = 1U;
                status = tmp102_continue(tmp102_start_write(dev, TMP102_REG_CONFIG, dev->cfg_target));
            }
        }
        else if (dev->step == 1U)
        {
            dev->step = 2U;
            status = tmp102_continue(tmp102_start_read(dev, TMP102_REG_CONFIG));
        }
        else
        {
            word = tmp102_buf_word(dev);
            tmp102_update_mirror(dev, word);
            if ((word & CFG_WRITABLE_MASK) != (dev->cfg_target & CFG_WRITABLE_MASK))
            {
                status = TMP102_ERR_VERIFY;
            }
            else
            {
                dev->configured = true;
                status = TMP102_OK;
            }
        }
        break;

    case TMP102_OP_READ_TEMP:
        status = tmp102_decode_result(dev);
        break;

    case TMP102_OP_ONESHOT_START:
        status = TMP102_OK;
        break;

    case TMP102_OP_ONESHOT_POLL:
        if (dev->step == 0U)
        {
            word = tmp102_buf_word(dev);
            tmp102_update_mirror(dev, (uint16_t)(word & (uint16_t)~CFG_OS_MASK));
            if ((word & CFG_SD_MASK) == 0U)
            {
                status = TMP102_ERR_MODE;
            }
            else if ((word & CFG_OS_MASK) == 0U)
            {
                status = TMP102_NOT_READY;      /* OS = 0: Konvertierung laeuft */
            }
            else
            {
                dev->step = 1U;
                status = tmp102_continue(tmp102_start_read(dev, TMP102_REG_TEMPERATURE));
            }
        }
        else
        {
            status = tmp102_decode_result(dev);
        }
        break;

    default:
        status = TMP102_ERR_PARAM;
        break;
    }

    /* Ein gestarteter Folgetransfer meldet TMP102_OK -> Operation laeuft weiter. */
    if ((status == TMP102_OK) && (dev->xfer == TMP102_XFER_PENDING))
    {
        status = TMP102_BUSY;
    }
    return status;
}

static Tmp102_Status_t tmp102_check_start(const Tmp102_Handle_t *dev, bool need_configured)
{
    if (dev == NULL)
    {
        return TMP102_ERR_PARAM;
    }
    if (!dev->initialized || (need_configured && !dev->configured))
    {
        return TMP102_ERR_NOT_INITIALIZED;
    }
    if (dev->op != TMP102_OP_NONE)
    {
        return TMP102_ERR_I2C_BUSY;
    }
    return TMP102_OK;
}

/* ========================================================================== */
/* 5. Oeffentliche API                                                        */
/* ========================================================================== */
Tmp102_Status_t Tmp102_Init(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    if ((dev == NULL) || (hi2c == NULL) ||
        (addr7 < TMP102_ADDR_ADD0_GND) || (addr7 > TMP102_ADDR_ADD0_SCL))
    {
        return TMP102_ERR_PARAM;
    }

    dev->hi2c          = hi2c;
    dev->addr8         = (uint16_t)((uint16_t)addr7 << 1U);
    dev->timeout_ms    = TMP102_DEFAULT_TIMEOUT_MS;
    dev->extended_mode = false;
    dev->shutdown      = false;
    dev->configured    = false;
    dev->op            = TMP102_OP_NONE;
    dev->step          = 0U;
    dev->xfer          = TMP102_XFER_IDLE;
    dev->i2c_error     = 0U;
    dev->op_start_tick = 0U;
    dev->cfg_word      = 0U;
    dev->cfg_target    = 0U;
    dev->buf[0]        = 0U;
    dev->buf[1]        = 0U;
    dev->result_lsb16  = 0;
    dev->initialized   = true;
    return TMP102_OK;
}

Tmp102_Status_t Tmp102_StartConfigure(Tmp102_Handle_t *dev, const Tmp102_Config_t *cfg)
{
    Tmp102_Status_t status = tmp102_check_start(dev, false);

    if ((status == TMP102_OK) &&
        ((cfg == NULL) ||
         ((uint32_t)cfg->conv_rate > (uint32_t)TMP102_RATE_8HZ) ||
         ((uint32_t)cfg->fault_queue > (uint32_t)TMP102_FAULTS_6)))
    {
        status = TMP102_ERR_PARAM;
    }
    if (status == TMP102_OK)
    {
        dev->configured = false;
        dev->cfg_target = tmp102_build_config(cfg);
        (void)tmp102_begin(dev, TMP102_OP_CONFIGURE);
        status = tmp102_start_read(dev, TMP102_REG_CONFIG);
        if (status != TMP102_OK)
        {
            (void)tmp102_finish(dev, status);
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_StartReadTemperature(Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = tmp102_check_start(dev, true);

    if (status == TMP102_OK)
    {
        (void)tmp102_begin(dev, TMP102_OP_READ_TEMP);
        status = tmp102_start_read(dev, TMP102_REG_TEMPERATURE);
        if (status != TMP102_OK)
        {
            (void)tmp102_finish(dev, status);
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_StartOneShot(Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = tmp102_check_start(dev, true);

    if ((status == TMP102_OK) && !dev->shutdown)
    {
        status = TMP102_ERR_MODE;       /* OS wirkt laut Datenblatt nur im Shutdown */
    }
    if (status == TMP102_OK)
    {
        (void)tmp102_begin(dev, TMP102_OP_ONESHOT_START);
        status = tmp102_start_write(dev, TMP102_REG_CONFIG,
                                    (uint16_t)((dev->cfg_word & (uint16_t)~CFG_OS_MASK) |
                                               CFG_OS_MASK | CFG_SD_MASK));
        if (status != TMP102_OK)
        {
            (void)tmp102_finish(dev, status);
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_StartPollOneShot(Tmp102_Handle_t *dev)
{
    Tmp102_Status_t status = tmp102_check_start(dev, true);

    if (status == TMP102_OK)
    {
        (void)tmp102_begin(dev, TMP102_OP_ONESHOT_POLL);
        status = tmp102_start_read(dev, TMP102_REG_CONFIG);
        if (status != TMP102_OK)
        {
            (void)tmp102_finish(dev, status);
        }
    }
    return status;
}

Tmp102_Status_t Tmp102_Process(Tmp102_Handle_t *dev, int16_t *lsb16)
{
    Tmp102_Status_t status;
    Tmp102_Xfer_t xfer;
    Tmp102_Op_t op;

    if ((dev == NULL) || !dev->initialized)
    {
        return TMP102_ERR_NOT_INITIALIZED;
    }
    if (dev->op == TMP102_OP_NONE)
    {
        return TMP102_IDLE;
    }

    op = dev->op;
    xfer = dev->xfer;
    __DMB();   /* Pufferinhalt erst nach dem ISR-Flag lesen */

    if (xfer == TMP102_XFER_PENDING)
    {
        if ((uint32_t)(HAL_GetTick() - dev->op_start_tick) < dev->timeout_ms)
        {
            return TMP102_BUSY;
        }
        tmp102_recover_bus(dev);
        if (op == TMP102_OP_CONFIGURE) { dev->configured = false; }
        return tmp102_finish(dev, TMP102_ERR_I2C_TIMEOUT);
    }

    if (xfer == TMP102_XFER_ERROR)
    {
        status = tmp102_map_i2c_error(dev->i2c_error);
    }
    else if (xfer == TMP102_XFER_DONE)
    {
        status = tmp102_step_done(dev);
    }
    else
    {
        status = TMP102_ERR_I2C_OTHER;   /* Operation ohne Transfer: inkonsistent */
    }

    if (status == TMP102_BUSY)
    {
        return TMP102_BUSY;
    }

    if ((status == TMP102_OK) && (lsb16 != NULL) &&
        ((op == TMP102_OP_READ_TEMP) || (op == TMP102_OP_ONESHOT_POLL)))
    {
        *lsb16 = dev->result_lsb16;
    }
    if ((op == TMP102_OP_CONFIGURE) && (status != TMP102_OK))
    {
        dev->configured = false;
    }
    return tmp102_finish(dev, status);
}

bool Tmp102_IsBusy(const Tmp102_Handle_t *dev)
{
    return (dev != NULL) && (dev->op != TMP102_OP_NONE);
}

void Tmp102_Abort(Tmp102_Handle_t *dev)
{
    if ((dev == NULL) || !dev->initialized || (dev->op == TMP102_OP_NONE))
    {
        return;
    }
    if (dev->xfer == TMP102_XFER_PENDING)
    {
        tmp102_recover_bus(dev);
    }
    if (dev->op == TMP102_OP_CONFIGURE)
    {
        dev->configured = false;
    }
    (void)tmp102_finish(dev, TMP102_OK);
}

bool Tmp102_OnTransferComplete(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c)
{
    if ((dev == NULL) || (hi2c != dev->hi2c) || (dev->xfer != TMP102_XFER_PENDING))
    {
        return false;
    }
    __DMB();
    dev->xfer = TMP102_XFER_DONE;
    return true;
}

bool Tmp102_OnTransferError(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c)
{
    if ((dev == NULL) || (hi2c != dev->hi2c) || (dev->xfer != TMP102_XFER_PENDING))
    {
        return false;
    }
    dev->i2c_error = HAL_I2C_GetError(hi2c);
    __DMB();
    dev->xfer = TMP102_XFER_ERROR;
    return true;
}
