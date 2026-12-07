/*
 * eeprom_24xx.c
 *
 * Blockierender 24Cxx-Treiber auf dem gemeinsamen I2C1-Handle.
 */

#include "hardware/eeprom_24xx.h"

#include "hardware/gpio_pins.h"

#include <stddef.h>

static void bit_delay(void)
{
    /* ~5 us bei 72 MHz: ausreichend fuer 100 kHz Standard-Mode. */
    for (volatile uint32_t i = 0U; i < 60U; i++) {}
}

/*
 * Bus-Recovery nach Fehler/Timeout (STM32F1-Errata: BUSY-Flag haengt,
 * Slave haelt SDA low). Peripherie abschalten, SCL 9x takten, STOP
 * erzeugen, Peripherie mit gleicher Konfiguration neu starten.
 */
static void bus_recover(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};

    (void)HAL_I2C_DeInit(hi2c);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_I2C1_SCL | GPIO_PIN_I2C1_SDA;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIO_PIN_I2C1_SCL_PORT, GPIO_PIN_I2C1_SCL | GPIO_PIN_I2C1_SDA, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIO_PIN_I2C1_SCL_PORT, &gpio);
    bit_delay();

    for (uint32_t i = 0U; (i < 9U) &&
         (HAL_GPIO_ReadPin(GPIO_PIN_I2C1_SDA_PORT, GPIO_PIN_I2C1_SDA) == GPIO_PIN_RESET); i++)
    {
        HAL_GPIO_WritePin(GPIO_PIN_I2C1_SCL_PORT, GPIO_PIN_I2C1_SCL, GPIO_PIN_RESET);
        bit_delay();
        HAL_GPIO_WritePin(GPIO_PIN_I2C1_SCL_PORT, GPIO_PIN_I2C1_SCL, GPIO_PIN_SET);
        bit_delay();
    }

    /* STOP: SDA low -> high bei SCL high. */
    HAL_GPIO_WritePin(GPIO_PIN_I2C1_SDA_PORT, GPIO_PIN_I2C1_SDA, GPIO_PIN_RESET);
    bit_delay();
    HAL_GPIO_WritePin(GPIO_PIN_I2C1_SCL_PORT, GPIO_PIN_I2C1_SCL, GPIO_PIN_SET);
    bit_delay();
    HAL_GPIO_WritePin(GPIO_PIN_I2C1_SDA_PORT, GPIO_PIN_I2C1_SDA, GPIO_PIN_SET);
    bit_delay();

    /* Software-Reset der Peripherie loest ein haengendes BUSY-Flag. */
    __HAL_RCC_I2C1_CLK_ENABLE();
    hi2c->Instance->CR1 |= I2C_CR1_SWRST;
    hi2c->Instance->CR1 &= ~I2C_CR1_SWRST;

    /* HAL_I2C_Init -> MspInit setzt Pins wieder auf AF_OD und IRQs. */
    (void)HAL_I2C_Init(hi2c);
}

static eeprom_24xx_status_t finish(eeprom_24xx_t *dev, eeprom_24xx_status_t status)
{
    if ((status == EEPROM_24XX_ERR_I2C) || (status == EEPROM_24XX_ERR_TIMEOUT) ||
        ((dev->hi2c->Instance->SR2 & I2C_SR2_BUSY) != 0U))
    {
        bus_recover(dev->hi2c);
    }
    dev->last_status = status;
    return status;
}

/* Speicheradressen > 255 werden bei 24C04..24C16 ueber die Bausteinadresse
 * (Block-Bits) angesprochen. */
static uint16_t device_address(const eeprom_24xx_t *dev, uint16_t address)
{
    return (uint16_t)(dev->addr8 | (uint16_t)(((address >> 8) & 0x07U) << 1));
}

static bool bus_ready(const eeprom_24xx_t *dev)
{
    return HAL_I2C_GetState(dev->hi2c) == HAL_I2C_STATE_READY;
}

static eeprom_24xx_status_t map_hal(HAL_StatusTypeDef status)
{
    switch (status)
    {
        case HAL_OK:      return EEPROM_24XX_OK;
        case HAL_BUSY:    return EEPROM_24XX_BUSY;
        case HAL_TIMEOUT: return EEPROM_24XX_ERR_TIMEOUT;
        default:          return EEPROM_24XX_ERR_I2C;
    }
}

/* HAL-Timeout gilt fuer den gesamten Transfer (~0,1 ms/Byte bei 100 kHz):
 * Grundtimeout + 1 ms pro Byte. */
static uint32_t transfer_timeout(uint16_t length)
{
    return EEPROM_24XX_IO_TIMEOUT_MS + (uint32_t)length;
}

static eeprom_24xx_status_t check_args(const eeprom_24xx_t *dev, uint16_t address,
                                       const void *data, uint16_t length)
{
    if ((dev == NULL) || (dev->hi2c == NULL) || (data == NULL) || (length == 0U) ||
        ((uint32_t)address + length > dev->size))
    {
        return EEPROM_24XX_ERR_PARAM;
    }
    return bus_ready(dev) ? EEPROM_24XX_OK : EEPROM_24XX_BUSY;
}

eeprom_24xx_status_t EEPROM_24XX_INIT(eeprom_24xx_t *dev, I2C_HandleTypeDef *hi2c,
                                      uint8_t addr7, uint16_t size, uint8_t page_size)
{
    if ((dev == NULL) || (hi2c == NULL) || (addr7 > 0x7FU) ||
        (size == 0U) || (size > 2048U) || (page_size == 0U))
    {
        return EEPROM_24XX_ERR_PARAM;
    }

    dev->hi2c = hi2c;
    dev->addr8 = (uint16_t)((uint16_t)addr7 << 1);
    dev->size = size;
    dev->page_size = page_size;
    dev->last_status = EEPROM_24XX_OK;
    return EEPROM_24XX_OK;
}

eeprom_24xx_status_t EEPROM_24XX_READ(eeprom_24xx_t *dev, uint16_t address,
                                      uint8_t *data, uint16_t length)
{
    eeprom_24xx_status_t status = check_args(dev, address, data, length);

    while ((status == EEPROM_24XX_OK) && (length > 0U))
    {
        /* Nicht ueber eine 256-Byte-Blockgrenze lesen (Block-Bits). */
        uint16_t chunk = (uint16_t)(256U - (address & 0xFFU));
        if (chunk > length)
        {
            chunk = length;
        }

        status = map_hal(HAL_I2C_Mem_Read(dev->hi2c, device_address(dev, address),
                                          (uint16_t)(address & 0xFFU), I2C_MEMADD_SIZE_8BIT,
                                          data, chunk, transfer_timeout(chunk)));
        address = (uint16_t)(address + chunk);
        data += chunk;
        length = (uint16_t)(length - chunk);
    }

    if ((dev == NULL) || (dev->hi2c == NULL) || (status == EEPROM_24XX_ERR_PARAM) ||
        (status == EEPROM_24XX_BUSY))
    {
        if (dev != NULL)
        {
            dev->last_status = status;
        }
        return status;
    }
    return finish(dev, status);
}

static eeprom_24xx_status_t wait_write_cycle(eeprom_24xx_t *dev, uint16_t address)
{
    const uint32_t start = HAL_GetTick();

    /* ACK-Polling: der Baustein bestaetigt seine Adresse erst nach tWR. */
    while ((HAL_GetTick() - start) <= EEPROM_24XX_WRITE_CYCLE_MS)
    {
        if (HAL_I2C_IsDeviceReady(dev->hi2c, device_address(dev, address), 1U,
                                  EEPROM_24XX_IO_TIMEOUT_MS) == HAL_OK)
        {
            return EEPROM_24XX_OK;
        }
    }

    return EEPROM_24XX_ERR_TIMEOUT;
}

eeprom_24xx_status_t EEPROM_24XX_WRITE(eeprom_24xx_t *dev, uint16_t address,
                                       const uint8_t *data, uint16_t length)
{
    eeprom_24xx_status_t status = check_args(dev, address, data, length);

    while ((status == EEPROM_24XX_OK) && (length > 0U))
    {
        uint16_t chunk = (uint16_t)(dev->page_size - (address % dev->page_size));
        if (chunk > length)
        {
            chunk = length;
        }

        status = map_hal(HAL_I2C_Mem_Write(dev->hi2c, device_address(dev, address),
                                           (uint16_t)(address & 0xFFU), I2C_MEMADD_SIZE_8BIT,
                                           (uint8_t *)data, chunk, transfer_timeout(chunk)));
        if (status == EEPROM_24XX_OK)
        {
            status = wait_write_cycle(dev, address);
        }

        address = (uint16_t)(address + chunk);
        data += chunk;
        length = (uint16_t)(length - chunk);
    }

    if ((dev == NULL) || (dev->hi2c == NULL) || (status == EEPROM_24XX_ERR_PARAM) ||
        (status == EEPROM_24XX_BUSY))
    {
        if (dev != NULL)
        {
            dev->last_status = status;
        }
        return status;
    }
    return finish(dev, status);
}

bool EEPROM_24XX_IO_READ(void *context, uint16_t address, uint8_t *data, uint16_t length)
{
    return EEPROM_24XX_READ((eeprom_24xx_t *)context, address, data, length) == EEPROM_24XX_OK;
}

bool EEPROM_24XX_IO_WRITE(void *context, uint16_t address, const uint8_t *data, uint16_t length)
{
    return EEPROM_24XX_WRITE((eeprom_24xx_t *)context, address, data, length) == EEPROM_24XX_OK;
}
