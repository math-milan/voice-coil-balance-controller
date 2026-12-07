#ifndef EEPROM_24XX_H_
#define EEPROM_24XX_H_

/*
 * eeprom_24xx.h
 *
 * Blockierender Treiber fuer I2C-EEPROMs der Serie 24Cxx (U602: AT24C02,
 * 256 Byte, 8-Byte-Seiten, 1 Byte Speicheradresse).
 *
 * - Nutzt den vorhandenen I2C1-Handle (gemeinsam mit TMP102/OLED).
 * - Nur aus dem Vordergrund aufrufen, niemals aus einer ISR.
 * - Ist der I2C-Handle belegt (z.B. laufender TMP102-IT-Transfer), wird
 *   EEPROM_24XX_BUSY geliefert; der Aufrufer versucht es spaeter erneut.
 * - Schreibvorgaenge werden an Seitengrenzen geteilt; nach jeder Seite
 *   wird per ACK-Polling auf das Ende des Schreibzyklus gewartet.
 *
 * Adresse und Bestueckung bei der Inbetriebnahme gegen Schaltplan und
 * Datenblatt pruefen (A0..A2 auf GND -> 0x50).
 */

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#define EEPROM_24XX_DEFAULT_ADDR7      (0x50U)
#define EEPROM_24XX_AT24C02_SIZE       (256U)
#define EEPROM_24XX_AT24C02_PAGE_SIZE  (8U)
#define EEPROM_24XX_IO_TIMEOUT_MS      (10U)
#define EEPROM_24XX_WRITE_CYCLE_MS     (10U)   /* tWR max. 5 ms laut Datenblatt, mit Reserve */

typedef enum
{
    EEPROM_24XX_OK = 0,
    EEPROM_24XX_ERR_PARAM,
    EEPROM_24XX_BUSY,           /* I2C-Handle durch anderen Nutzer belegt */
    EEPROM_24XX_ERR_I2C,
    EEPROM_24XX_ERR_TIMEOUT     /* Schreibzyklus nicht rechtzeitig beendet */
} eeprom_24xx_status_t;

typedef struct
{
    I2C_HandleTypeDef *hi2c;
    uint16_t addr8;
    uint16_t size;
    uint8_t  page_size;
    eeprom_24xx_status_t last_status;
} eeprom_24xx_t;

eeprom_24xx_status_t EEPROM_24XX_INIT(eeprom_24xx_t *dev, I2C_HandleTypeDef *hi2c,
                                      uint8_t addr7, uint16_t size, uint8_t page_size);

eeprom_24xx_status_t EEPROM_24XX_READ(eeprom_24xx_t *dev, uint16_t address,
                                      uint8_t *data, uint16_t length);

eeprom_24xx_status_t EEPROM_24XX_WRITE(eeprom_24xx_t *dev, uint16_t address,
                                       const uint8_t *data, uint16_t length);

/* Adapter fuer config_store_io_t (context = eeprom_24xx_t *). */
bool EEPROM_24XX_IO_READ(void *context, uint16_t address, uint8_t *data, uint16_t length);
bool EEPROM_24XX_IO_WRITE(void *context, uint16_t address, const uint8_t *data, uint16_t length);

#endif /* EEPROM_24XX_H_ */
