#ifndef CONFIG_STORE_H_
#define CONFIG_STORE_H_

/*
 * config_store.h
 *
 * Persistenz des runtime_config_t in zwei abwechselnd beschriebenen Slots.
 * Hardwareunabhaengig: der Speicherzugriff erfolgt ueber config_store_io_t
 * (auf dem Target: eeprom_24xx, im Host-Test: RAM-Simulation).
 *
 * Slot-Layout (CONFIG_STORE_SLOT_SIZE Byte, Little Endian):
 *   0  magic        u16  CONFIG_STORE_MAGIC
 *   2  version      u8   CONFIG_STORE_FORMAT_VERSION
 *   3  length       u8   Payload-Laenge
 *   4  sequence     u32  fortlaufend, groesste gueltige gewinnt
 *   8  payload      RUNTIME_CONFIG_SERIALIZED_SIZE
 *   .. crc16        u16  CRC-16/CCITT-FALSE ueber Header + Payload
 *   SLOT_SIZE-1     commit u8  CONFIG_STORE_COMMIT_MARK (zuletzt geschrieben)
 *
 * Speichern: Commit des Zielslots loeschen, Datensatz schreiben, ruecklesen
 * und vergleichen, erst dann Commit schreiben. Der andere Slot bleibt
 * unberuehrt, ein Reset waehrend des Schreibens verliert ihn daher nicht.
 */

#include <stdbool.h>
#include <stdint.h>

#include "common/runtime_config.h"

#define CONFIG_STORE_MAGIC            (0xC0F6U)
/* Version 2 (12/2026, docs/arbeitspaket-bandbreite-5x-code.md C9): die Gains
 * position/speed (Kp [1/s], Kv [mA/mdps]) wurden zu stiffness/damping
 * (Kp_i [mA/mdeg], Kd [mA/mdps]). Gleiches Layout, andere Bedeutung: ein
 * Datensatz der Version 1 wird als CONFIG_ERR_VERSION abgelehnt (Defaults,
 * Motorfreigabe gesperrt bis neu gespeichert oder akzeptiert).
 * Version 3 (12/2026): Nullpunkt der Wippe (zero_angle_mdeg) neu, die
 * Winkelgrenzen min/max_angle_mdeg sind jetzt relativ zu diesem Nullpunkt,
 * limit_stall_time_ms als u16. Datensaetze der Version 2 werden ebenso als
 * CONFIG_ERR_VERSION abgelehnt. */
#define CONFIG_STORE_FORMAT_VERSION   (3U)
#define CONFIG_STORE_SLOT_COUNT       (2U)
#define CONFIG_STORE_SLOT_SIZE        (128U)
#define CONFIG_STORE_BASE_ADDRESS     (0U)
#define CONFIG_STORE_COMMIT_MARK      (0xA5U)
#define CONFIG_STORE_HEADER_SIZE      (8U)
#define CONFIG_STORE_RECORD_SIZE      (CONFIG_STORE_HEADER_SIZE + RUNTIME_CONFIG_SERIALIZED_SIZE + 2U)
#define CONFIG_STORE_COMMIT_OFFSET    (CONFIG_STORE_SLOT_SIZE - 1U)

_Static_assert(CONFIG_STORE_RECORD_SIZE <= CONFIG_STORE_COMMIT_OFFSET,
               "runtime_config passt nicht in einen EEPROM-Slot");
_Static_assert(RUNTIME_CONFIG_SERIALIZED_SIZE <= 255U,
               "Payload-Laenge muss in ein Byte passen");

typedef enum
{
    CONFIG_STORE_OK = 0,
    CONFIG_STORE_EMPTY,          /* kein Slot mit Commit-Markierung */
    CONFIG_STORE_INVALID,        /* Slot vorhanden, aber Magic/CRC/Laenge/Wert ungueltig */
    CONFIG_STORE_VERSION,        /* unbekannte Formatversion */
    CONFIG_STORE_IO_ERROR,       /* Lesen/Schreiben fehlgeschlagen */
    CONFIG_STORE_VERIFY_ERROR,   /* Ruecklesen weicht ab */
    CONFIG_STORE_PARAM_ERROR
} config_store_status_t;

typedef struct
{
    void *context;
    bool (*read)(void *context, uint16_t address, uint8_t *data, uint16_t length);
    bool (*write)(void *context, uint16_t address, const uint8_t *data, uint16_t length);
} config_store_io_t;

typedef struct
{
    config_store_io_t io;
    uint32_t sequence;           /* Sequenz des zuletzt gueltigen Slots */
    uint8_t  active_slot;        /* Slot des zuletzt gueltigen Datensatzes */
    bool     has_valid_slot;
} config_store_t;

void CONFIG_STORE_INIT(config_store_t *store, const config_store_io_t *io);

/* Laedt den gueltigen Slot mit der hoechsten Sequenz. Der Datensatz wird
 * zusaetzlich mit RUNTIME_CONFIG_VALIDATE geprueft. */
config_store_status_t CONFIG_STORE_LOAD(config_store_t *store, runtime_config_t *out);

/* Schreibt cfg in den inaktiven Slot (siehe Ablauf oben). */
config_store_status_t CONFIG_STORE_SAVE(config_store_t *store, const runtime_config_t *cfg);

uint16_t CONFIG_STORE_CRC16(const uint8_t *data, uint32_t length);

#endif /* CONFIG_STORE_H_ */
