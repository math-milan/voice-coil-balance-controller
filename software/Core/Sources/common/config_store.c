/*
 * config_store.c
 *
 * Zwei-Slot-Persistenz fuer runtime_config_t, siehe config_store.h.
 */

#include "common/config_store.h"

#include <stddef.h>
#include <string.h>

uint16_t CONFIG_STORE_CRC16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    uint32_t i;
    uint8_t bit;

    for (i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                          : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static uint16_t slot_address(uint8_t slot)
{
    return (uint16_t)(CONFIG_STORE_BASE_ADDRESS + ((uint16_t)slot * CONFIG_STORE_SLOT_SIZE));
}

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Liest und prueft einen Slot. */
static config_store_status_t read_slot(config_store_t *store, uint8_t slot,
                                       runtime_config_t *cfg, uint32_t *sequence)
{
    uint8_t buf[CONFIG_STORE_SLOT_SIZE];
    uint16_t crc_stored;
    uint16_t magic;

    if (!store->io.read(store->io.context, slot_address(slot), buf, CONFIG_STORE_SLOT_SIZE))
    {
        return CONFIG_STORE_IO_ERROR;
    }

    if (buf[CONFIG_STORE_COMMIT_OFFSET] != CONFIG_STORE_COMMIT_MARK)
    {
        return CONFIG_STORE_EMPTY;
    }

    magic = (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    if (magic != CONFIG_STORE_MAGIC)
    {
        return CONFIG_STORE_INVALID;
    }

    if (buf[2] != CONFIG_STORE_FORMAT_VERSION)
    {
        return CONFIG_STORE_VERSION;
    }

    if (buf[3] != (uint8_t)RUNTIME_CONFIG_SERIALIZED_SIZE)
    {
        return CONFIG_STORE_INVALID;
    }

    crc_stored = (uint16_t)((uint16_t)buf[CONFIG_STORE_RECORD_SIZE - 2U] |
                            ((uint16_t)buf[CONFIG_STORE_RECORD_SIZE - 1U] << 8));
    if (CONFIG_STORE_CRC16(buf, CONFIG_STORE_RECORD_SIZE - 2U) != crc_stored)
    {
        return CONFIG_STORE_INVALID;
    }

    RUNTIME_CONFIG_DESERIALIZE(&buf[CONFIG_STORE_HEADER_SIZE], cfg);
    if (!RUNTIME_CONFIG_VALIDATE(cfg))
    {
        return CONFIG_STORE_INVALID;
    }

    *sequence = read_u32(&buf[4]);
    return CONFIG_STORE_OK;
}

void CONFIG_STORE_INIT(config_store_t *store, const config_store_io_t *io)
{
    if (store == NULL)
    {
        return;
    }

    if (io != NULL)
    {
        store->io = *io;
    }
    else
    {
        memset(&store->io, 0, sizeof(store->io));
    }
    store->sequence = 0U;
    store->active_slot = 0U;
    store->has_valid_slot = false;
}

/* Rangfolge der Fehler, wenn kein Slot gueltig ist. */
static config_store_status_t worse(config_store_status_t a, config_store_status_t b)
{
    static const uint8_t rank[] = {
        [CONFIG_STORE_OK] = 0U,
        [CONFIG_STORE_EMPTY] = 1U,
        [CONFIG_STORE_VERSION] = 2U,
        [CONFIG_STORE_INVALID] = 3U,
        [CONFIG_STORE_VERIFY_ERROR] = 3U,
        [CONFIG_STORE_IO_ERROR] = 4U,
        [CONFIG_STORE_PARAM_ERROR] = 5U,
    };
    return (rank[b] > rank[a]) ? b : a;
}

config_store_status_t CONFIG_STORE_LOAD(config_store_t *store, runtime_config_t *out)
{
    runtime_config_t candidate;
    uint32_t sequence = 0U;
    config_store_status_t result = CONFIG_STORE_OK;
    config_store_status_t status;
    uint8_t slot;
    bool found = false;

    if ((store == NULL) || (out == NULL) ||
        (store->io.read == NULL) || (store->io.write == NULL))
    {
        return CONFIG_STORE_PARAM_ERROR;
    }

    store->has_valid_slot = false;

    for (slot = 0U; slot < CONFIG_STORE_SLOT_COUNT; slot++)
    {
        status = read_slot(store, slot, &candidate, &sequence);
        if (status == CONFIG_STORE_OK)
        {
            /* Vergleich ueberlaufsicher (Sequenz-Arithmetik). */
            if (!found || ((int32_t)(sequence - store->sequence) > 0))
            {
                *out = candidate;
                store->sequence = sequence;
                store->active_slot = slot;
                found = true;
            }
        }
        else
        {
            result = worse(result, status);
        }
    }

    if (found)
    {
        store->has_valid_slot = true;
        return CONFIG_STORE_OK;
    }

    return (result == CONFIG_STORE_OK) ? CONFIG_STORE_EMPTY : result;
}

config_store_status_t CONFIG_STORE_SAVE(config_store_t *store, const runtime_config_t *cfg)
{
    uint8_t record[CONFIG_STORE_RECORD_SIZE];
    uint8_t verify[CONFIG_STORE_RECORD_SIZE];
    const uint8_t erased = 0xFFU;
    const uint8_t commit = CONFIG_STORE_COMMIT_MARK;
    uint32_t sequence;
    uint16_t crc;
    uint16_t address;
    uint8_t slot;

    if ((store == NULL) || (cfg == NULL) ||
        (store->io.read == NULL) || (store->io.write == NULL) ||
        !RUNTIME_CONFIG_VALIDATE(cfg))
    {
        return CONFIG_STORE_PARAM_ERROR;
    }

    slot = store->has_valid_slot ? (uint8_t)((store->active_slot + 1U) % CONFIG_STORE_SLOT_COUNT)
                                 : 0U;
    sequence = store->has_valid_slot ? (store->sequence + 1U) : 1U;
    address = slot_address(slot);

    record[0] = (uint8_t)(CONFIG_STORE_MAGIC & 0xFFU);
    record[1] = (uint8_t)(CONFIG_STORE_MAGIC >> 8);
    record[2] = (uint8_t)CONFIG_STORE_FORMAT_VERSION;
    record[3] = (uint8_t)RUNTIME_CONFIG_SERIALIZED_SIZE;
    record[4] = (uint8_t)(sequence);
    record[5] = (uint8_t)(sequence >> 8);
    record[6] = (uint8_t)(sequence >> 16);
    record[7] = (uint8_t)(sequence >> 24);
    RUNTIME_CONFIG_SERIALIZE(cfg, &record[CONFIG_STORE_HEADER_SIZE]);
    crc = CONFIG_STORE_CRC16(record, CONFIG_STORE_RECORD_SIZE - 2U);
    record[CONFIG_STORE_RECORD_SIZE - 2U] = (uint8_t)(crc & 0xFFU);
    record[CONFIG_STORE_RECORD_SIZE - 1U] = (uint8_t)(crc >> 8);

    /* 1. Zielslot ungueltig machen. */
    if (!store->io.write(store->io.context,
                         (uint16_t)(address + CONFIG_STORE_COMMIT_OFFSET), &erased, 1U))
    {
        return CONFIG_STORE_IO_ERROR;
    }

    /* 2. Datensatz schreiben und verifizieren. */
    if (!store->io.write(store->io.context, address, record, CONFIG_STORE_RECORD_SIZE))
    {
        return CONFIG_STORE_IO_ERROR;
    }
    if (!store->io.read(store->io.context, address, verify, CONFIG_STORE_RECORD_SIZE))
    {
        return CONFIG_STORE_IO_ERROR;
    }
    if (memcmp(record, verify, CONFIG_STORE_RECORD_SIZE) != 0)
    {
        return CONFIG_STORE_VERIFY_ERROR;
    }

    /* 3. Commit zuletzt. */
    if (!store->io.write(store->io.context,
                         (uint16_t)(address + CONFIG_STORE_COMMIT_OFFSET), &commit, 1U))
    {
        return CONFIG_STORE_IO_ERROR;
    }
    if (!store->io.read(store->io.context,
                        (uint16_t)(address + CONFIG_STORE_COMMIT_OFFSET), verify, 1U) ||
        (verify[0] != CONFIG_STORE_COMMIT_MARK))
    {
        return CONFIG_STORE_VERIFY_ERROR;
    }

    store->active_slot = slot;
    store->sequence = sequence;
    store->has_valid_slot = true;
    return CONFIG_STORE_OK;
}
