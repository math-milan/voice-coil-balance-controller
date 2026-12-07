#include "comm/comm_frame.h"

#include <string.h>

/* CRC-16/MODBUS (Polynom 0xA001 reflektiert, Startwert 0xFFFF), tabellenbasiert. */
static const uint16_t crc16_table[256] = {
    0x0000u, 0xC0C1u, 0xC181u, 0x0140u, 0xC301u, 0x03C0u, 0x0280u, 0xC241u,
    0xC601u, 0x06C0u, 0x0780u, 0xC741u, 0x0500u, 0xC5C1u, 0xC481u, 0x0440u,
    0xCC01u, 0x0CC0u, 0x0D80u, 0xCD41u, 0x0F00u, 0xCFC1u, 0xCE81u, 0x0E40u,
    0x0A00u, 0xCAC1u, 0xCB81u, 0x0B40u, 0xC901u, 0x09C0u, 0x0880u, 0xC841u,
    0xD801u, 0x18C0u, 0x1980u, 0xD941u, 0x1B00u, 0xDBC1u, 0xDA81u, 0x1A40u,
    0x1E00u, 0xDEC1u, 0xDF81u, 0x1F40u, 0xDD01u, 0x1DC0u, 0x1C80u, 0xDC41u,
    0x1400u, 0xD4C1u, 0xD581u, 0x1540u, 0xD701u, 0x17C0u, 0x1680u, 0xD641u,
    0xD201u, 0x12C0u, 0x1380u, 0xD341u, 0x1100u, 0xD1C1u, 0xD081u, 0x1040u,
    0xF001u, 0x30C0u, 0x3180u, 0xF141u, 0x3300u, 0xF3C1u, 0xF281u, 0x3240u,
    0x3600u, 0xF6C1u, 0xF781u, 0x3740u, 0xF501u, 0x35C0u, 0x3480u, 0xF441u,
    0x3C00u, 0xFCC1u, 0xFD81u, 0x3D40u, 0xFF01u, 0x3FC0u, 0x3E80u, 0xFE41u,
    0xFA01u, 0x3AC0u, 0x3B80u, 0xFB41u, 0x3900u, 0xF9C1u, 0xF881u, 0x3840u,
    0x2800u, 0xE8C1u, 0xE981u, 0x2940u, 0xEB01u, 0x2BC0u, 0x2A80u, 0xEA41u,
    0xEE01u, 0x2EC0u, 0x2F80u, 0xEF41u, 0x2D00u, 0xEDC1u, 0xEC81u, 0x2C40u,
    0xE401u, 0x24C0u, 0x2580u, 0xE541u, 0x2700u, 0xE7C1u, 0xE681u, 0x2640u,
    0x2200u, 0xE2C1u, 0xE381u, 0x2340u, 0xE101u, 0x21C0u, 0x2080u, 0xE041u,
    0xA001u, 0x60C0u, 0x6180u, 0xA141u, 0x6300u, 0xA3C1u, 0xA281u, 0x6240u,
    0x6600u, 0xA6C1u, 0xA781u, 0x6740u, 0xA501u, 0x65C0u, 0x6480u, 0xA441u,
    0x6C00u, 0xACC1u, 0xAD81u, 0x6D40u, 0xAF01u, 0x6FC0u, 0x6E80u, 0xAE41u,
    0xAA01u, 0x6AC0u, 0x6B80u, 0xAB41u, 0x6900u, 0xA9C1u, 0xA881u, 0x6840u,
    0x7800u, 0xB8C1u, 0xB981u, 0x7940u, 0xBB01u, 0x7BC0u, 0x7A80u, 0xBA41u,
    0xBE01u, 0x7EC0u, 0x7F80u, 0xBF41u, 0x7D00u, 0xBDC1u, 0xBC81u, 0x7C40u,
    0xB401u, 0x74C0u, 0x7580u, 0xB541u, 0x7700u, 0xB7C1u, 0xB681u, 0x7640u,
    0x7200u, 0xB2C1u, 0xB381u, 0x7340u, 0xB101u, 0x71C0u, 0x7080u, 0xB041u,
    0x5000u, 0x90C1u, 0x9181u, 0x5140u, 0x9301u, 0x53C0u, 0x5280u, 0x9241u,
    0x9601u, 0x56C0u, 0x5780u, 0x9741u, 0x5500u, 0x95C1u, 0x9481u, 0x5440u,
    0x9C01u, 0x5CC0u, 0x5D80u, 0x9D41u, 0x5F00u, 0x9FC1u, 0x9E81u, 0x5E40u,
    0x5A00u, 0x9AC1u, 0x9B81u, 0x5B40u, 0x9901u, 0x59C0u, 0x5880u, 0x9841u,
    0x8801u, 0x48C0u, 0x4980u, 0x8941u, 0x4B00u, 0x8BC1u, 0x8A81u, 0x4A40u,
    0x4E00u, 0x8EC1u, 0x8F81u, 0x4F40u, 0x8D01u, 0x4DC0u, 0x4C80u, 0x8C41u,
    0x4400u, 0x84C1u, 0x8581u, 0x4540u, 0x8701u, 0x47C0u, 0x4680u, 0x8641u,
    0x8201u, 0x42C0u, 0x4380u, 0x8341u, 0x4100u, 0x81C1u, 0x8081u, 0x4040u
};

uint16_t COMM_FRAME_CRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    while (length-- > 0U)
    {
        crc = (uint16_t)((crc >> 8) ^ crc16_table[(uint8_t)(crc ^ *data++)]);
    }
    return crc;
}

void COMM_PUT_U16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)(value >> 8);
}

void COMM_PUT_U32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
    dst[3] = (uint8_t)(value >> 24);
}

uint16_t COMM_GET_U16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

uint32_t COMM_GET_U32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

size_t COMM_FRAME_ENCODE(uint8_t type, uint16_t sequence,
                         const uint8_t *payload, uint16_t length,
                         uint8_t *out, size_t capacity)
{
    const size_t total = COMM_FRAME_OVERHEAD + (size_t)length;

    if ((out == NULL) || (length > COMM_FRAME_MAX_PAYLOAD) ||
        ((length > 0U) && (payload == NULL)) || (capacity < total))
    {
        return 0U;
    }

    out[0] = COMM_FRAME_MAGIC_0;
    out[1] = COMM_FRAME_MAGIC_1;
    out[2] = COMM_FRAME_VERSION;
    out[3] = type;
    COMM_PUT_U16(&out[4], sequence);
    COMM_PUT_U16(&out[6], length);
    out[8] = 0U;
    if (length > 0U)
    {
        (void)memcpy(&out[COMM_FRAME_HEADER_SIZE], payload, length);
    }
    COMM_PUT_U16(&out[total - COMM_FRAME_CRC_SIZE],
                 COMM_FRAME_CRC16(out, total - COMM_FRAME_CRC_SIZE));
    return total;
}

void COMM_FRAME_DECODER_INIT(comm_frame_decoder_t *decoder,
                             comm_frame_handler_t handler, void *context)
{
    if (decoder == NULL)
    {
        return;
    }
    (void)memset(decoder, 0, sizeof(*decoder));
    decoder->handler = handler;
    decoder->context = context;
}

/* Verwirft das erste Byte des Puffers und sucht im Rest nach dem naechsten
 * Rahmenanfang (Resynchronisation ohne Datenverlust bei Fehlalarm). */
static void decoder_resync(comm_frame_decoder_t *decoder)
{
    uint16_t i;

    for (i = 1U; i < decoder->length; i++)
    {
        if (decoder->buffer[i] == COMM_FRAME_MAGIC_0)
        {
            break;
        }
    }
    decoder->length = (uint16_t)(decoder->length - i);
    if (decoder->length > 0U)
    {
        (void)memmove(decoder->buffer, &decoder->buffer[i], decoder->length);
    }
}

/* Prueft den Pufferanfang. Rueckgabe true, solange weitere Bytes noetig sind
 * oder ein Rahmen ausgeliefert wurde; false nach Resync (erneut pruefen). */
static bool decoder_check(comm_frame_decoder_t *decoder)
{
    uint16_t length;
    size_t total;

    if (decoder->length == 0U)
    {
        return true;
    }
    if (decoder->buffer[0] != COMM_FRAME_MAGIC_0)
    {
        decoder_resync(decoder);
        return false;
    }
    if (decoder->length < 2U)
    {
        return true;
    }
    if (decoder->buffer[1] != COMM_FRAME_MAGIC_1)
    {
        decoder_resync(decoder);
        return false;
    }
    if (decoder->length < 3U)
    {
        return true;
    }
    if (decoder->buffer[2] != COMM_FRAME_VERSION)
    {
        decoder_resync(decoder);
        return false;
    }
    if (decoder->length < COMM_FRAME_HEADER_SIZE)
    {
        return true;
    }

    length = COMM_GET_U16(&decoder->buffer[6]);
    if (length > COMM_FRAME_MAX_PAYLOAD)
    {
        decoder_resync(decoder);
        return false;
    }
    total = COMM_FRAME_OVERHEAD + (size_t)length;
    if (decoder->length < total)
    {
        return true;
    }

    if (COMM_GET_U16(&decoder->buffer[total - COMM_FRAME_CRC_SIZE]) !=
        COMM_FRAME_CRC16(decoder->buffer, total - COMM_FRAME_CRC_SIZE))
    {
        decoder->crc_errors++;
        decoder_resync(decoder);
        return false;
    }

    if (decoder->handler != NULL)
    {
        comm_frame_t frame;

        frame.type = decoder->buffer[3];
        frame.sequence = COMM_GET_U16(&decoder->buffer[4]);
        frame.length = length;
        if (length > 0U)
        {
            (void)memcpy(frame.payload, &decoder->buffer[COMM_FRAME_HEADER_SIZE], length);
        }
        decoder->handler(&frame, decoder->context);
    }
    /* Nach einer Resynchronisation koennen hinter dem Rahmen noch Bytes
     * liegen: nach vorne schieben und erneut pruefen. */
    if (decoder->length > total)
    {
        decoder->length = (uint16_t)(decoder->length - total);
        (void)memmove(decoder->buffer, &decoder->buffer[total], decoder->length);
        return false;
    }
    decoder->length = 0U;
    return true;
}

bool COMM_FRAME_DECODER_FEED(comm_frame_decoder_t *decoder, uint8_t byte)
{
    if (decoder == NULL)
    {
        return false;
    }
    if ((decoder->length == 0U) && (byte != COMM_FRAME_MAGIC_0))
    {
        return false;
    }

    decoder->buffer[decoder->length++] = byte;
    while (!decoder_check(decoder))
    {
        /* Nach Resync den Rest erneut pruefen. */
    }
    return true;
}
