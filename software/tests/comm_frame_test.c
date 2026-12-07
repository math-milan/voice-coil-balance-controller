/* Host-Tests fuer comm_frame: Kodieren/Dekodieren, CRC-Referenzwert,
 * Resynchronisation nach Stoerbytes, CRC-Fehler, Klartext neben Rahmen. */

#include <stdio.h>
#include <string.h>

#include "comm/comm_frame.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

typedef struct
{
    comm_frame_t frames[8];
    int count;
} sink_t;

static void on_frame(const comm_frame_t *frame, void *context)
{
    sink_t *sink = context;
    if (sink->count < 8)
    {
        sink->frames[sink->count++] = *frame;
    }
}

static int feed(comm_frame_decoder_t *d, const uint8_t *data, size_t length)
{
    int raw = 0;
    size_t i;
    for (i = 0; i < length; i++)
    {
        if (!COMM_FRAME_DECODER_FEED(d, data[i]))
        {
            raw++;
        }
    }
    return raw;
}

static void test_crc_reference(void)
{
    /* CRC-16/MODBUS Pruefwert fuer "123456789". */
    CHECK(COMM_FRAME_CRC16((const uint8_t *)"123456789", 9) == 0x4B37);
}

static void test_roundtrip(void)
{
    uint8_t wire[COMM_FRAME_MAX_SIZE];
    uint8_t payload[COMM_FRAME_MAX_PAYLOAD];
    comm_frame_decoder_t d;
    sink_t sink = { .count = 0 };
    size_t n;
    size_t i;

    for (i = 0; i < sizeof(payload); i++)
    {
        payload[i] = (uint8_t)(i * 7U);
    }
    payload[3] = COMM_FRAME_MAGIC_0;   /* Magic in der Nutzlast stoert nicht */
    payload[4] = COMM_FRAME_MAGIC_1;

    n = COMM_FRAME_ENCODE(COMM_MSG_CONFIG_REQUEST, 0x1234, payload, sizeof(payload), wire, sizeof(wire));
    CHECK(n == COMM_FRAME_MAX_SIZE);
    CHECK(wire[0] == 0xA5 && wire[1] == 0x5A && wire[2] == COMM_FRAME_VERSION);

    COMM_FRAME_DECODER_INIT(&d, on_frame, &sink);
    CHECK(feed(&d, wire, n) == 0);
    CHECK(sink.count == 1);
    CHECK(sink.frames[0].type == COMM_MSG_CONFIG_REQUEST);
    CHECK(sink.frames[0].sequence == 0x1234);
    CHECK(sink.frames[0].length == sizeof(payload));
    CHECK(memcmp(sink.frames[0].payload, payload, sizeof(payload)) == 0);

    CHECK(COMM_FRAME_ENCODE(1, 0, payload, COMM_FRAME_MAX_PAYLOAD + 1U, wire, sizeof(wire)) == 0);
    CHECK(COMM_FRAME_ENCODE(1, 0, payload, 10, wire, 15) == 0);
}

static void test_noise_and_text(void)
{
    uint8_t stream[256];
    uint8_t wire[64];
    comm_frame_decoder_t d;
    sink_t sink = { .count = 0 };
    size_t len = 0;
    size_t n;
    int raw;

    /* Klartextzeile, Stoerbytes (inkl. falschem Magic), Rahmen, Klartext. */
    memcpy(&stream[len], "HELP\r\n", 6); len += 6;
    stream[len++] = 0xA5; stream[len++] = 0x00;
    stream[len++] = 0xA5; stream[len++] = 0xA5;
    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 7, (const uint8_t *)"STEP 100", 8, wire, sizeof(wire));
    memcpy(&stream[len], wire, n); len += n;
    memcpy(&stream[len], "X\n", 2); len += 2;

    COMM_FRAME_DECODER_INIT(&d, on_frame, &sink);
    raw = feed(&d, stream, len);
    CHECK(sink.count == 1);
    CHECK(sink.frames[0].type == COMM_MSG_COMMAND);
    CHECK(sink.frames[0].length == 8);
    CHECK(memcmp(sink.frames[0].payload, "STEP 100", 8) == 0);
    CHECK(raw >= 8);    /* "HELP\r\n" + "X\n" gehen an den Klartextpfad */
}

static void test_crc_error_resync(void)
{
    uint8_t stream[128];
    uint8_t wire[64];
    comm_frame_decoder_t d;
    sink_t sink = { .count = 0 };
    size_t len = 0;
    size_t n;

    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 1, (const uint8_t *)"AAAA", 4, wire, sizeof(wire));
    memcpy(&stream[len], wire, n);
    stream[len + 10] ^= 0xFF;          /* Nutzlast verfaelscht */
    len += n;
    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 2, (const uint8_t *)"BB", 2, wire, sizeof(wire));
    memcpy(&stream[len], wire, n); len += n;

    COMM_FRAME_DECODER_INIT(&d, on_frame, &sink);
    (void)feed(&d, stream, len);
    CHECK(d.crc_errors == 1);
    CHECK(sink.count == 1);
    CHECK(sink.frames[0].sequence == 2);
}

static void test_truncated_then_valid(void)
{
    /* Abgebrochener Rahmen (z.B. verlorene CAN-Bytes), direkt danach ein
     * gueltiger: nach CRC-Fehler und Resync muss der zweite ankommen. */
    uint8_t stream[128];
    uint8_t wire[64];
    comm_frame_decoder_t d;
    sink_t sink = { .count = 0 };
    size_t len = 0;
    size_t n;

    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 1, (const uint8_t *)"0123456789", 10, wire, sizeof(wire));
    memcpy(&stream[len], wire, 12); len += 12;   /* nur Kopf + 3 Byte */
    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 2, (const uint8_t *)"OK", 2, wire, sizeof(wire));
    memcpy(&stream[len], wire, n); len += n;
    /* Fuellbytes zwischen den Rahmen gehen an den Klartextpfad. */
    memset(&stream[len], 0, 16); len += 16;
    n = COMM_FRAME_ENCODE(COMM_MSG_COMMAND, 3, (const uint8_t *)"GO", 2, wire, sizeof(wire));
    memcpy(&stream[len], wire, n); len += n;

    COMM_FRAME_DECODER_INIT(&d, on_frame, &sink);
    (void)feed(&d, stream, len);
    CHECK(sink.count == 2);
    CHECK(sink.count >= 1 && sink.frames[0].sequence == 2);
    CHECK(sink.count >= 2 && sink.frames[1].sequence == 3);
}

int main(void)
{
    test_crc_reference();
    test_roundtrip();
    test_noise_and_text();
    test_crc_error_resync();
    test_truncated_then_valid();

    if (failures != 0)
    {
        printf("%d failure(s)\n", failures);
        return 1;
    }
    printf("comm_frame_test: all tests passed\n");
    return 0;
}
