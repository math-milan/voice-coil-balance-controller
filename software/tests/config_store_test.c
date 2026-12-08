/* Host-Tests fuer runtime_config und config_store (zwei Slots, CRC,
 * Version, Stromausfall an jedem Schreibschritt). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "common/config_store.h"
#include "common/runtime_config.h"

#define EEPROM_SIZE 256U

typedef struct
{
    uint8_t mem[EEPROM_SIZE];
    int writes_left;        /* <0: unbegrenzt; 0: weitere Schreibzugriffe "Stromausfall" */
    unsigned write_calls;
    unsigned read_calls;
    int fail_reads;
} sim_eeprom_t;

static int failures;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

static bool sim_read(void *ctx, uint16_t addr, uint8_t *data, uint16_t len)
{
    sim_eeprom_t *e = ctx;
    e->read_calls++;
    if (e->fail_reads || (addr + len > EEPROM_SIZE)) return false;
    memcpy(data, &e->mem[addr], len);
    return true;
}

/* Schreibt byteweise; bei Stromausfall bleibt ein Teil geschrieben. */
static bool sim_write(void *ctx, uint16_t addr, const uint8_t *data, uint16_t len)
{
    sim_eeprom_t *e = ctx;
    uint16_t i;
    e->write_calls++;
    if (addr + len > EEPROM_SIZE) return false;
    for (i = 0; i < len; i++)
    {
        if (e->writes_left == 0) return false;
        if (e->writes_left > 0) e->writes_left--;
        e->mem[addr + i] = data[i];
    }
    return true;
}

static void sim_init(sim_eeprom_t *e)
{
    memset(e, 0, sizeof(*e));
    memset(e->mem, 0xFF, sizeof(e->mem));
    e->writes_left = -1;
}

static void store_init(config_store_t *s, sim_eeprom_t *e)
{
    config_store_io_t io = { e, sim_read, sim_write };
    CONFIG_STORE_INIT(s, &io);
}

static void test_defaults_valid(void)
{
    runtime_config_t cfg, back;
    uint8_t buf[RUNTIME_CONFIG_SERIALIZED_SIZE];
    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    CHECK(RUNTIME_CONFIG_VALIDATE(&cfg));
    RUNTIME_CONFIG_SERIALIZE(&cfg, buf);
    memset(&back, 0, sizeof(back));
    RUNTIME_CONFIG_DESERIALIZE(buf, &back);
    CHECK(memcmp(&cfg, &back, sizeof(cfg)) == 0);
}

static void test_validation_rejects(void)
{
    runtime_config_t cfg;
    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.limits.min_vbus_mV = 30000; cfg.limits.max_vbus_mV = 20000;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.limits.min_angle_mdeg = cfg.limits.max_angle_mdeg;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.current_gains.kp_q16 = -1;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.calibration[CAL_TYPE_VBUS].slope_q12 = 0;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.limits.angle_source = 3;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));
}

/* Nullpunkt und relative Winkelgrenzen (Format 3). */
static void test_zero_angle(void)
{
    sim_eeprom_t e; config_store_t s; runtime_config_t cfg, out;

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    CHECK(cfg.limits.min_angle_mdeg < 0);
    CHECK(cfg.limits.max_angle_mdeg > 0);

    /* Nullpunkt muss im Band liegen: min < 0 < max. */
    cfg.limits.min_angle_mdeg = 1000;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));
    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.limits.max_angle_mdeg = 0;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));

    /* Absolutes Band darf den Winkelbereich nicht verlassen. */
    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.zero_angle_mdeg = RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));
    cfg.zero_angle_mdeg = -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG - 1;
    CHECK(!RUNTIME_CONFIG_VALIDATE(&cfg));
    cfg.zero_angle_mdeg = -12345;
    CHECK(RUNTIME_CONFIG_VALIDATE(&cfg));
    CHECK(RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(50000, &cfg.limits));
    CHECK(!RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(50000, NULL));

    /* Roundtrip ueber den Store; Stall-Zeit als u16. */
    cfg.zero_angle_mdeg = 47250;
    cfg.limits.limit_stall_time_ms = RUNTIME_CONFIG_MAX_STALL_TIME_MS;
    sim_init(&e); store_init(&s, &e);
    CHECK(CONFIG_STORE_SAVE(&s, &cfg) == CONFIG_STORE_OK);
    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_OK);
    CHECK(out.zero_angle_mdeg == 47250);
    CHECK(out.limits.limit_stall_time_ms == RUNTIME_CONFIG_MAX_STALL_TIME_MS);
    CHECK(out.limits.min_angle_mdeg == cfg.limits.min_angle_mdeg);
    CHECK(out.limits.max_angle_mdeg == cfg.limits.max_angle_mdeg);

    /* Datensatz der alten Formatversion 2 wird abgelehnt. */
    e.mem[2] = 2U;
    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_VERSION);
}

static void test_empty_and_roundtrip(void)
{
    sim_eeprom_t e; config_store_t s; runtime_config_t cfg, out;
    sim_init(&e); store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_EMPTY);

    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    cfg.current_gains.kp_q16 = 12345;
    CHECK(CONFIG_STORE_SAVE(&s, &cfg) == CONFIG_STORE_OK);

    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_OK);
    CHECK(out.current_gains.kp_q16 == 12345);

    cfg.current_gains.kp_q16 = 222;
    CHECK(CONFIG_STORE_SAVE(&s, &cfg) == CONFIG_STORE_OK);
    CHECK(s.active_slot == 1U);
    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_OK);
    CHECK(out.current_gains.kp_q16 == 222);
    CHECK(s.sequence == 2U);
}

static void test_crc_and_version(void)
{
    sim_eeprom_t e; config_store_t s; runtime_config_t cfg, out;
    sim_init(&e); store_init(&s, &e);
    RUNTIME_CONFIG_GET_DEFAULTS(&cfg);
    CHECK(CONFIG_STORE_SAVE(&s, &cfg) == CONFIG_STORE_OK);

    e.mem[CONFIG_STORE_HEADER_SIZE + 3] ^= 0x01U;   /* Payload kippen */
    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_INVALID);

    sim_init(&e); store_init(&s, &e);
    CHECK(CONFIG_STORE_SAVE(&s, &cfg) == CONFIG_STORE_OK);
    e.mem[2] = CONFIG_STORE_FORMAT_VERSION + 1U;
    store_init(&s, &e);
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_VERSION);

    sim_init(&e); store_init(&s, &e);
    e.fail_reads = 1;
    CHECK(CONFIG_STORE_LOAD(&s, &out) == CONFIG_STORE_IO_ERROR);
}

/* Stromausfall nach jedem einzelnen Byte: alter Datensatz muss erhalten
 * bleiben, oder (nach Commit) der neue gelten. Nie ein ungueltiger Mix. */
static void test_power_loss(void)
{
    sim_eeprom_t ref; config_store_t s; runtime_config_t a, b, out;
    unsigned total_bytes = 0;
    int cut;

    RUNTIME_CONFIG_GET_DEFAULTS(&a);
    b = a;
    b.damping_gains.kp_q16 = 999;

    sim_init(&ref); store_init(&s, &ref);
    CHECK(CONFIG_STORE_SAVE(&s, &a) == CONFIG_STORE_OK);

    /* Gesamtzahl geschriebener Bytes eines Save bestimmen. */
    {
        sim_eeprom_t e = ref; config_store_t t; unsigned before;
        e.writes_left = 1000000;
        before = 1000000;
        store_init(&t, &e); CHECK(CONFIG_STORE_LOAD(&t, &out) == CONFIG_STORE_OK);
        CHECK(CONFIG_STORE_SAVE(&t, &b) == CONFIG_STORE_OK);
        total_bytes = before - (unsigned)e.writes_left;
    }

    for (cut = 0; cut <= (int)total_bytes; cut++)
    {
        sim_eeprom_t e = ref; config_store_t t;
        config_store_status_t st;
        e.writes_left = cut;
        store_init(&t, &e);
        CHECK(CONFIG_STORE_LOAD(&t, &out) == CONFIG_STORE_OK);
        st = CONFIG_STORE_SAVE(&t, &b);
        CHECK((cut == (int)total_bytes) ? (st == CONFIG_STORE_OK) : (st != CONFIG_STORE_OK));

        e.writes_left = -1;
        store_init(&t, &e);
        CHECK(CONFIG_STORE_LOAD(&t, &out) == CONFIG_STORE_OK);
        if (cut == (int)total_bytes)
            CHECK(out.damping_gains.kp_q16 == 999);
        else
            CHECK(out.damping_gains.kp_q16 == a.damping_gains.kp_q16);
    }
}

int main(void)
{
    test_defaults_valid();
    test_validation_rejects();
    test_zero_angle();
    test_empty_and_roundtrip();
    test_crc_and_version();
    test_power_loss();

    if (failures != 0)
    {
        printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    printf("config_store_test: OK\n");
    return EXIT_SUCCESS;
}
