#include "sensors/menu_encoder.h"

void MENU_ENCODER_INIT(menu_encoder_t *inst)
{
    inst->steps      = 0;
    inst->direction  = 0;
    inst->last_count = 0;
    inst->started    = false;
    inst->valid      = false;
    inst->index_seen = false;
    inst->index_count = 0U;
}

void MENU_ENCODER_UPDATE(menu_encoder_t *inst, int32_t raw_count)
{
    int16_t delta;

    /* 16-Bit-Differenz: der signed-Cast korrigiert den Zaehlerueberlauf an
     * 0xFFFF/0x0000 automatisch. */
    delta = (int16_t)((uint16_t)raw_count - (uint16_t)inst->last_count);
    inst->last_count = raw_count;

    if (!inst->started)
    {
        /* Erster Aufruf: Zaehlerstand ist nur die Referenz. */
        inst->started = true;
        inst->valid   = true;
        return;
    }

    inst->steps += (int32_t)delta;

    if (delta != 0)
    {
        inst->direction = (delta > 0) ? 1 : -1;
    }

    inst->valid = true;
}

void MENU_ENCODER_INDEX(menu_encoder_t *inst)
{
    /* Z-Flanke markiert die Referenzlage: Schritte ab hier neu zaehlen. */
    inst->steps      = 0;
    inst->index_seen = true;
    inst->index_count++;
}

int32_t MENU_ENCODER_GET_STEPS(const menu_encoder_t *inst)
{
    return inst->steps;
}

int8_t MENU_ENCODER_GET_DIRECTION(const menu_encoder_t *inst)
{
    return inst->direction;
}

void MENU_ENCODER_SET_ZERO(menu_encoder_t *inst)
{
    inst->steps = 0;
}
