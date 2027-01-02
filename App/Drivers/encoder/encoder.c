#include "encoder.h"
#include <math.h>
#include <stddef.h>

#define DEG_PER_COUNT (360.0f / ENCODER_COUNTS_PER_REV)

void Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim) {
    if (enc == NULL || htim == NULL) {
        return;
    }
    QEI_Init(htim);                           // start the hardware counter
    enc->htim           = htim;
    enc->last_count     = QEI_GetCount(htim); // starting reference
    enc->position_count = 0;
    enc->omega_deg_s    = 0.0f;
}

bool Encoder_Update(Encoder_t* enc, float dt_s) {
    if (enc == NULL || enc->htim == NULL || !isfinite(dt_s) || dt_s <= 0.0f) {
        return false;                         // reject bad input
    }
    uint16_t now = QEI_GetCount(enc->htim);

    // 16-bit subtract, read as signed: this handles the 65535 <-> 0 wraparound
    int16_t delta = (int16_t)(uint16_t)(now - enc->last_count);

    enc->last_count      = now;
    enc->position_count += delta;                                 // total over many turns
    enc->omega_deg_s     = ((float)delta * DEG_PER_COUNT) / dt_s; // deg per second
    return true;
}

float Encoder_GetAngleDeg(const Encoder_t* enc) {
    return (enc != NULL) ? (float)enc->position_count * DEG_PER_COUNT : 0.0f;
}

float Encoder_GetVelocityDegS(const Encoder_t* enc) {
    return (enc != NULL) ? enc->omega_deg_s : 0.0f;
}
