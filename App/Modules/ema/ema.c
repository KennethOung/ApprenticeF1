
#include "ema.h"
#include <math.h>
#include <stddef.h>

bool Ema_Init(Ema_t* ema, float alpha) {
    // isfinite catches NaN, which slips past < and > checks
    if (ema == NULL || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return false;
    }
    ema->alpha = alpha;
    Ema_Reset(ema);
    return true;
}

void Ema_Reset(Ema_t* ema) {
    if (ema != NULL) {
        ema->output = 0.0f;
        ema->primed = false;
    }
}

float Ema_Update(Ema_t* ema, float input) {
    if (ema == NULL) {
        return 0.0f;
    }
    if (!isfinite(input)) {
        return ema->output;            // ignore a bad sample
    }
    if (!ema->primed) {
        ema->output = input;           // start at the first reading, not at 0
        ema->primed = true;
    } else {
        ema->output += ema->alpha * (input - ema->output);  // step towards input
    }
    return ema->output;
}