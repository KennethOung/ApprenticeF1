#include "ema.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

// true if two floats are close enough
static bool near(float a, float b) { return fabsf(a - b) < 0.001f; }

int main(void) {
    Ema_t f;

    // invalid alpha must be rejected
    assert(!Ema_Init(&f, 0.0f));
    assert(!Ema_Init(&f, 1.5f));
    assert(!Ema_Init(&f, NAN));
    assert(Ema_Init(&f, 0.5f));

    // step response: halfway each time
    assert(near(Ema_Update(&f, 0.0f), 0.0f));
    assert(near(Ema_Update(&f, 100.0f), 50.0f));
    assert(near(Ema_Update(&f, 100.0f), 75.0f));

    // convergence
    for (int i = 0; i < 30; ++i) {
        (void)Ema_Update(&f, 100.0f);
    }
    assert(near(f.output, 100.0f));

    // NaN sample is ignored
    assert(near(Ema_Update(&f, NAN), 100.0f));

    // reset forgets the past
    Ema_Reset(&f);
    assert(near(Ema_Update(&f, 20.0f), 20.0f));

    puts("test_ema passed");
    return 0;
}