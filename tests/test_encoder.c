#include "encoder.h"
#include "mock_qei_sync.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

// true if two floats are close enough
static bool near(float a, float b) { return fabsf(a - b) < 0.001f; }

int main(void) {
    TIM_HandleTypeDef htim = { .Instance = TIM3 };
    Encoder_t enc;

    TestQEI_Reset();
    Encoder_Init(&enc, &htim);

    // backward through zero: -4 counts
    TestQEI_SetCount(TIM3, 65532U);
    assert(Encoder_Update(&enc, 0.01f));
    assert(near(Encoder_GetAngleDeg(&enc), -4.0f * 360.0f / 4096.0f));

    // forward through 65535: +8 counts
    TestQEI_SetCount(TIM3, 4U);
    assert(Encoder_Update(&enc, 0.01f));
    assert(near(Encoder_GetAngleDeg(&enc), 4.0f * 360.0f / 4096.0f));

    // 1024 counts (90 deg) in 0.5 s = 180 deg/s
    TestQEI_SetCount(TIM3, 1028U);
    assert(Encoder_Update(&enc, 0.5f));
    assert(near(Encoder_GetVelocityDegS(&enc), 180.0f));

    // bad dt is rejected
    assert(!Encoder_Update(&enc, 0.0f));
    assert(!Encoder_Update(&enc, NAN));

    puts("test_encoder passed");
    return 0;
}