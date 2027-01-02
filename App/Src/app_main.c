#include "app_main.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "ema.h"
#include "telemetry.h"
#include "uart_tx.h"
#include <math.h>       // for fabsf()

#include <stdbool.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS  60.0f
#define ARM_SAFE_ANGLE     0.0f
#define LIMIT_FLAG        0x01U   // the "limit hit" signal for MotionTask
#define OVERSPEED_DPS   100.0f  /* filtered speed that counts as a disturbance */
#define FAULT_HOLD_MS   2000U   /* stay safe this long after the last trip     */
#define STALE_ERROR_DEG  25.0f  /* command vs encoder gap that is too big */
#define STALE_TIME_MS    200U   /* gap must last this long                */
#define STALE_ALIVE_DEG  2.0f   /* movement that proves encoder is alive  */

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static Servo_t           s_arm;
static osThreadId_t      s_motion_handle;   // used to message MotionTask
static volatile float s_cmd_deg;  // MotionTask writes, SafetyTask reads

#define EMA_ALPHA 0.2f   /* smaller = smoother but slower */
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };    // encoder timer
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };  // telemetry
static Encoder_t          s_encoder;
static Ema_t              s_vel_filter;

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

// Returns true on rising edge (unpressed -> pressed)
static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;

    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            Profiler_SetTarget(&prof, k_waypoints_deg[step]);
        }

        uint32_t flags = osThreadFlagsWait(LIMIT_FLAG, osFlagsWaitAny, 0U); // Check for the message without waiting
        if (((flags & osFlagsError) == 0U) && ((flags & LIMIT_FLAG) != 0U)) {
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);   // new goal: 0 deg
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        Servo_SetAngle(&s_arm, cmd_deg);                 // only servo command

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t   next_tick = osKernelGetTickCount();
    Debounce_t limit_btn;

    Debounce_Init(&limit_btn, false, next_tick);

    uint32_t last_ms = next_tick;   // time of last encoder update
    bool     overspeed = false;  // is the fault active?
    uint32_t trip_ms   = 0U;     // when it last tripped
    bool     stale          = false;
    uint32_t gap_start_ms   = 0U;
    float    frozen_enc_deg = 0.0f;

    for (;;) {
        uint32_t now       = osKernelGetTickCount();
        bool     raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);

        (void)Debounce_Update(&limit_btn, raw_limit, now);

         if (Encoder_Update(&s_encoder, (float)(now - last_ms) / 1000.0f)) {
            last_ms = now;

            float raw_vel_deg_s = Encoder_GetVelocityDegS(&s_encoder);
            float ema_vel_deg_s = Ema_Update(&s_vel_filter, raw_vel_deg_s);
            float values[3] = { Encoder_GetAngleDeg(&s_encoder),
                                raw_vel_deg_s,
                                ema_vel_deg_s };

            // fabsf: a shove in either direction counts
            if (fabsf(ema_vel_deg_s) > OVERSPEED_DPS) {
                overspeed = true;
                trip_ms   = now;
            }

            uint8_t frame[TELEMETRY_FRAME_SIZE(3)];   // pack floats into bytes
            size_t  len = Telemetry_PackFrame(frame, sizeof(frame), now, values, 3U);
            if (len > 0U) {
                UART_SendBytes(&s_huart1, frame, (uint16_t)len);
            }
        }

        if (overspeed && ((now - trip_ms) >= FAULT_HOLD_MS)) {
            overspeed = false;   // quiet for long enough
            float enc_deg = Encoder_GetAngleDeg(&s_encoder);
            float gap_deg = fabsf(s_cmd_deg - enc_deg);

            if (gap_deg <= STALE_ERROR_DEG) {
                gap_start_ms = now;            // agrees: restart the timer
            } else if ((now - gap_start_ms) >= STALE_TIME_MS) {
                stale          = true;
                frozen_enc_deg = enc_deg;      // remember where it stuck
            }
            if (stale && (fabsf(enc_deg - frozen_enc_deg) > STALE_ALIVE_DEG)) {
                stale        = false;          // encoder is moving again
                gap_start_ms = now;
            }
        }

        if (limit_btn.stable || overspeed) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
            (void)osThreadFlagsSet(s_motion_handle, LIMIT_FLAG);   // tell MotionTask
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
    Encoder_Init(&s_encoder, &s_htim3);
    (void)Ema_Init(&s_vel_filter, EMA_ALPHA);

    s_motion_handle = osThreadNew(MotionTask, NULL, &s_motion_attr);   // keep the handle
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}