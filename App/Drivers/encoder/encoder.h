/**
 * @file  encoder.h
 * @brief Incremental rotary encoder driver on top of the QEI BSP.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include "qei.h"
#include <stdbool.h>
#include <stdint.h>

#define ENCODER_COUNTS_PER_REV 4096.0f  /**< Counts in one full turn */

/* Everything the driver remembers about one encoder. */
typedef struct {
    TIM_HandleTypeDef* htim;            /**< Which timer to read        */
    uint16_t           last_count;      /**< Count at the last update   */
    int32_t            position_count;  /**< Total counts, can be < 0   */
    float              omega_deg_s;     /**< Speed in deg/s             */
} Encoder_t;

/* Start the timer and call the present position 0 deg. */
void Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim);

/* Read the count, update position and speed. False if inputs are bad. */
bool Encoder_Update(Encoder_t* enc, float dt_s);

/*Angle in degrees, over many turns. */
float Encoder_GetAngleDeg(const Encoder_t* enc);

/* Speed in degrees per second. */
float Encoder_GetVelocityDegS(const Encoder_t* enc);

#endif /* ENCODER_H */