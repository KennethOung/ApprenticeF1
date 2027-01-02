/**
 * @file  ema.h
 * @brief Exponential moving average (low-pass) filter.
 */
#ifndef EMA_H
#define EMA_H

#include <stdbool.h>

/** @brief Filter state. */
typedef struct {
    float alpha;   /**< Smoothing factor, 0 < alpha <= 1      */
    float output;  /**< Last filtered value, same unit as input */
    bool  primed;  /**< True once the first sample has arrived  */
} Ema_t;

/**
 * @brief  Sets alpha and clears the filter.
 * @return false if ema is NULL or alpha is NaN or outside (0, 1].
 *         The filter is then left unchanged.
 */
bool Ema_Init(Ema_t* ema, float alpha);

/** @brief Forgets past samples. NULL is ignored. */
void Ema_Reset(Ema_t* ema);

/**
 * @brief  Adds one sample. Requires a successful Ema_Init().
 * @return New output. NaN or infinite input is ignored. Returns 0 if ema is NULL.
 */
float Ema_Update(Ema_t* ema, float input);

#endif /* EMA_H */