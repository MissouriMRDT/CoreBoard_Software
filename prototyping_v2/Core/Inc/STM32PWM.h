#ifndef STM32PWM_H
#define STM32PWM_H

#include "main.h"

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    uint16_t min_us; // Minimum pulse width in microseconds for the servo (typically 500us for 0 degrees)
    uint16_t max_us; // Maximum pulse width in microseconds for the servo (typically 2500us for max angle)
    uint16_t max_angle; // Maximum angle in degrees for the servo (typically 180 or 270 degrees)
    uint8_t initialized; // defaults to 0 when uninitialized
} Servo_t;

// Setup function to initialize the servo object with specific parameters.
// This allows later functions to only need the servo object to function properly.
// NOTE: this function assumes you have already initialized the timer output and set the correct prescalar & counter
//       period values within CubeMX. Your prescalar should be configured to give a 1 MHz timer frequency, or 1 us per tick.
//       For most standard servos, the frequency at which the servo is driven is 50Hz, or a period of 20 ms. This means that
//       the timer counter period should be set to 19999 ticks for 20 ms. (this is due to the timer starting at 0)
// NOTE: You MUST initialize the timer output before calling this function, or the timer will not output any signal.
//       This should be done automatically by CubeMX if you have the pin configured properly.
uint8_t Servo_Init_Custom(Servo_t *servo,  TIM_HandleTypeDef *htim, uint32_t channel, uint16_t min_us, uint16_t max_us, uint16_t max_angle_degrees);

// Setup function to initialize the servo object with specific parameters.
// This allows later functions to only need the servo object to function properly.
// NOTE: this function assumes you have already initialized the timer output and set the correct prescalar & counter
//       period values within CubeMX. Your prescalar should be configured to give a 1 MHz timer frequency, or 1 us per tick.
//       For most standard servos, the frequency at which the servo is driven is 50Hz, or a period of 20 ms. This means that
//       the timer counter period should be set to 19999 ticks for 20 ms. (this is due to the timer starting at 0)
// NOTE: You MUST initialize the timer output before calling this function, or the timer will not output any signal.
//       This should be done automatically by CubeMX if you have the pin configured properly.
// This function assumes a standard servo with a 500us minimum pulse width, 2500us maximum pulse width, and 180 degree maximum angle.
uint8_t Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel);

// Sets the PWM output of a servo channel to a pulse width in microseconds, mapped to the angle of the servo.
// This function will assume the minimum angle maps to the minimum pulse width, and the maximum angle maps to the maximum pulse width.
// The angle is clamped to the range of 0 to max_angle.
// Accepts only positive values
void Servo_SetAngle(const Servo_t *servo, float angle);

// Sets the PWM output of a servo channel to a given pulse width in microseconds.
// The pulse width is clamped to the range of min_us to max_us.
void Servo_SetMicroseconds(const Servo_t *servo, uint16_t microseconds);

// Sets the PWM output of a servo channel to a pulse width in microseconds, mapped from a percentage.
// This function accepts 1.0 as 100% and 0 as 0%.
// It will convert the percentage to a pulse width in microseconds and set the timer output accordingly
// Accepts only positive values
void Servo_SetPercent(const Servo_t *servo, float percent);

#endif
