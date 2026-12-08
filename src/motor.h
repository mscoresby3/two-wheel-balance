#pragma once

#include <Arduino.h>
#include <stdint.h>

#define FORWARD 0
#define BACKWARD 1

#define LEFT_MOTOR_DIRECTION_PIN 32
#define RIGHT_MOTOR_DIRECTION_PIN 33

#define LEFT_MOTOR_PWM_PIN 25
#define RIGHT_MOTOR_PWM_PIN 26

#define MOTOR_MIN_SPEED 35
#define ROUND_DOWN_VALUE 3

/**
 * @brief Initializes the pins for motor control
 */
void motor_init();

/**
 * @brief Sets the current direction and speed of the motors together
 *
 * @param direction Direction for motors to spin, Use predefinded FORWARD and BACKWARD
 * @param speed Speed for the motors to spin, range of 0 to 255
 */
void run_motors_in_parallel(bool direction, uint8_t speed);

/**
 * @brief Sets the current direction and speed of the motors separately
 *
 * @param left_direction Direction for left motor to spin, Use predefinded FORWARD and BACKWARD
 * @param right_direction Direction for right motor to spin, Use predefinded FORWARD and BACKWARD
 * @param left_speed Speed for the left motor to spin, range of 0 to 255
 * @param right_speed Speed for the right motor to spin, range of 0 to 255
 */
void run_motors_separately(bool left_direction, bool right_direction, uint8_t left_speed,
                           uint8_t right_speed);
