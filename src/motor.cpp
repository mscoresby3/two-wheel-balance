#include "motor.h"

bool current_left_direction = FORWARD;
bool current_right_direction = FORWARD;

void motor_init() {
    pinMode(LEFT_MOTOR_DIRECTION_PIN, OUTPUT);
    pinMode(RIGHT_MOTOR_DIRECTION_PIN, OUTPUT);

    pinMode(LEFT_MOTOR_PWM_PIN, OUTPUT);
    pinMode(RIGHT_MOTOR_PWM_PIN, OUTPUT);
}

void run_motors_in_parallel(bool direction, uint8_t speed) {
    if (speed < MOTOR_MIN_SPEED) {
        if (speed < ROUND_DOWN_VALUE) {
            speed = 0;
        } else {
            speed = MOTOR_MIN_SPEED;
        }
    }

    if (current_left_direction != direction) {
        analogWrite(LEFT_MOTOR_PWM_PIN, 0);
        digitalWrite(LEFT_MOTOR_DIRECTION_PIN, direction);
        current_left_direction = direction;
    }
    analogWrite(LEFT_MOTOR_PWM_PIN, speed);

    if (current_right_direction != direction) {
        analogWrite(RIGHT_MOTOR_PWM_PIN, 0);
        digitalWrite(RIGHT_MOTOR_DIRECTION_PIN, direction);
        current_right_direction = direction;
    }
    analogWrite(RIGHT_MOTOR_PWM_PIN, speed);
}

void run_motors_separately(bool left_direction, bool right_direction, uint8_t left_speed,
                           uint8_t right_speed) {
    if (current_left_direction != left_direction) {
        analogWrite(LEFT_MOTOR_PWM_PIN, 0);
        digitalWrite(LEFT_MOTOR_DIRECTION_PIN, left_direction);
        current_left_direction = left_direction;
    }
    analogWrite(LEFT_MOTOR_PWM_PIN, left_speed);

    if (current_right_direction != right_direction) {
        analogWrite(RIGHT_MOTOR_PWM_PIN, 0);
        digitalWrite(RIGHT_MOTOR_DIRECTION_PIN, right_direction);
        current_right_direction = right_direction;
    }
    analogWrite(RIGHT_MOTOR_PWM_PIN, right_speed);
}
