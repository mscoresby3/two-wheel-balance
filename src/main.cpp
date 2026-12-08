#include <Arduino.h>

#include "PID.h"
#include "angles.h"
#include "motor.h"

#define GOAL_ANGLE 0.1f
#define PID_PROPORTIONAL 60.0f  // TODO: Tune value
#define PID_DERIVATIVE 6.0f     // TODO: Tune value
#define PID_INTEGRAL 0.5f       // TODO: Tune value

float yaw_angle, roll_angle, pitch_angle;
bool direction;
uint8_t speed;
struct PID* PID_control = (struct PID*)malloc(sizeof(struct PID));

void setup() {
    // Serial.begin(115200);
    int result = create_PID(PID_control, PID_PROPORTIONAL, PID_INTEGRAL, PID_DERIVATIVE, GOAL_ANGLE,
                            255, -255);
    if (result) {
        exit(1);
    }
    motor_init();
    mpu_start(yaw_angle, roll_angle, pitch_angle);
    first_value_PID(PID_control, get_time(), pitch_angle);
}

void loop() {
    static int64_t last_loop_us = 0;
    int64_t now_us = esp_timer_get_time();
    if (now_us - last_loop_us < 5000) {  // 5000 us = 5 ms = 200 Hz
        return;
    }
    last_loop_us = now_us;

    update_pitch(pitch_angle);

    run_PID(PID_control, get_time(), pitch_angle);

    if (PID_control->current_value > 0) {
        direction = BACKWARD;
    } else {
        direction = FORWARD;
        PID_control->current_value *= -1;
    }
    speed = PID_control->current_value;

    run_motors_in_parallel(direction, speed);
}
