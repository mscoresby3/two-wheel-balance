#include "PID.h"

#include <Arduino.h>

float rad_to_deg(float rad) { return rad * (180 / 3.14159265f); }

int create_PID(struct PID* PID, float K_p, float K_i, float K_d, float setpoint, int max_positive,
               int max_negative) {
    if (PID == nullptr) {
        return 1;
    }

    PID->K_p = K_p;
    PID->K_i = K_i;
    PID->K_d = K_d;
    PID->setpoint = rad_to_deg(setpoint);

    PID->max_positive = max_positive;
    PID->max_negative = max_negative;

    PID->PID_created = 1;
    PID->PID_ready = 0;
    return 0;
}

int first_value_PID(struct PID* PID, double start_time, float start_value) {
    if (!PID->PID_created) {
        return 1;
    }

    start_value = rad_to_deg(start_value);

    PID->prev_time = start_time;
    PID->prev_error = start_value - PID->setpoint;
    PID->integral = 0.0f;

    PID->PID_ready = 1;
    return 0;
}

int run_PID(struct PID* PID, double current_time, float new_value) {
    if (!PID->PID_ready) {
        return 1;
    }

    new_value = rad_to_deg(new_value);

    float dt = current_time - PID->prev_time;
    if (dt <= 0.0f) {
        return 0;
    }

    float error = new_value - PID->setpoint;

    // float derivative = (error - PID->prev_error) / dt;
    static float derivative = 0.0f;
    float raw_d = (error - PID->prev_error) / dt;
    derivative = (0.7f * derivative) + (0.3f * raw_d);

    // Reset integral and stop motors if tipped over
    if (fabs(error) > 30.0f) {
        PID->integral = 0.0f;
        PID->prev_error = error;
        PID->prev_time = current_time;
        PID->current_value = 0.0f;
        derivative = 0.0f;
        return 0;
    }

    float additional_integral = error * dt;

    float output = (PID->K_p * error) + (PID->K_i * (PID->integral + additional_integral)) +
                   (PID->K_d * derivative);

    /**
     * Same-Sign Saturation: When output > PID->max_positive and error > 0, both the output and the
     * error are pushing in the positive direction. Freezing PID->integral here prevents windup.
     *
     * Opposite-Sign Recovery: Suppose output > PID->max_positive because PID->integral is huge and
     * positive, but the robot has just swung past 0° so error < 0. With if (output >
     * PID->max_positive), PID->integral stays frozen even though adding a negative
     * additional_integral would actually help unwind it faster. Checking (output >
     * PID->max_positive && error > 0) (and similarly < max_negative && error < 0) lets the integral
     * start unwinding the moment error flips sign.
     */

    if (output > PID->max_positive) {
        PID->current_value = PID->max_positive;
    } else if (output < PID->max_negative) {
        PID->current_value = PID->max_negative;
    } else {
        if (fabs(output) >= 8.0f) {
            PID->integral += additional_integral;
        }
        PID->current_value = output;
    }

    PID->prev_error = error;
    PID->prev_time = current_time;
    return 0;
}
