#pragma once

struct PID {
    float K_p;
    float K_i;
    float K_d;

    float setpoint;
    float integral;
    float current_value;

    double prev_time;
    double prev_error;

    int max_positive;
    int max_negative;
    // int conditional_integration;

    int PID_created = 0;
    int PID_ready = 0;
};

int create_PID(struct PID* PID, float K_p, float K_i, float K_d, float setpoint, int max_positive,
               int max_negative);

int first_value_PID(struct PID* PID, double start_time, float start_value);

int run_PID(struct PID* PID, double current_time, float new_value);
