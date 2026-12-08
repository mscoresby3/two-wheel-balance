#pragma once

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

#define MPU_SDA_PIN 21
#define MPU_SCL_PIN 22

/**
 * @brief Initializes the MPU6050 sensor, configures ranges and filter bandwidth,
 *        and sets the initial roll, pitch, yaw, and timestamp values.
 *
 * @param[out] yaw_angle   Initial yaw angle in radians (initialized to 0).
 * @param[out] roll_angle  Initial roll angle in radians from accelerometer.
 * @param[out] pitch_angle Initial pitch angle in radians from accelerometer.
 */
void mpu_start(float& yaw_angle, float& roll_angle, float& pitch_angle);

/**
 * @brief Computes the roll angle in radians from X and Y acceleration components.
 *
 * @param x Acceleration along the X-axis (m/s^2).
 * @param y Acceleration along the Y-axis (m/s^2).
 * @return Roll angle in radians.
 */
float get_roll(float x, float y);

/**
 * @brief Computes the pitch angle in radians from X and Z acceleration components.
 *
 * @param x Acceleration along the X-axis (m/s^2).
 * @param z Acceleration along the Z-axis (m/s^2).
 * @return Pitch angle in radians.
 */
float get_pitch(float x, float z);

/**
 * @brief Reads new sensor data and updates yaw, roll, and pitch angles using a
 *        complementary filter (roll/pitch) and deadzone-filtered gyro integration (yaw).
 *
 * @param[in,out] yaw_angle   Current yaw angle in radians.
 * @param[in,out] roll_angle  Current roll angle in radians.
 * @param[in,out] pitch_angle Current pitch angle in radians.
 */
void update_angles(float& yaw_angle, float& roll_angle, float& pitch_angle);

void update_pitch(float& pitch_angle);

/**
 * @brief Returns the timestamp of the most recent sensor update.
 *
 * @return Timestamp in seconds since last sensor update.
 */
float get_time();

/**
 * @brief Returns the most recent accelerometer reading.
 *
 * @return Latest acceleration vector (m/s^2).
 */
sensors_vec_t get_acceleration();

/**
 * @brief Returns the most recent gyroscope reading.
 *
 * @return Latest angular velocity vector (rad/s).
 */
sensors_vec_t get_gyro();
