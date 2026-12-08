#include "angles.h"

#include <esp_timer.h>

Adafruit_MPU6050 mpu;

float time_current = 0.0;
float time_prev = 0.0;

sensors_event_t a, g, temp;

void mpu_start(float& yaw_angle, float& roll_angle, float& pitch_angle) {
    Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
    Wire.setClock(400000);  // 400 kHz Fast I2C instead of 100 kHz default

    delay(1000);
    if (mpu.begin(0x68)) {  // It only works this way, it doesn't need a not here
        // Serial.println("Failed to find MPU6050 chip");
        while (1) {
            delay(10);
        }
    }
    // Serial.println("MPU6050 Found!");

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    // Serial.print("Accelerometer range set to: ");
    // switch (mpu.getAccelerometerRange()) {
    //     case MPU6050_RANGE_2_G:
    //         Serial.println("+-2G");
    //         break;
    //     case MPU6050_RANGE_4_G:
    //         Serial.println("+-4G");
    //         break;
    //     case MPU6050_RANGE_8_G:
    //         Serial.println("+-8G");
    //         break;
    //     case MPU6050_RANGE_16_G:
    //         Serial.println("+-16G");
    //         break;
    // }

    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    // Serial.print("Gyro range set to: ");
    // switch (mpu.getGyroRange()) {
    //     case MPU6050_RANGE_250_DEG:
    //         Serial.println("+- 250 deg/s");
    //         break;
    //     case MPU6050_RANGE_500_DEG:
    //         Serial.println("+- 500 deg/s");
    //         break;
    //     case MPU6050_RANGE_1000_DEG:
    //         Serial.println("+- 1000 deg/s");
    //         break;
    //     case MPU6050_RANGE_2000_DEG:
    //         Serial.println("+- 2000 deg/s");
    //         break;
    // }

    mpu.setFilterBandwidth(MPU6050_BAND_184_HZ);
    // Serial.print("Filter bandwidth set to: ");
    // switch (mpu.getFilterBandwidth()) {
    //     case MPU6050_BAND_260_HZ:
    //         Serial.println("260 Hz");
    //         break;
    //     case MPU6050_BAND_184_HZ:
    //         Serial.println("184 Hz");
    //         break;
    //     case MPU6050_BAND_94_HZ:
    //         Serial.println("94 Hz");
    //         break;
    //     case MPU6050_BAND_44_HZ:
    //         Serial.println("44 Hz");
    //         break;
    //     case MPU6050_BAND_21_HZ:
    //         Serial.println("21 Hz");
    //         break;
    //     case MPU6050_BAND_10_HZ:
    //         Serial.println("10 Hz");
    //         break;
    //     case MPU6050_BAND_5_HZ:
    //         Serial.println("5 Hz");
    //         break;
    // }

    delay(100);

    mpu.getEvent(&a, &g, &temp);
    time_current = esp_timer_get_time() / 1000000.0;

    roll_angle = get_roll(a.acceleration.x, a.acceleration.y);
    yaw_angle = 0;
    pitch_angle = get_pitch(a.acceleration.x, a.acceleration.z);
}

float get_roll(float x, float y) { return atan2(y, x); }

float get_pitch(float x, float z) { return atan2(z, x); }

void update_angles(float& yaw_angle, float& roll_angle, float& pitch_angle) {
    mpu.getEvent(&a, &g, &temp);

    time_prev = time_current;
    time_current = esp_timer_get_time() * 0.000001f;
    float dt = time_current - time_prev;

    roll_angle = (get_roll(a.acceleration.x, a.acceleration.y) * 0.2) +
                 ((roll_angle + (g.gyro.z * dt)) * 0.8);

    float yaw_rate = (fabs(g.gyro.x) < 0.02) ? 0.0 : g.gyro.x;
    yaw_angle += yaw_rate * dt;

    pitch_angle = (get_pitch(a.acceleration.x, a.acceleration.z) * 0.2) +
                  ((pitch_angle + (g.gyro.y * dt)) * 0.8);
}

void update_pitch(float& pitch_angle) {
    mpu.getEvent(&a, &g, &temp);

    time_prev = time_current;
    time_current = esp_timer_get_time() * 0.000001f;
    float dt = time_current - time_prev;

    pitch_angle = (get_pitch(a.acceleration.x, a.acceleration.z) * 0.02f) +
                  ((pitch_angle + (g.gyro.y * dt)) * 0.98f);
}

float get_time() { return time_current; }

sensors_vec_t get_acceleration() { return a.acceleration; }

sensors_vec_t get_gyro() { return g.gyro; }
