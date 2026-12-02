#include <Arduino.h>
#include <SPI.h>

#include "layer1/layer1_config.hpp"
#include "layer1/teensy_hardware.hpp"

using namespace quadruped::layer1;

namespace {
Bno085SpiInterface imu;
ImuReport latest{};
bool have_orientation = false;
bool have_gyro = false;
bool have_acceleration = false;
uint32_t last_print_ms = 0;
}

void setup() {
    Serial.begin(115200);
    delay(20000); // Give the USB serial monitor time to connect.

    // Standalone IMU test: initialize SPI and the BNO085 only. The normal
    // micro-ROS node, CAN setup, motor control, and E-stop handling are paused.
    SPI.begin();
    if (!imu.begin()) {
        Serial.println("BNO085 initialization failed; check SPI wiring and PS1/PS0 mode.");
        return;
    }

    Serial.println("BNO085 initialized. Streaming IMU data at 10 Hz:");
}

void loop() {
    ImuReport report{};
    if (imu.poll(report)) {
        if (report.orientation_valid) {
            latest.data.orientation = report.data.orientation;
            have_orientation = true;
        }
        if (report.angular_velocity_valid) {
            latest.data.angular_velocity = report.data.angular_velocity;
            have_gyro = true;
        }
        if (report.linear_acceleration_valid) {
            latest.data.linear_acceleration = report.data.linear_acceleration;
            have_acceleration = true;
        }
    }

    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - last_print_ms) >= 100) {
        last_print_ms = now;
        if (!have_orientation && !have_gyro && !have_acceleration) {
            Serial.println("Waiting for IMU reports...");
            return;
        }

        Serial.printf(
            "quat [w x y z]: %.4f %.4f %.4f %.4f | "
            "gyro [rad/s]: %.4f %.4f %.4f | "
            "accel [m/s^2]: %.4f %.4f %.4f\n",
            latest.data.orientation.w,
            latest.data.orientation.x,
            latest.data.orientation.y,
            latest.data.orientation.z,
            latest.data.angular_velocity.x,
            latest.data.angular_velocity.y,
            latest.data.angular_velocity.z,
            latest.data.linear_acceleration.x,
            latest.data.linear_acceleration.y,
            latest.data.linear_acceleration.z);
    }
}
