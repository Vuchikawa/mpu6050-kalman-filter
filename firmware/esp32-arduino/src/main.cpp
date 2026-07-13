#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Arduino.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

void setup(void) {
    Serial.begin(115200);
    while (!Serial) delay(10);

    if (!mpu.begin()) {
        Serial.println("Failed to find MPU6050 chip");
        while (1) {
            delay(10);
        }
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
}

void loop() {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // [m/s^2, rad/s and °C]
    char jsonLine[160];
    snprintf(jsonLine, sizeof(jsonLine),
             "{\"Ax\": %.2f, \"Ay\": %.2f, \"Az\": %.2f, \"Gx\": %.2f, \"Gy\": "
             "%.2f, \"Gz\": %.2f, \"T\": %.2f}",
             a.acceleration.x, a.acceleration.y, a.acceleration.z, g.gyro.x,
             g.gyro.y, g.gyro.z, temp.temperature);
    Serial.println(jsonLine);

    delay(100);
}
