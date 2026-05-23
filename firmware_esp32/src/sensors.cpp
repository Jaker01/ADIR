/* ============================================================
 * sensors.cpp — MPU6050 + Sharp GP2Y0E03 (I2C)
 * ============================================================ */
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "sensors.h"

// ============================================================
//  MPU6050
// ============================================================
static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

void initMPU6050() {
  mpuWrite(0x6B, 0x00);   // PWR_MGMT_1: despierta el sensor
  mpuWrite(0x1B, 0x00);   // GYRO_CONFIG: ±250 °/s
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: ±2 g
}

void initImuMsg(sensor_msgs__msg__Imu *msg) {
  // frame_id = imu_link
  msg->header.frame_id.data = (char *)"imu_link";
  msg->header.frame_id.size = strlen("imu_link");
  msg->header.frame_id.capacity = msg->header.frame_id.size + 1;
  // Sin orientación absoluta (la calcula la fusión en el PC) -> -1
  msg->orientation_covariance[0] = -1.0;
}

void readMPU6050(sensor_msgs__msg__Imu *msg) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);                       // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();               // temperatura (descartada)
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  // Escalas: accel ±2g -> 16384 LSB/g ; gyro ±250 -> 131 LSB/(°/s)
  const float A = 9.80665f / 16384.0f;          // -> m/s^2
  const float G = (PI / 180.0f) / 131.0f;       // -> rad/s

  msg->linear_acceleration.x = ax * A;
  msg->linear_acceleration.y = ay * A;
  msg->linear_acceleration.z = az * A;
  msg->angular_velocity.x    = gx * G;
  msg->angular_velocity.y    = gy * G;
  msg->angular_velocity.z    = gz * G;

  // Covarianzas aproximadas
  msg->angular_velocity_covariance[0] = 0.0004;
  msg->angular_velocity_covariance[4] = 0.0004;
  msg->angular_velocity_covariance[8] = 0.0004;
  msg->linear_acceleration_covariance[0] = 0.0289;
  msg->linear_acceleration_covariance[4] = 0.0289;
  msg->linear_acceleration_covariance[8] = 0.0289;
}

// ============================================================
//  Sharp GP2Y0E03 (I2C)
//  Registro 0x5E: distancia (12 bits en 2 bytes).
//  distancia_cm = (high*16 + low) / 64
// ============================================================
void initSharp() {
  // El GP2Y0E03 funciona por defecto; aquí podrías ajustar
  // el registro de máxima distancia (0x35) o el shift (0x3F).
}

void initRangeMsg(sensor_msgs__msg__Range *msg) {
  msg->header.frame_id.data = (char *)"sharp_link";
  msg->header.frame_id.size = strlen("sharp_link");
  msg->header.frame_id.capacity = msg->header.frame_id.size + 1;
  msg->radiation_type = sensor_msgs__msg__Range__INFRARED;
  msg->field_of_view  = 0.05f;     // rad (~3°)
  msg->min_range      = 0.04f;     // 4 cm
  msg->max_range      = 0.50f;     // 50 cm
}

float readSharpDistance() {
  Wire.beginTransmission(SHARP_ADDR);
  Wire.write(0x5E);
  if (Wire.endTransmission(false) != 0) return -1.0f;  // error I2C
  Wire.requestFrom(SHARP_ADDR, 2);
  if (Wire.available() < 2) return -1.0f;

  uint8_t high = Wire.read();
  uint8_t low  = Wire.read();
  float dist_cm = (high * 16 + low) / 64.0f;
  return dist_cm / 100.0f;   // -> metros
}

// ============================================================
//  Timestamp (usa millis; para sync real usar agente micro-ROS)
// ============================================================
void setStamp(builtin_interfaces__msg__Time *stamp) {
  unsigned long ms = millis();
  stamp->sec     = ms / 1000;
  stamp->nanosec = (ms % 1000) * 1000000UL;
}
