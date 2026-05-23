/* ============================================================
 * sensors.h — MPU6050 + Sharp GP2Y0E03 (ambos por I2C)
 * ============================================================ */
#ifndef SENSORS_H
#define SENSORS_H

#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>
#include <builtin_interfaces/msg/time.h>

// --- MPU6050 ---
void initMPU6050();
void initImuMsg(sensor_msgs__msg__Imu *msg);
void readMPU6050(sensor_msgs__msg__Imu *msg);

// --- Sharp GP2Y0E03 (I2C) ---
void  initSharp();
void  initRangeMsg(sensor_msgs__msg__Range *msg);
float readSharpDistance();   // devuelve metros

// --- Utilidad de timestamp ---
void setStamp(builtin_interfaces__msg__Time *stamp);

#endif // SENSORS_H
