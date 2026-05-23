/* ============================================================
 * solucion_robot — Firmware ESP32 (micro-ROS)
 * ------------------------------------------------------------
 * Plataforma: ESP32 + micro-ROS (transporte serial o WiFi UDP)
 * Hardware:
 *   - Driver motores : TB6612FNG  (2 canales: A=izq, B=der)
 *   - Tracción       : 2x N20 con encoder de cuadratura
 *   - Marcador       : 1 servo (sube/baja Sharpie)
 *   - IMU            : MPU6050 (I2C)
 *   - Distancia      : Sharp GP2Y0E03 (I2C, NO analógico)
 *
 * Topics ROS 2:
 *   SUB  /cmd_vel    geometry_msgs/Twist   -> cinemática inversa
 *   SUB  /pen_state  std_msgs/Bool         -> servo (true=abajo/dibuja)
 *   PUB  /wheel_ticks std_msgs/Int32MultiArray  [tick_izq, tick_der]
 *   PUB  /imu/data   sensor_msgs/Imu
 *   PUB  /sharp/range sensor_msgs/Range
 *
 * NOTA: La odometría se calcula en el PC a partir de /wheel_ticks
 *       + /imu/data (ver nodo odom_fusion.py). El ESP32 solo
 *       publica datos crudos -> firmware ligero y determinista.
 * ============================================================ */

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <Wire.h>
#include <ESP32Servo.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>

#include "config.h"        // pines y constantes
#include "motors.h"        // TB6612FNG + encoders
#include "sensors.h"       // MPU6050 + Sharp GP2Y0E03

// ----------------- Entidades micro-ROS -----------------
rcl_allocator_t        allocator;
rclc_support_t         support;
rcl_node_t             node;
rclc_executor_t        executor;

// Suscriptores
rcl_subscription_t     sub_cmd_vel;
rcl_subscription_t     sub_pen;
geometry_msgs__msg__Twist   msg_cmd_vel;
std_msgs__msg__Bool         msg_pen;

// Publicadores
rcl_publisher_t        pub_ticks;
rcl_publisher_t        pub_imu;
rcl_publisher_t        pub_range;
std_msgs__msg__Int32MultiArray msg_ticks;
sensor_msgs__msg__Imu          msg_imu;
sensor_msgs__msg__Range        msg_range;

// Timer de publicación
rcl_timer_t            timer;

Servo penServo;

// Buffer para Int32MultiArray (2 elementos)
int32_t ticks_data[2];

// ----------------- Macros de chequeo -----------------
#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { errorLoop(); } }
#define RCSOFT(fn)  { rcl_ret_t rc = fn; (void)rc; }

void errorLoop() {
  // Parpadea el LED interno si algo falla
  while (1) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(150);
  }
}

// =====================================================
//  CALLBACK: /cmd_vel  -> cinemática inversa -> motores
// =====================================================
void cmdVelCallback(const void *msgin) {
  const geometry_msgs__msg__Twist *m =
      (const geometry_msgs__msg__Twist *)msgin;

  float v = m->linear.x;      // m/s
  float w = m->angular.z;     // rad/s

  // Cinemática inversa diferencial:
  //   v_izq = v - w*L/2 ;  v_der = v + w*L/2
  float v_left  = v - (w * WHEEL_SEPARATION / 2.0f);
  float v_right = v + (w * WHEEL_SEPARATION / 2.0f);

  // m/s -> rad/s de rueda -> PWM (en motors.cpp)
  setWheelSpeeds(v_left, v_right);
}

// =====================================================
//  CALLBACK: /pen_state -> servo del Sharpie
// =====================================================
void penCallback(const void *msgin) {
  const std_msgs__msg__Bool *m = (const std_msgs__msg__Bool *)msgin;
  // true  = baja el marcador (dibuja)
  // false = sube el marcador
  penServo.write(m->data ? PEN_DOWN_DEG : PEN_UP_DEG);
}

// =====================================================
//  TIMER: publica ticks, IMU y rango periódicamente
// =====================================================
void timerCallback(rcl_timer_t *t, int64_t last_call_time) {
  (void)last_call_time;
  if (t == NULL) return;

  // ---- 1) Encoders ----
  long lt, rt;
  getEncoderTicks(&lt, &rt);
  ticks_data[0] = (int32_t)lt;
  ticks_data[1] = (int32_t)rt;
  msg_ticks.data.data = ticks_data;
  msg_ticks.data.size = 2;
  RCSOFT(rcl_publish(&pub_ticks, &msg_ticks, NULL));

  // ---- 2) IMU MPU6050 ----
  readMPU6050(&msg_imu);
  setStamp(&msg_imu.header.stamp);
  RCSOFT(rcl_publish(&pub_imu, &msg_imu, NULL));

  // ---- 3) Sharp GP2Y0E03 ----
  float dist = readSharpDistance();   // metros
  msg_range.range = dist;
  setStamp(&msg_range.header.stamp);
  RCSOFT(rcl_publish(&pub_range, &msg_range, NULL));

  // Aplica rampa/PID de velocidad a los motores
  updateMotorControl();
}

// =====================================================
//  SETUP
// =====================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  // --- Transporte micro-ROS ---
  // Opción A: Serial (USB) — recomendado para empezar
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  // Opción B (WiFi): descomenta y comenta la serial
  // IPAddress agent_ip(192,168,1,100);
  // set_microros_wifi_transports("SSID","PASS", agent_ip, 8888);

  delay(2000);

  // --- Hardware ---
  Wire.begin(I2C_SDA, I2C_SCL);
  initMotors();          // configura TB6612FNG + interrupciones encoder
  initMPU6050();
  initSharp();
  penServo.setPeriodHertz(50);
  penServo.attach(SERVO_PIN, 500, 2400);
  penServo.write(PEN_UP_DEG);  // arranca con marcador arriba

  // --- micro-ROS ---
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_robot_node", "", &support));

  // Suscriptores
  RCCHECK(rclc_subscription_init_default(
    &sub_cmd_vel, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  RCCHECK(rclc_subscription_init_default(
    &sub_pen, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "pen_state"));

  // Publicadores
  RCCHECK(rclc_publisher_init_default(
    &pub_ticks, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks"));
  RCCHECK(rclc_publisher_init_default(
    &pub_imu, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));
  RCCHECK(rclc_publisher_init_default(
    &pub_range, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "sharp/range"));

  // Inicializa headers/frames fijos
  initRangeMsg(&msg_range);
  initImuMsg(&msg_imu);

  // Timer a 50 Hz
  RCCHECK(rclc_timer_init_default(
    &timer, &support, RCL_MS_TO_NS(20), timerCallback));

  // Executor: 2 subs + 1 timer
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &sub_cmd_vel, &msg_cmd_vel, &cmdVelCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &sub_pen, &msg_pen, &penCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  digitalWrite(LED_BUILTIN, HIGH);  // listo
}

// =====================================================
//  LOOP
// =====================================================
void loop() {
  // Failsafe: si no llega /cmd_vel en X ms, frena
  checkCmdVelTimeout();
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}
