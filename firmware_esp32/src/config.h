/* ============================================================
 * config.h — Pines y constantes del ESP32
 * ------------------------------------------------------------
 * Driver: TB6612FNG (canal A = motor IZQ, canal B = motor DER)
 * El TB6612FNG necesita por canal: IN1, IN2 y PWM,
 * más un pin STBY común.
 * ============================================================ */
#ifndef CONFIG_H
#define CONFIG_H

// ---------------- TB6612FNG ----------------
// Canal A -> Motor IZQUIERDO
#define AIN1   12   // dirección 1 (coincide con tu D12 previo)
#define AIN2   14   // dirección 2 (coincide con tu D14 previo)
#define PWMA   13   // PWM velocidad izquierda
// Canal B -> Motor DERECHO
#define BIN1   17   // dirección 1 (coincide con tu D17 previo)
#define BIN2   16   // dirección 2 (coincide con tu D16 previo)
#define PWMB   25   // PWM velocidad derecha
// Standby común (HIGH = activo)
#define STBY   27

// Canales LEDC (PWM) del ESP32
#define CH_PWMA  0
#define CH_PWMB  1
#define PWM_FREQ 20000   // 20 kHz (silencioso)
#define PWM_RES  8       // 8 bits -> 0..255

// ---------------- Encoders N20 (cuadratura) ----------------
// Cada motor: canal A y B
#define ENC_LEFT_A   34   // entrada (input-only ok)
#define ENC_LEFT_B   35
#define ENC_RIGHT_A  32
#define ENC_RIGHT_B  33

// Ticks por revolución de la RUEDA (reductora incluida, x4).
// Ajusta tras calibrar empíricamente.
#define ENCODER_TICKS_PER_REV 1440.0f

// ---------------- Servo del marcador ----------------
#define SERVO_PIN  26
#define PEN_UP_DEG    20    // grados: marcador ARRIBA
#define PEN_DOWN_DEG  90    // grados: marcador ABAJO (dibuja)

// ---------------- I2C (MPU6050 + Sharp GP2Y0E03) ----------------
#define I2C_SDA  21
#define I2C_SCL  22
#define MPU6050_ADDR     0x68
#define SHARP_ADDR       0x40   // dirección I2C típica del GP2Y0E03

// ---------------- Cinemática (de tu modelo real) ----------------
#define WHEEL_SEPARATION  0.0992f   // m
#define WHEEL_RADIUS      0.0325f   // m
#define MAX_WHEEL_RAD_S   25.0f     // rad/s máx de la rueda

// ---------------- Failsafe ----------------
#define CMD_VEL_TIMEOUT_MS  500     // si no llega cmd_vel -> frena

#endif // CONFIG_H
