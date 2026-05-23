/* ============================================================
 * motors.cpp — TB6612FNG + encoders N20 de cuadratura
 * ============================================================ */
#include <Arduino.h>
#include "config.h"
#include "motors.h"

// --------- Contadores de encoder (volátiles, los toca la ISR) ---------
volatile long encLeft  = 0;
volatile long encRight = 0;

// --------- Velocidades objetivo (rad/s de rueda) ---------
static float targetLeft  = 0.0f;
static float targetRight = 0.0f;

// --------- Último cmd_vel recibido ---------
static unsigned long lastCmdMs = 0;

// =====================================================
//  ISR de encoders (cuadratura x2: leemos canal B en flanco de A)
// =====================================================
void IRAM_ATTR isrLeft() {
  // Si B != A -> una dirección; si B == A -> la otra
  if (digitalRead(ENC_LEFT_B) != digitalRead(ENC_LEFT_A)) encLeft++;
  else                                                    encLeft--;
}
void IRAM_ATTR isrRight() {
  if (digitalRead(ENC_RIGHT_B) != digitalRead(ENC_RIGHT_A)) encRight++;
  else                                                      encRight--;
}

void initMotors() {
  // Pines de dirección TB6612FNG
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);   // activa el driver

  // PWM con LEDC
  ledcSetup(CH_PWMA, PWM_FREQ, PWM_RES);
  ledcSetup(CH_PWMB, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, CH_PWMA);
  ledcAttachPin(PWMB, CH_PWMB);

  // Encoders
  pinMode(ENC_LEFT_A, INPUT_PULLUP);  pinMode(ENC_LEFT_B, INPUT_PULLUP);
  pinMode(ENC_RIGHT_A, INPUT_PULLUP); pinMode(ENC_RIGHT_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A),  isrLeft,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A), isrRight, RISING);
}

// Convierte m/s -> rad/s y guarda como objetivo
void setWheelSpeeds(float v_left_ms, float v_right_ms) {
  targetLeft  = v_left_ms  / WHEEL_RADIUS;   // rad/s
  targetRight = v_right_ms / WHEEL_RADIUS;
  lastCmdMs = millis();
}

void getEncoderTicks(long *left, long *right) {
  noInterrupts();
  *left  = encLeft;
  *right = encRight;
  interrupts();
}

// Escribe a un canal del TB6612FNG: dir + magnitud PWM (0..255)
static void driveChannel(int in1, int in2, int ch, float radps) {
  int pwm = (int)(fabs(radps) / MAX_WHEEL_RAD_S * 255.0f);
  if (pwm > 255) pwm = 255;
  if (radps > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (radps < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  } // freno
  ledcWrite(ch, pwm);
}

// Control simple (lazo abierto con saturación). Para mayor precisión,
// sustituye por un PID que use la velocidad medida del encoder.
void updateMotorControl() {
  driveChannel(AIN1, AIN2, CH_PWMA, targetLeft);
  driveChannel(BIN1, BIN2, CH_PWMB, targetRight);
}

void checkCmdVelTimeout() {
  if (millis() - lastCmdMs > CMD_VEL_TIMEOUT_MS) {
    targetLeft = targetRight = 0.0f;   // frena por seguridad
  }
}
