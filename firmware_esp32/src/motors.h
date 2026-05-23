/* ============================================================
 * motors.h — Control TB6612FNG + lectura de encoders N20
 * ============================================================ */
#ifndef MOTORS_H
#define MOTORS_H

void initMotors();

// Fija velocidad objetivo de cada rueda en m/s
void setWheelSpeeds(float v_left_ms, float v_right_ms);

// Lee los contadores de tick acumulados (por ISR)
void getEncoderTicks(long *left, long *right);

// Aplica control (rampa / PID) — llamar periódicamente
void updateMotorControl();

// Failsafe: frena si no llega /cmd_vel
void checkCmdVelTimeout();

#endif // MOTORS_H
