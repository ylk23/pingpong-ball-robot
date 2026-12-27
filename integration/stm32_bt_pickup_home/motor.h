#pragma once
#include "approach.h"

/* ZL-Robot bus servos (#006..#009) accept PWM 0600..2400 (1500 +/- 900). */
#define FORWARD_SPEED         450
#define TURN_SPEED            132
#define TURN_FINE_SPEED       118   /* Gentle approach speed within 25 deg of home heading to minimize coast */
#define TURN_KICK_SPEED       148
#define TURN_FINE_KICK        135
#define TURN_BOOST_MAX        175
#define TURN_KICK_MS          180u
#define TURN_FINE_KICK_MS     90u

/* Manual Bluetooth D-pad speeds ($QJ! / $HT! / $ZZ! / $YZ! / $ZPY! / $YPY!) */
#define MANUAL_FWD_SPEED      450
#define MANUAL_BACK_SPEED     450
#define MANUAL_TURN_SPEED     165
#define MANUAL_STRAFE_SPEED   260

#define MOTOR_BUFFER          96

void motor_frame_wheels(char out[MOTOR_BUFFER], int lf, int rf, int lr, int rr);
void motor_frame(char out[MOTOR_BUFFER], Drive drive);
void motor_frame_turn_pwm(char out[MOTOR_BUFFER], Drive drive, int turn_pwm);
