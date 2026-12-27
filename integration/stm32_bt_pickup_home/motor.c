#include "motor.h"
#include <stdio.h>

static int clamp900(int v) {
    if (v > 900) return 900;
    if (v < -900) return -900;
    return v;
}

void motor_frame_wheels(char out[MOTOR_BUFFER], int lf, int rf, int lr, int rr) {
    lf = clamp900(lf);
    rf = clamp900(rf);
    lr = clamp900(lr);
    rr = clamp900(rr);
    snprintf(out, MOTOR_BUFFER,
             "{#007P%04dT0000!#009P%04dT0000!#006P%04dT0000!#008P%04dT0000!}",
             1500 + lf, 1500 + rf, 1500 + lr, 1500 - rr);
}

void motor_frame_turn_pwm(char out[MOTOR_BUFFER], Drive drive, int turn_pwm) {
    if (drive == FORWARD) {
        motor_frame_wheels(out, FORWARD_SPEED, FORWARD_SPEED, FORWARD_SPEED, FORWARD_SPEED);
        return;
    }
    if (turn_pwm < 0) turn_pwm = -turn_pwm;
    int left = drive == LEFT ? -turn_pwm : drive == RIGHT ? turn_pwm : 0;
    motor_frame_wheels(out, left, -left, left, -left);
}

void motor_frame(char out[MOTOR_BUFFER], Drive drive) {
    motor_frame_turn_pwm(out, drive, TURN_SPEED);
}
