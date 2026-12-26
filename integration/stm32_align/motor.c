#include "motor.h"
#include <stdio.h>

/* pose_left_1m.c motor_command: LF/RF/LR/RR, only RR is inverted. */
static void motor_command(char *out, int lf, int rf, int lr, int rr) {
    snprintf(out, MOTOR_BUFFER,
             "{#007P%04dT0000!#009P%04dT0000!#006P%04dT0000!#008P%04dT0000!}",
             1500 + lf, 1500 + rf, 1500 + lr, 1500 - rr);
}

void motor_frame(char out[MOTOR_BUFFER], Drive drive) {
    int left = drive == LEFT ? -TURN_SPEED : drive == RIGHT ? TURN_SPEED : 0;
    motor_command(out, left, -left, left, -left);
}
