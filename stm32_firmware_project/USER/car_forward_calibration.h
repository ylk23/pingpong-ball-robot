#ifndef CAR_FORWARD_CALIBRATION_H
#define CAR_FORWARD_CALIBRATION_H

/* Empirical straight-forward command at RF=150 (driver pulse offset).
 * Wheel order: LF, RF, LR, RR. Only this operating point has been road tested.
 */
#define CAR_FORWARD_REFERENCE_SPEED 150
#define CAR_FORWARD_LF_AT_REFERENCE 99
#define CAR_FORWARD_RF_AT_REFERENCE 150
#define CAR_FORWARD_LR_AT_REFERENCE 100
#define CAR_FORWARD_RR_AT_REFERENCE 150

typedef struct {
    int lf;
    int rf;
    int lr;
    int rr;
} car_wheel_speeds_t;

/* Scale the measured ratio for a requested positive reference speed.
 * Accuracy away from 150 has not been validated on the floor.
 */
car_wheel_speeds_t car_forward_calibration_apply(int reference_speed);

#endif
