#include "car_forward_calibration.h"

static int scale(int reference_speed, int wheel_at_reference)
{
    return (reference_speed * wheel_at_reference +
            CAR_FORWARD_REFERENCE_SPEED / 2) / CAR_FORWARD_REFERENCE_SPEED;
}

car_wheel_speeds_t car_forward_calibration_apply(int reference_speed)
{
    car_wheel_speeds_t wheels;
    if (reference_speed < 0) reference_speed = 0;
    if (reference_speed > 1000) reference_speed = 1000;
    wheels.lf = scale(reference_speed, CAR_FORWARD_LF_AT_REFERENCE);
    wheels.rf = scale(reference_speed, CAR_FORWARD_RF_AT_REFERENCE);
    wheels.lr = scale(reference_speed, CAR_FORWARD_LR_AT_REFERENCE);
    wheels.rr = scale(reference_speed, CAR_FORWARD_RR_AT_REFERENCE);
    return wheels;
}
