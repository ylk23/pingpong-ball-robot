#ifndef ROBOT_ENCODER_FRONT_H
#define ROBOT_ENCODER_FRONT_H
#include <stdint.h>

typedef struct {
    int32_t lf_count;
    int32_t rf_count;
} encoder_front_counts_t;

/* LF PA0/PA1 TIM2; RF PA6/PA7 TIM3. Both timers use AB x4 mode. */
void encoder_front_init(void);
/* Discard previous motion and set a new measurement baseline. */
void encoder_front_sync(void);
/* Sample often enough that each timer changes by fewer than 32768 counts.
   A 16-bit timer cannot report that this condition was violated. */
int encoder_front_sample(encoder_front_counts_t *delta);
void encoder_front_total(encoder_front_counts_t *total);
/* Monotonic odometry poll since encoder_front_init() (unaffected by encoder_front_sync). */
void encoder_front_odom_poll(encoder_front_counts_t *total);
/* Set each sign so physical forward motion produces positive counts. */
void encoder_front_set_signs(int8_t lf_sign, int8_t rf_sign);
#endif
