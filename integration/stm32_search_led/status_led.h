#pragma once
#include "continuous.h"

enum { LED_OFF, LED_READY, NO_BYTES=2, NO_EULER, STALE, VISION_FAIL,
       ENCODER_FAIL, SEARCH_FAIL, OTHER_FAIL, LED_WAIT, LED_RUN, LED_SCAN };
typedef struct {
    uint32_t bytes, last_byte, since;
    unsigned pattern, latched, seen;
} StatusLed;

/* Call after control dispatch. No writes to session, motor or sensor state. */
int led_step(StatusLed *l, const Continuous *s, uint32_t now,
             const imu_diagnostics_t *diag, int fresh);
int led_level(unsigned pattern, uint32_t elapsed);
