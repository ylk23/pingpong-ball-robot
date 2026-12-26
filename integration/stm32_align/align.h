#pragma once
#include "target_manager.h"

#define ALIGN_LIMIT_MS 6000u
#define ALIGN_BAND_PX 15
#define KEY_FILTER_MS 25u

typedef enum { STOP, LEFT, RIGHT } Drive;
typedef enum { IDLE, WAIT_FRAME, TURN_LEFT, TURN_RIGHT, DONE, KEY_STOP,
               RX_ERROR, INVALID_FRAME, VISION_TIMEOUT, TASK_TIMEOUT } Phase;
typedef struct {
    Phase phase;
    uint32_t start, edge;
    unsigned key_state, down;
} Align;

/* Zero-initialize. Pass a target only on a newly accepted frame.
   fault is IDLE when the vision link is healthy. */
Drive align_step(Align *a, uint32_t now, unsigned down, Phase fault,
                 const TargetManager *fresh);
