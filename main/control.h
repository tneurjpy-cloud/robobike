/*////////////////////////////////////////////////////////////////////////////////
    control.h   Auto-circling state machine
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

typedef enum
{
    RUN_STATE_OUTER = 0,     // Riding outside the circle; steady turn
    RUN_STATE_INNER_CORRECT, // Riding inside the circle; applying correction
    RUN_STATE_INNER_STABLE   // Riding inside the circle; steady turn
} run_state_t;

extern volatile run_state_t run_state;

void control_update_steer(void);
