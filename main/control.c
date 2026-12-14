/*////////////////////////////////////////////////////////////////////////////////
    control.c   Auto-circling state machine
////////////////////////////////////////////////////////////////////////////////*/
#include <driver/gpio.h>

#include "app_config.h"
#include "control.h"
#include "servo.h"

static uint32_t state_start_ms = 0;
static int state_change_count = 0;
volatile run_state_t run_state = RUN_STATE_OUTER;

void control_update_steer(void)
{
    uint32_t now_ms = app_millis();
    bool in_circle = !gpio_get_level(PIN_IR_PTR);

    if (!saved_cfg.auto_circling)
    {
        run_state = RUN_STATE_OUTER;
        return;
    }

    switch (run_state)
    {
    case RUN_STATE_OUTER: // Outside the circle: normal riding
        if (in_circle && (now_ms - state_start_ms > 1000))
        {
            if (state_change_count < 4)
            {
                ++state_change_count;
            }
            else
            {
                run_state = RUN_STATE_INNER_CORRECT;
                state_start_ms = now_ms;
                state_change_count = 0;
            }
        }
        else
        {
            state_change_count = 0;
        }
        break;

    case RUN_STATE_INNER_CORRECT: // Inside the circle: apply correction
        if (!in_circle)
        {
            if (state_change_count < 4)
            {
                ++state_change_count;
            }
            else
            {
                run_state = RUN_STATE_OUTER;
                state_start_ms = now_ms;
                state_change_count = 0;
            }
        }

        if ((now_ms - state_start_ms) >= AUTO_CORRECT_TIME_MS)
        {
            run_state = RUN_STATE_INNER_STABLE;
            state_start_ms = now_ms;
            state_change_count = 0;
        }
        break;

    case RUN_STATE_INNER_STABLE: // Inside the circle: correction complete
        if (!in_circle && (now_ms - state_start_ms > 1000))
        {
            if (state_change_count < 4)
            {
                ++state_change_count;
            }
            else
            {
                run_state = RUN_STATE_OUTER;
                state_start_ms = now_ms;
                state_change_count = 0;
            }
        }
        else
        {
            state_change_count = 0;
        }
        break;
    }
}
