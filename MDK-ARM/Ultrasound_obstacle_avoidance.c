#include <func_var_define.h>
#include <main.h>
#include <UltraSound.h>
#include <stdio.h>
uint32_t shortest_dis = 300;             // Obstacle avoidance trigger distance(mm), According to vehicle width/Vehicle speed adjustment
uint32_t right_keep_dis = 50;           // Keep distance threshold on the right when the front is clear(mm), If it is less than this value, move left and open
uint32_t uoa_strafe_right_max_ms = 1500; // The obstacle has not been cleared after continuously moving right for more than this time. -> Determine it as a wall and turn right(ms)
uint32_t left_dis = 0;                   // left distance
uint32_t front_left_dis = 0;             // left front distance
uint32_t front_right_dis = 0;            // right front distance
uint32_t right_dis = 0;                  // right distance

/* Determine whether the distance in a certain direction is"valid but too close"obstacles */
static uint8_t is_blocked(uint32_t dis)
{
    return (dis != ULTRASOUND_INVALID_DISTANCE) && (dis < shortest_dis);
}

/* Polling order: Left -> left front -> right front -> right -> decision making, Return immediately at every step(non-blocking) */
typedef enum
{
    UOA_SENS_LEFT = 0,
    UOA_SENS_FRONT_LEFT,
    UOA_SENS_FRONT_RIGHT,
    UOA_SENS_RIGHT,
    UOA_DECIDE
} UOA_State_t;

/* After the front becomes clear, Continue panning for how long before switching back to straight ahead(ms), Give the rear wheels time to clear the obstacle */
#define UOA_CLEAR_DELAY_MS 600U

static uint8_t uoa_strafe_dir = 0;           /* Latest translation direction: 4=Shift left 5=Move right 0=none */
static uint32_t uoa_clear_until = 0U;        /* The cut-off time to continue moving after the front is clear(ms) */
static uint32_t uoa_strafe_right_since = 0U; /* The starting time of continuous right shift(ms), 0=Not counting */
static uint8_t uoa_escape_dir = 0U;          /* The translation direction of obstacle avoidance lock this round: 4=Shift left 5=Move right 0=Undecided */

static void UOA_decide(void)
{
    uint8_t fl = is_blocked(front_left_dis);
    uint8_t fr = is_blocked(front_right_dis);
    uint8_t l = is_blocked(left_dis);  /* Is there any obstacle directly to the left? */
    uint8_t r = is_blocked(right_dis); /* Is there any obstacle on the right side? */
    uint32_t now = HAL_GetTick();
    uint8_t dir = 1;

    if (fl || fr) /* As long as there are obstacles ahead */
    {
        if (r && l)
        {
            dir = 6;             /* Both right and left are blocked -> Back */
            uoa_escape_dir = 0U; /* Re-select the avoidance direction */
        }
        else if (r)
        {
            dir = 4;             /* There is an obstacle on the right -> Shift left */
            uoa_escape_dir = 4U; /* Lock this round and avoid to the left, No more swinging back to the right */
        }
        else if (l)
        {
            dir = 5;             /* There is an obstacle on the left -> Move right */
            uoa_escape_dir = 5U; /* Lock this round and avoid to the right */
        }
        else
        {
            /* Both sides are clear, only the front is blocked: Keep the direction locked for this round, Prevent swinging from side to side */
            if (uoa_escape_dir != 0U)
            {
                dir = uoa_escape_dir;
            }
            else
            {
                dir = 5; /* The default priority is to shift right */
                uoa_escape_dir = 5U;
            }
        }

        /* Continuously move right past uoa_strafe_right_max_ms And both sides in front are still blocked -> judged as wall, Turn right instead */
        if (dir == 5U)
        {
            if (fl && fr)
            {
                if (uoa_strafe_right_since == 0U)
                {
                    uoa_strafe_right_since = now;
                }
                else if ((int32_t)(now - uoa_strafe_right_since) >= (int32_t)uoa_strafe_right_max_ms)
                {
                    dir = 3; /* Turn right */
                }
            }
            else
            {
                uoa_strafe_right_since = 0U; /* Only block one side, Ordinary handicap, Just keep moving right */
            }
        }
        else
        {
            uoa_strafe_right_since = 0U; /* Not moving right -> Clear timing */
        }

        Direction_control(dir, 0U);
        uoa_strafe_dir = (dir == 4U || dir == 5U) ? dir : 0U;
        uoa_clear_until = 0U;
    }
    else /* Clear ahead */
    {
        uoa_escape_dir = 0U;         /* This obstacle avoidance is completed, Clear locked pan direction */
        uoa_strafe_right_since = 0U; /* The road ahead has been cleared -> Clear right shift timing */

        /* New: Keep distance to the right —— Continuously monitor the right side when there is no obstacle ahead, If it's too close, move left to distance yourself. */
        uint8_t right_too_close = (right_dis != ULTRASOUND_INVALID_DISTANCE) &&
                                  (right_dis < right_keep_dis);

        if (right_too_close)
        {
            Direction_control(4, 0U); /* Too close to the right -> Shift left, until right_dis >= right_keep_dis */
        }
        else
        {
            /* When the direction of translation encounters another side obstacle, End delay early, Go straight ahead */
            uint8_t dir_blocked = (uoa_strafe_dir == 5U && r) || (uoa_strafe_dir == 4U && l);

            if (uoa_strafe_dir == 0U || dir_blocked)
            {
                Direction_control(1, 0U); /* straight */
                uoa_strafe_dir = 0U;
            }
            else if (uoa_clear_until == 0U)
            {
                uoa_clear_until = now + UOA_CLEAR_DELAY_MS; /* Just became smooth, Start timing */
                Direction_control(uoa_strafe_dir, 0U);      /* Keep panning first */
            }
            else if ((int32_t)(now - uoa_clear_until) < 0)
            {
                Direction_control(uoa_strafe_dir, 0U); /* within the delay window, Continue panning */
            }
            else
            {
                Direction_control(1, 0U); /* Delayed, The rear wheel has left -> straight */
                uoa_strafe_dir = 0U;
            }
        }
    }

    /* Debug print: Serial port assistant 115200, Print one line per decision cycle 4 road distance */
    {
        char msg[80];
        int len = sprintf(msg, "L=%d FL=%d FR=%d R=%d\r\n",
                          (int)left_dis, (int)front_left_dis,
                          (int)front_right_dis, (int)right_dis);
        UOA_debug_print(msg, (uint16_t)len);
    }
}

void UOA()
{
    static UOA_State_t state = UOA_SENS_LEFT;
    uint32_t d;

    switch (state)
    {
    case UOA_SENS_LEFT:
        UltraSound_get_dis(Trig_side_Pin, Trig_side_GPIO_Port, Echo_left_Pin, Echo_left_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            left_dis = d;
            state = UOA_SENS_FRONT_LEFT;
        }
        break;

    case UOA_SENS_FRONT_LEFT:
        UltraSound_get_dis(Trig_front_Pin, Trig_front_GPIO_Port, Echo_front_left_Pin, Echo_front_left_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            front_left_dis = d;
            state = UOA_SENS_FRONT_RIGHT;
        }
        break;

    case UOA_SENS_FRONT_RIGHT:
        UltraSound_get_dis(Trig_front_Pin, Trig_front_GPIO_Port, Echo_front_right_Pin, Echo_front_right_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            front_right_dis = d;
            state = UOA_SENS_RIGHT;
        }
        break;

    case UOA_SENS_RIGHT:
        UltraSound_get_dis(Trig_side_Pin, Trig_side_GPIO_Port, Echo_right_Pin, Echo_right_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            right_dis = d;
            state = UOA_DECIDE;
        }
        break;

    case UOA_DECIDE:
    default:
        UOA_decide();
        state = UOA_SENS_LEFT;
        break;
    }
}
