#include "app_irtracking.h"
#include "app_usart.h"
#include "app_motor.h"
#include "bsp_motor_iic.h"

#define IRTRACK_KP  (50.0f)
#define IRTRACK_KI  (0.5f)
#define IRTRACK_KD  (20.0f)

#define IRR_SPEED   300

/*
 * Sensor logic inversion.
 * Most IR modules: 0=black(line), 1=white(background) -> set to 0.
 * If your module outputs the opposite (0=white, 1=black), set to 1.
 */
#define IR_INVERT   0

/* 1 = sensor mounted at back, car drives in reverse */
#define SENSOR_AT_BACK  0

#if SENSOR_AT_BACK
#define LINE_SPEED   (-IRR_SPEED)
#define LINE_STEER(p)  (-(p))   /* rear: sensor view is mirrored, invert steering */
#else
#define LINE_SPEED    IRR_SPEED
#define LINE_STEER(p)  (p)
#endif

/* Anti-windup: clamp integral to prevent overshoot on long curves */
#define IRTRACK_INTEGRAL_MAX   (200.0f)
#define IRTRACK_INTEGRAL_MIN   (-200.0f)

int   pid_output_irr = 0;
uint8_t turn_flag = 0;

static float pid_ir_calc(int8_t actual)
{
    float output;
    int8_t error;
    static int8_t error_last = 0;
    static float  integral   = 0;

    error    = actual;
    integral += error;

    /* Anti-windup clamping */
    if (integral >  IRTRACK_INTEGRAL_MAX) integral =  IRTRACK_INTEGRAL_MAX;
    if (integral <  IRTRACK_INTEGRAL_MIN) integral =  IRTRACK_INTEGRAL_MIN;

    /* Reset integral on zero-crossing to reduce overshoot */
    if ((error > 0 && error_last < 0) || (error < 0 && error_last > 0)) {
        integral *= 0.5f;
    }

    /* Positional PID */
    output = error * IRTRACK_KP
           + integral * IRTRACK_KI
           + (error - error_last) * IRTRACK_KD;

    error_last = error;
    return output;
}

void line_walking(void)
{
    static int8_t err = 0;
    uint8_t x1, x2, x3, x4, x5, x6, x7, x8;

    x1 = IR_data_number[0];
    x2 = IR_data_number[1];
    x3 = IR_data_number[2];
    x4 = IR_data_number[3];
    x5 = IR_data_number[4];
    x6 = IR_data_number[5];
    x7 = IR_data_number[6];
    x8 = IR_data_number[7];

#if IR_INVERT
    x1 = !x1; x2 = !x2; x3 = !x3; x4 = !x4;
    x5 = !x5; x6 = !x6; x7 = !x7; x8 = !x8;
#endif

    /* Count sensors on the line (0 = black = line) */
    uint8_t black_cnt = (x1 == 0) + (x2 == 0) + (x3 == 0) + (x4 == 0)
                      + (x5 == 0) + (x6 == 0) + (x7 == 0) + (x8 == 0);

    /* ---- Lost-line detection ---- */
    if (black_cnt == 0) {
        /* All white: line completely lost. Stop to prevent spinning.
         * Rate-limited to once per second to avoid log flood. */
        static uint32_t last_lost_log = 0;
        uint32_t now = esp_log_timestamp();
        if (now - last_lost_log >= 1000) {
            ESP_LOGW(TAG, "LINE LOST (all white) [%d%d%d%d%d%d%d%d]",
                     x1,x2,x3,x4,x5,x6,x7,x8);
            last_lost_log = now;
        }
        control_speed(0, 0, 0, 0);
        err = 0;
        pid_output_irr = 0;
        return;
    }
    if (black_cnt == 8) {
        /* All black: at a junction or sensor malfunction. Go straight slow.
         * Rate-limited to once per second. */
        static uint32_t last_allblack_log = 0;
        uint32_t now = esp_log_timestamp();
        if (now - last_allblack_log >= 1000) {
            ESP_LOGW(TAG, "ALL BLACK [%d%d%d%d%d%d%d%d] — junction?",
                     x1,x2,x3,x4,x5,x6,x7,x8);
            last_allblack_log = now;
        }
        err = 0;
        pid_output_irr = (int)(pid_ir_calc(0));
        motion_car_control(LINE_SPEED / 2, 0, LINE_STEER(pid_output_irr));
        return;
    }

    /* ---- Priority judgement ---- */
    uint8_t matched = 0;
    static uint32_t sharp_turn_until = 0;
    uint32_t now = esp_log_timestamp();

    /* If we're in a sharp-turn hold period, keep last error and skip re-eval */
    if (sharp_turn_until) {
        if ((int32_t)(now - sharp_turn_until) < 0) {
            /* Still holding — keep previous err, skip pattern matching */
            goto apply_steering;
        }
        sharp_turn_until = 0;
    }

    /* Priority 1: sharp turn (right angle / acute) */
    if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = -15;
        matched = 1;
        sharp_turn_until = now + 100;  /* hold this steering for 100ms */
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) {
        err = 15;
        matched = 1;
        sharp_turn_until = now + 100;  /* hold this steering for 100ms */
    }
    /* Priority 2: both sides on black — straight */
    else if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) {
        err = 0;
        matched = 1;
        if (turn_flag == 1) turn_flag = 0;
    }
    /* Priority 3: line offset left */
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = -1; matched = 1;
    } else if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = -2; matched = 1;
    } else if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = -8; matched = 1;
    } else if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = -10; matched = 1;
    }
    /* Priority 4: line offset right */
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = 1; matched = 1;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 1 && x8 == 1) {
        err = 2; matched = 1;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 && x7 == 0 && x8 == 1) {
        err = 8; matched = 1;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 0) {
        err = 10; matched = 1;
    }
    /* Priority 5: cross — straight */
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
        err = 0; matched = 1;
    }

    /* Fallback: compute error from center-of-mass of black sensors.
     * Weighted position: leftmost=-7, center=0, rightmost=+7.
     * Handles ANY sensor pattern not explicitly matched above. */
    if (!matched) {
        int sum_pos = 0;
        sum_pos += (x1 == 0) ? -7 : 0;
        sum_pos += (x2 == 0) ? -5 : 0;
        sum_pos += (x3 == 0) ? -3 : 0;
        sum_pos += (x4 == 0) ? -1 : 0;
        sum_pos += (x5 == 0) ?  1 : 0;
        sum_pos += (x6 == 0) ?  3 : 0;
        sum_pos += (x7 == 0) ?  5 : 0;
        sum_pos += (x8 == 0) ?  7 : 0;
        err = (int8_t)(sum_pos / (int)black_cnt);
    }

apply_steering:
    pid_output_irr = (int)(pid_ir_calc((int8_t)err));
    motion_car_control(LINE_SPEED, 0, LINE_STEER(pid_output_irr));

    /* DEBUG: log every ~1s at DEBUG level */
    {
        static int ctrl_cnt = 0;
        if (++ctrl_cnt % 100 == 0) {
            ESP_LOGD(TAG, "CTRL#%d: err=%d pid=%d spd_fb=%d spd_spin=%.1f",
                     ctrl_cnt, (int)err, pid_output_irr,
                     LINE_SPEED, (pid_output_irr / 1000.0f) * CAR_APB);
        }
    }

    /* DEBUG: rate-limited (every ~1s) */
    {
        static int dbg_cnt = 0;
        if (++dbg_cnt >= 500) {
            dbg_cnt = 0;
            ESP_LOGD(TAG, "Sensors: %d%d%d%d%d%d%d%d err=%d pid=%d black=%d %s",
                     x1, x2, x3, x4, x5, x6, x7, x8,
                     (int)err, pid_output_irr, black_cnt,
                     matched ? "(match)" : "(COM)");
        }
    }
}
