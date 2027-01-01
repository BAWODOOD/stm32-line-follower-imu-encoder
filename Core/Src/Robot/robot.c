/*
 * robot.c - Line-following delivery robot (STM32F103C8 "Blue Pill", HAL)
 *
 * Control structure (same approach as the old 4-sensor project, plus encoders + IMU):
 *   - Line position from the 4 comparator outputs        -> steering PD (20 ms)
 *   - Heading from the MPU6050 gyro, fused with the
 *     wheel encoders (complementary filter)              -> D term of the steering PD
 *   - Wheel speed from slotted-disc encoders (TIM2 input capture, period measurement)
 *                                                        -> wheel speed PI (10 ms)
 *   - PWM duty to the L298N (TIM3 CH3/CH4)
 *   - Bluetooth: P = start line following, S = stop, M = remote mode, then F B L R G H I J drive
 *
 * CubeMX settings this file expects (details are in the design document):
 *   Clock          72 MHz (HSE + PLL x9), APB1 /2, debug = Serial Wire (frees PB3, PB4, PA15)
 *   TIM1           internal clock, PSC 71, ARR 999 (1 kHz update), update interrupt ON
 *   TIM2           input capture CH2 (PA1) and CH3 (PA2), rising edge, PSC 143, ARR 65535,
 *                  input filter 8, TIM2 global interrupt ON
 *   TIM3           PWM CH3 (PB0 = EN2) and CH4 (PB1 = EN1), PSC 35, ARR 999 (2 kHz), pulse 0
 *   I2C2           PB10 SCL / PB11 SDA, 100 kHz
 *   USART1         PA9 TX / PA10 RX, 9600 8N1, global interrupt ON
 *   GPIO labels    A1 PB12, A2 PB13, B1 PB14, B2 PB15 (outputs)
 *                  SENSOR1 PA12, SENSOR2 PB4, SENSOR3 PB3, SENSOR4 PA15 (inputs, no pull)
 *                  INT PA3 (EXTI, rising edge, EXTI3 interrupt ON)
 *                  P_LED2 PA6, P_LED1 PA7, LED1 PC13 (outputs)
 *   NVIC priority  TIM2 = 0, EXTI3 = 1, TIM1 update = 2, USART1 = 3 (SysTick stays lowest)
 *
 * Sign convention: turn > 0 means "turn right" (left wheel faster), line error > 0 means
 * the line is on the right. Gyro yaw rate is counter-clockwise positive (Z axis up).
 */

#include "robot.h"

/* ======================= Interrupt callbacks ======================= */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        tick_ms++;
        if ((tick_ms % 10u) == 0u) flag10 = 1;
        if ((tick_ms % 20u) == 0u) flag20 = 1;
    }
}

static void enc_pulse(Enc *e, uint32_t cap)
{
    uint32_t now = HAL_GetTick();
    if (!e->primed) {                       /* first pulse after a stop: just remember it */
        e->last_cap = cap;
        e->last_ms  = now;
        e->primed   = 1;
        return;
    }
    uint32_t dt = (uint16_t)(cap - e->last_cap);   /* 16-bit wrap-around safe */
    if (dt < ENC_MIN_DT_TICKS) return;             /* glitch */
    e->dt       = dt;
    e->last_cap = cap;
    e->last_ms  = now;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2) return;
    for (int i = 0; i < 2; i++) {
        uint32_t ch = wheel[i].enc_ch;
        HAL_TIM_ActiveChannel active = (ch == TIM_CHANNEL_2) ? HAL_TIM_ACTIVE_CHANNEL_2
                                                             : HAL_TIM_ACTIVE_CHANNEL_3;
        if (htim->Channel == active) {
            enc_pulse(&enc[i], HAL_TIM_ReadCapturedValue(htim, ch));
        }
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == INT_Pin) imu_flag = 1;      /* data ready: read it in the main loop */
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        rx_buf[rx_head] = rx_byte;
        rx_head = (uint8_t)((rx_head + 1u) & 31u);
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

/* ======================= Motors ======================= */

static void wheel_dir_pins(Wheel *w, int8_t dir)
{
    bool fwd = (dir > 0);
    if (w->reverse) fwd = !fwd;
    HAL_GPIO_WritePin(w->a_port, w->a_pin, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(w->b_port, w->b_pin, fwd ? GPIO_PIN_SET   : GPIO_PIN_RESET);
}

static void wheel_stop(Wheel *w)
{
    __HAL_TIM_SET_COMPARE(w->pwm_tim, w->pwm_ch, 0);
    HAL_GPIO_WritePin(w->a_port, w->a_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(w->b_port, w->b_pin, GPIO_PIN_RESET);
    w->integ = 0.0f;
    w->dir   = 0;
}

static void stop_all(void)
{
    wheel[LEFT].ref = 0.0f;
    wheel[RIGHT].ref = 0.0f;
    wheel_stop(&wheel[LEFT]);
    wheel_stop(&wheel[RIGHT]);
}

static float measured_speed(int i)
{
    uint32_t now = HAL_GetTick();
    if ((now - enc[i].last_ms) > ENC_TIMEOUT_MS) {
        enc[i].primed = 0;                  /* next pulse only re-arms the timer */
        enc[i].dt = 0;
        return 0.0f;
    }
    uint32_t dt = enc[i].dt;
    if (dt == 0u) return 0.0f;
    return (TWO_PI_F / (float)ENC_SLOTS) / ((float)dt * ENC_TICK_S);
}

/* Inner loop: wheel speed PI + feed-forward, every 10 ms */
static void speed_loop(void)
{
    const float dt = 0.01f;
    bool active = (mode == 1u) || start_on;

    static uint16_t stall_cnt[2];
    static bool     rev_brake[2];
    static uint8_t  rev_cnt[2];

    for (int i = 0; i < 2; i++) {
        Wheel *w = &wheel[i];

        float s = measured_speed(i);
        w->meas += 0.5f * (s - w->meas);            /* light low-pass */

        float rm = fabsf(w->ref);
        if (!active || rm < W_STOP) {
            wheel_stop(w);
            stall_cnt[i] = 0u;
            rev_brake[i] = false;
            continue;
        }

        int8_t dir = (w->ref >= 0.0f) ? 1 : -1;
        if (dir != w->dir) {
            w->dir = dir;
            w->integ = 0.0f;
            wheel_dir_pins(w, dir);
            rev_brake[i] = (w->meas > 2.0f) && (rm >= REV_MIN_REF);   /* still turning the old way: brake first */
            rev_cnt[i]   = 0u;
        }
        if (rev_brake[i]) {
            if (w->meas < REV_DONE_W || ++rev_cnt[i] > REV_MAX_TICKS) {
                rev_brake[i] = false;                /* stopped (or timed out): now run the normal speed loop */
            } else {
                __HAL_TIM_SET_COMPARE(w->pwm_tim, w->pwm_ch, (uint32_t)REV_DUTY);
                continue;
            }
        }

        float e = rm - w->meas;
        if (s > 0.0f) {
            if (stall_cnt[i] > STALL_TICKS) w->integ *= 0.5f;  /* just broke away: halve the breakaway ramp (zeroing it made the wheel stall again and stick-slip) */
            w->integ += SPD_KI * e * dt;
            stall_cnt[i] = 0u;
        } else if (++stall_cnt[i] > STALL_TICKS) {
            w->integ += STALL_RAMP * dt;             /* breakaway ramp: no pulses although a speed is commanded */
        }

        if (w->integ >  SPD_I_LIMIT) w->integ =  SPD_I_LIMIT;
        if (w->integ < -SPD_I_LIMIT) w->integ = -SPD_I_LIMIT;

        float ff   = DUTY_MIN + (rm / W_FULL) * (DUTY_MAX - DUTY_MIN);
        float duty = ff + SPD_KP * e + w->integ;
        if (duty > DUTY_MAX) duty = DUTY_MAX;
        if (duty < 0.0f)     duty = 0.0f;

        __HAL_TIM_SET_COMPARE(w->pwm_tim, w->pwm_ch, (uint32_t)duty);
    }
}

/* ======================= Line sensing (same logic as the old project) ======================= */

static float Position(void)
{
    int r1 = (HAL_GPIO_ReadPin(SENSOR4_GPIO_Port, SENSOR4_Pin) == GPIO_PIN_SET);  /* left-most */
    int r2 = (HAL_GPIO_ReadPin(SENSOR3_GPIO_Port, SENSOR3_Pin) == GPIO_PIN_SET);
    int r3 = (HAL_GPIO_ReadPin(SENSOR2_GPIO_Port, SENSOR2_Pin) == GPIO_PIN_SET);
    int r4 = (HAL_GPIO_ReadPin(SENSOR1_GPIO_Port, SENSOR1_Pin) == GPIO_PIN_SET);  /* right-most */
    int S1, S2, S3, S4;

    if (game_mode == 0u) {          /* black line: comparator output is low on black */
        S1 = !r1; S2 = !r2; S3 = !r3; S4 = !r4;
    } else {                        /* white line */
        S1 = r1;  S2 = r2;  S3 = r3;  S4 = r4;
    }

    sens_bits = (uint8_t)((S1 << 3) | (S2 << 2) | (S3 << 1) | S4);

    if (S1 && !S4)      edge_side = -1;      /* outer-left sensor saw the line last */
    else if (S4 && !S1) edge_side =  1;      /* outer-right sensor saw the line last */
    else if ((S2 || S3) && !S1 && !S4) edge_side = 0;   /* line back under the centre: forget the old edge */

    int sum = S1 + S2 + S3 + S4;
    if (sum >= 3)              wide_ms = 0u;
    else if (wide_ms < 10000u) wide_ms += 20u;
    if (sum == 0) {
        lost_ms += 20u;
        if (edge_side != 0) return (edge_side > 0) ? 3.0f : -3.0f;   /* search towards the side that saw the line last */
        return (seen_e > 0.0f) ? 3.0f : -3.0f;                       /* else towards where the line was last seen */
    }
    lost_ms = 0;

    /* white-line auto switch disabled: with the bar lying along a black line (S1 and S4 both black)
       it would flip to white-line mode and invert every sensor */

    seen_e = ((float)S1 * -3.0f + (float)S2 * -1.0f + (float)S3 * 1.0f + (float)S4 * 3.0f) / (float)sum;
    return seen_e;
}

/* Outer loop: steering, every 20 ms */
static void steering_loop(void)
{
    if (mode != 0u || !start_on) return;

    const float dt = 0.02f;
    float e = Position();

    const float ei_max = (TURN_KI > 0.0f) ? (TURN_I_LIMIT / TURN_KI) : 0.0f;
    if (lost_ms == 0u && fabsf(e) < 3.0f) e_int += e * dt;   /* no integrating while the line is lost or stuck on an outer sensor (windup made it overshoot) */
    else if (lost_ms > 0u) e_int *= 0.95f;                  /* forget the old curve while searching */
    if (e_int >  ei_max) e_int =  ei_max;
    if (e_int < -ei_max) e_int = -ei_max;

    /* No spin in place any more. When the line is gone the robot keeps driving forward on an arc towards the
       side where the line was last seen. The turn gets tighter the longer the line stays lost, and the side is
       re-read every 20 ms, so the moment any sensor sees the line the normal follower takes over again
       (an edge sensor on the other side simply steers back). */
    bool lost   = (lost_ms > 0u);
    if (lost && lost_ms < DROPOUT_MS) return;                    /* short dropout: keep the last wheel commands */
    bool search = lost;                                          /* lost for longer than a dropout */
    spinning = search;                                           /* for telemetry (p flag) */
    bool searching_prev = search_prev_flag;
    search_prev_flag = search;

    if (search) {
        corner_hold = CORNER_HOLD_MS;
        corner_ms  += 20u;
        corner_ang += gyro_rad * dt;
        follow_ms   = 0u;
    } else {
        follow_ms += 20u;
        if (follow_ms >= FOLLOW_RESET_MS) { corner_ms = 0u; corner_ang = 0.0f; }   /* a real recovery, not a glimpse */
        if (corner_hold > 0u) corner_hold = (corner_hold > 20u) ? (corner_hold - 20u) : 0u;
    }

    float wl, wr;
    if (search) {
        uint32_t ts = lost_ms - DROPOUT_MS;                      /* ms since the search began */
        /* Sweep: first towards the side the line was last seen. If the robot has turned SEARCH_SWEEP_RAD that way without
           finding it, reverse and sweep the other way up to the same angle, and so on. The angle limit (not a time) keeps
           the robot from turning all the way round and driving back along the track. */
        if (!searching_prev) sweep_sign = (e > 0.0f) ? 1 : -1;   /* +1: turn right, -1: turn left */
        float turned = -corner_ang;                              /* net angle since the last stable following, + = turned right */
        if (sweep_sign > 0 && turned >=  SEARCH_SWEEP_RAD) sweep_sign = -1;
        else if (sweep_sign < 0 && turned <= -SEARCH_SWEEP_RAD) sweep_sign = 1;
        float dir  = (float)sweep_sign;
        float t    = (float)ts * 0.001f;                         /* seconds lost: the turn tightens a little with time */
        float fwd  = SEARCH_FWD;
        float trn  = SEARCH_TURN + SEARCH_TURN_RAMP * t;
        if (trn > SEARCH_TURN_MAX) trn = SEARCH_TURN_MAX;
        wl = fwd + dir * trn;
        wr = fwd - dir * trn;
    } else {
        float d_term = 0.0f;
        if (corner_hold > 0u) {
            heading = 0.0f;                              /* clean heading for the next straight */
            d_term  = CORNER_KG * gyro_rad;              /* brake the leftover turn */
        } else {
            d_term = TURN_KD_H * heading;
        }
        if (d_term >  D_TERM_MAX) d_term =  D_TERM_MAX;
        if (d_term < -D_TERM_MAX) d_term = -D_TERM_MAX;
        if (corner_hold == 0u) d_term *= (1.0f - fabsf(e) / 3.0f);   /* heading spring fades out as the line nears the edge: on a curve it fought the sensors */

        float turn = TURN_KP * e + TURN_KP2 * e * fabsf(e) + TURN_KI * e_int + d_term;
        if (e >= 3.0f)       turn += TURN_BOOST;         /* line only under an outer sensor: steer back hard */
        else if (e <= -3.0f) turn -= TURN_BOOST;
        float base = BASE_W * (1.0f - SLOW_PER_E * fabsf(e));   /* slow down as the line moves to the edge */
        wl = base + turn;
        wr = base - turn;
        if (wl < W_MIN_FOLLOW) wl = W_MIN_FOLLOW;
        if (wr < W_MIN_FOLLOW) wr = W_MIN_FOLLOW;
        if (wl > W_FOLLOW_MAX) wl = W_FOLLOW_MAX;        /* no speed burst after a hard steer */
        if (wr > W_FOLLOW_MAX) wr = W_FOLLOW_MAX;
    }

    last_e = e;

    if (wl >  W_MAX) wl =  W_MAX;
    if (wl < -W_MAX) wl = -W_MAX;
    if (wr >  W_MAX) wr =  W_MAX;
    if (wr < -W_MAX) wr = -W_MAX;
    wheel[LEFT].ref  = wl;
    wheel[RIGHT].ref = wr;

    /* Stop when the line is lost, or when it was not found again after a long or full turn.
       lost_ms alone is not enough: a flicker of one sensor resets it. */
    if (lost_ms >= LINE_LOST_STOP_MS || corner_ms >= CORNER_MAX_MS || fabsf(corner_ang) >= CORNER_MAX_RAD) {
        start_on = false;
        stop_all();
    }
}

/* ======================= IMU ======================= */

static bool imu_mem_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c2, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10) == HAL_OK;
}

static bool imu_mem_read(uint8_t reg, uint8_t *buf, uint8_t n)
{
    return HAL_I2C_Mem_Read(&hi2c2, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, n, 10) == HAL_OK;
}

static bool mpu_write(uint8_t reg, uint8_t val) { return imu_mem_write(reg, val); }

static bool mpu_read_gz(int16_t *raw)
{
    uint8_t b[2];
    if (!imu_mem_read(0x47, b, 2)) return false;
    *raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
    return true;
}

static void imu_init(void)
{
    uint8_t who = 0;
    imu_ok = false;

    mpu_write(0x6B, 0x80);                 /* reset */
    HAL_Delay(100);
    mpu_write(0x6B, 0x01);                 /* wake, clock = gyro X PLL */
    HAL_Delay(10);
    mpu_write(0x1A, 0x03);                 /* DLPF 42 Hz */
    mpu_write(0x19, 9);                    /* 1 kHz / (1 + 9) = 100 Hz */
    mpu_write(0x1B, 0x08);                 /* +-500 deg/s */
    mpu_write(0x37, 0x10);                 /* INT cleared on any read */
    mpu_write(0x38, 0x01);                 /* data-ready interrupt */

    if (!imu_mem_read(0x75, &who, 1)) return;
    /* a genuine MPU6050 answers 0x68; some clones answer 0x70/0x72 but behave the same here */
    imu_ok = true;

    /* Gyro bias: robot must be still */
    float sum = 0.0f;
    int n = 0;
    for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
        int16_t raw;
        HAL_Delay(10);
        if (mpu_read_gz(&raw)) { sum += (float)raw; n++; }
    }
    gyro_bias = (n > 0) ? (sum / (float)n) : 0.0f;
}

static void imu_service(uint32_t now)
{
    /* Use the data-ready interrupt; fall back to polling if the INT wire is missing. */
    if (!imu_flag && (now - last_imu_ms) < 15u) return;
    imu_flag = 0;
    if (!imu_ok) return;

    int16_t raw;
    if (!mpu_read_gz(&raw)) return;

    float dt = (float)(now - last_imu_ms) * 0.001f;
    last_imu_ms = now;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.05f)  dt = 0.05f;

    gyro_rad = GYRO_SIGN * ((float)raw - gyro_bias) / GYRO_LSB_PER_DPS * DEG2RAD;

    /* Yaw rate from the wheels: right wheel faster than left turns the robot left (CCW). */
    float wl = wheel[LEFT].meas  * (float)wheel[LEFT].dir;
    float wr = wheel[RIGHT].meas * (float)wheel[RIGHT].dir;
    float yaw_enc = (wr - wl) * WHEEL_RADIUS_M / TRACK_WIDTH_M;

    yaw_fused = FUSE_ALPHA * gyro_rad + (1.0f - FUSE_ALPHA) * yaw_enc;
    slip = (fabsf(gyro_rad - yaw_enc) > 1.0f) && (fabsf(wl) + fabsf(wr) > 2.0f);

    if (start_on && mode == 0u) {
        heading += (yaw_fused - heading / HEADING_TAU_S) * dt;   /* leaky integration */
    } else {
        heading = 0.0f;
    }
}

/* ======================= User interface ======================= */

static void set_start(bool on)
{
    start_on = on;
    if (on) {
        e_int = 0.0f; heading = 0.0f; lost_ms = 0; last_e = 0.0f; game_mode = 0; corner_ms = 0u; corner_ang = 0.0f; corner_hold = 0u; edge_side = 0; seen_e = 0.0f; spinning = false; follow_ms = 0u; search_prev_flag = false; sweep_sign = 1; wide_ms = 10000u;
    } else {
        stop_all();
    }
    HAL_GPIO_WritePin(P_LED1_GPIO_Port, P_LED1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void set_mode(uint8_t m)
{
    mode = m;
    set_start(false);
    HAL_GPIO_WritePin(P_LED2_GPIO_Port, P_LED2_Pin, (m == 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Bluetooth drive commands (mode M). R/L turn the robot to the right/left as seen from behind. */
static void remote_command(uint8_t c)
{
    const float v = REMOTE_W;
    float l = 0.0f, r = 0.0f;

    switch (c) {
        case 'F': l =  v;        r =  v;        break;   /* forward */
        case 'B': l = -v;        r = -v;        break;   /* backward */
        case 'R': l =  v;        r = -v;        break;   /* spin right */
        case 'L': l = -v;        r =  v;        break;   /* spin left */
        case 'G': l =  0.3f * v; r =  v;        break;   /* forward left */
        case 'H': l =  v;        r =  0.3f * v; break;   /* forward right */
        case 'I': l = -0.3f * v; r = -v;        break;   /* backward left */
        case 'J': l = -v;        r = -0.3f * v; break;   /* backward right */
        case 'l': l =  v;        r =  0.0f;     break;   /* wheel test: left wheel only */
        case 'r': l =  0.0f;     r =  v;        break;   /* wheel test: right wheel only */
        default:  break;                                 /* 'S' and anything else: stop */
    }
    wheel[LEFT].ref  = l;
    wheel[RIGHT].ref = r;
}

static void telemetry(uint32_t now)
{
    static uint32_t last;
    if ((now - last) < TELEMETRY_MS) return;
    last = now;
    if (!start_on && mode == 0u) return;
    if (huart1.gState != HAL_UART_STATE_READY) return;

    int n = snprintf(tx_buf, sizeof(tx_buf), "e%d g%d h%d L%d/%d R%d/%d s%d b%d%d%d%d p%d w%d\r\n",
                     (int)(last_e * 10.0f), (int)(gyro_rad * 100.0f), (int)(heading * 100.0f),
                     (int)(wheel[LEFT].ref * 10.0f),  (int)(wheel[LEFT].meas * 10.0f),
                     (int)(wheel[RIGHT].ref * 10.0f), (int)(wheel[RIGHT].meas * 10.0f),
                     slip ? 1 : 0,
                     (sens_bits >> 3) & 1, (sens_bits >> 2) & 1, (sens_bits >> 1) & 1, sens_bits & 1,
                     spinning ? 1 : 0,
                     (wide_ms <= SHARP_WINDOW_MS) ? 1 : 0);
    if (n > 0) HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_buf, (uint16_t)n);
}

/* ======================= Public API ======================= */

void Robot_Init(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    stop_all();

    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);
    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

    /* Keep the robot still while the gyro bias is measured (LED2 + LED3 on) */
    HAL_GPIO_WritePin(P_LED2_GPIO_Port, P_LED2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(P_LED1_GPIO_Port, P_LED1_Pin, GPIO_PIN_SET);
    imu_init();
    HAL_GPIO_WritePin(P_LED2_GPIO_Port, P_LED2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(P_LED1_GPIO_Port, P_LED1_Pin, GPIO_PIN_RESET);

    last_imu_ms = HAL_GetTick();
    HAL_TIM_Base_Start_IT(&htim1);          /* starts the 1 kHz control tick */
}

void Robot_Loop(void)
{
    uint32_t now = HAL_GetTick();

    static uint32_t t_beat;
    if ((now - t_beat) >= 500u) { t_beat = now; HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin); }

    while (rx_tail != rx_head) {
		uint8_t c = rx_buf[rx_tail];
		rx_tail = (uint8_t)((rx_tail + 1u) & 31u);

		if (c == '\r' || c == '\n' || c == ' ') continue;          /* terminal line ending: ignore */
		if      (c == 'P') { set_mode(0u); set_start(true); }      /* start line following */
		else if (c == 'M') { set_mode(1u); }                       /* remote drive mode */
		else if (c == 'S') { set_start(false); wheel[LEFT].ref = 0.0f; wheel[RIGHT].ref = 0.0f; }
		else if (mode == 1u) { remote_command(c); }
	}

    imu_service(now);

    if (flag20) { flag20 = 0; steering_loop(); }
    if (flag10) { flag10 = 0; speed_loop(); }

    telemetry(now);
}
