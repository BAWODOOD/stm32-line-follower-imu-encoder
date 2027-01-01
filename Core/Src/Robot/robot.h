#ifndef ROBOT_H
#define ROBOT_H

#include "main.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern I2C_HandleTypeDef  hi2c2;
extern UART_HandleTypeDef huart1;

/* ======================= Tunable parameters ======================= */

/* Geometry (measure your robot and edit) */
#define WHEEL_RADIUS_M     0.0325f   /* 65 mm wheel */
#define TRACK_WIDTH_M      0.128f    /* centre-to-centre distance of the wheels */

/* Encoder: slotted disc on the wheel axle, one channel, rising edges only */
#define ENC_SLOTS          20u       /* slots per wheel revolution -> edit to your disc */
#define ENC_TICK_S         2.0e-6f   /* TIM2 tick = 72 MHz / (143 + 1) = 500 kHz */
#define ENC_MIN_DT_TICKS   2500u     /* ignore pulses closer than 5 ms (noise) */
#define ENC_TIMEOUT_MS     120u      /* no pulse for this long -> speed = 0 */

/* Speeds (rad/s at the wheel). v = w * r, so 7.7 rad/s is about 0.25 m/s */
//#define BASE_W             7.7f
#define W_MAX              15.0f
#define W_STOP             0.5f      /* below this the wheel is stopped */
#define REMOTE_W           7.0f      /* Bluetooth mode speed */

/* Motor duty (0..999 on TIM3) */
#define DUTY_MAX           999.0f
/* Feed-forward: speed = 0 at DUTY_MIN, speed = W_FULL at DUTY_MAX, linear in between.
   Calibrate with the 'l' / 'r' bench-test commands (wheels off the ground):
   DUTY_MIN = duty where the wheel just starts to turn, W_FULL = speed shown at duty 999.
   The PI loop corrects any error, but keep the feed-forward close or the integrator saturates. */
#define DUTY_MIN           140.0f
#define W_FULL             20.5f

/* Wheel speed PI (duty per rad/s, duty per rad) */
#define SPD_KP             50.0f
#define SPD_KI             500.0f
#define SPD_I_LIMIT        400.0f

/* Steering (1 sensor unit is about 10 mm if adjacent sensors are 20 mm apart) */
//#define TURN_KP            0.4f      /* rad/s per sensor unit */
//#define TURN_KI            0.05f     /* rad/s per (unit * s) */
//#define TURN_KD_H          8.8f      /* rad/s per rad of gyro heading (= Kd * v) */
//#define TURN_BOOST         4.5f      /* extra rad/s when only the outer sensor sees the line */
//#define TURN_I_LIMIT       1.0f      /* rad/s */

/* IMU fusion */
#define GYRO_SIGN          1.0f      /* set -1.0f if the board is mounted so yaw reads backwards */
#define GYRO_LSB_PER_DPS   65.5f     /* +-500 deg/s range */
#define GYRO_CAL_SAMPLES   200
#define FUSE_ALPHA         0.95f     /* weight of the gyro in the fused yaw rate */
#define HEADING_TAU_S      1.0f      /* leak time constant of the integrated heading */

/* Behaviour */
#define LINE_LOST_STOP_MS  3600u
#define TELEMETRY_MS       120u

#define TURN_KP2           0.20f     /* extra gain that grows with |e|: e*|e|*KP2, small on straights, strong on curves */
#define W_MIN_FOLLOW       2.5f      /* while following, no wheel goes below this (a wheel near 0 sticks and restarts late) */
#define FOLLOW_RESET_MS    500u      /* following this long without a spin clears the spin angle and time */
#define D_TERM_MAX         2.0f      /* limit of the heading (damping) term, rad/s */
#define CORNER_HOLD_MS     400u      /* after a corner: heading term off, gyro braking on, for this long */
#define SEARCH_FWD         0.5f      /* line lost: average wheel speed while it turns to look for the line, rad/s (0 = spin on the spot) */
#define SEARCH_TURN        4.5f      /* line lost: differential, each wheel +-, rad/s. 4.5 is about 2.3 rad/s of turning */
#define SEARCH_TURN_RAMP   1.0f      /* the turn grows by this much per second of lost line */
#define SEARCH_TURN_MAX    5.5f
#define SEARCH_SWEEP_RAD   2.0f      /* a search turns at most this far (about 115 deg) each way from where it started, then reverses */
#define W_FOLLOW_MAX       7.5f      /* no wheel above this while following */
#define SLOW_PER_E         0.20f     /* base speed drops by this fraction per unit of |e| */
#define CORNER_KG          1.0f      /* braking of the leftover spin after the corner, turn per rad/s of gyro */
#define DROPOUT_MS         60u       /* a loss shorter than this is a dropout: keep the last wheel commands */
#define SHARP_WINDOW_MS    500u      /* a sample with 3 or more sensors black counts as a sharp corner for this long */
#define CORNER_MAX_MS      4000u     /* give up: stay at a corner (line lost) longer than this */
#define CORNER_MAX_RAD     3.2f      /* give up: turned more than this (about 137 deg) without finding the line = end of track */

/* ======================= Internal types ======================= */

#define MPU_ADDR           (0x68u << 1)
#define DEG2RAD            0.0174533f
#define TWO_PI_F           6.2831853f

#define STALL_RAMP         3000.0f   /* duty per second added while a wheel is stalled */
#define REV_DUTY           600.0f    /* duty while a wheel brakes to reverse */
#define REV_DONE_W         1.0f      /* below this speed the wheel has stopped and starts the other way */
#define REV_MAX_TICKS      10u       /* the reversal brake never lasts longer than this many 10 ms ticks: meas is a magnitude, so after the wheel
                                        crosses zero it still looks fast and the brake could hold 600 duty (about 10 rad/s) for seconds */
#define REV_MIN_REF        3.0f      /* only brake for real reversals, not for a small negative reference */
#define STALL_TICKS        8u        /* 10 ms ticks without encoder pulses before the ramp starts */

#define BASE_W             6.5f
#define TURN_KP            0.28f     /* rad/s per sensor unit */
#define TURN_KI            0.05f     /* rad/s per (unit * s) */
#define TURN_KD_H          6.1f      /* rad/s per rad of gyro heading (= Kd * v) */
#define TURN_BOOST         1.5f
#define TURN_I_LIMIT       1.0f      /* rad/s */

static uint32_t corner_hold;
static uint32_t wide_ms;       /* time since 3 or more sensors saw black at once (capped) */
static bool     search_prev_flag;   /* the previous steering cycle was a search */
static int8_t   sweep_sign;         /* current search direction: +1 right, -1 left */
static bool     spinning;      /* a corner spin is in progress */
static uint32_t follow_ms;     /* time spent following since the last spin */
static uint8_t  sens_bits;      /* S1..S4 as bits 3..0, for telemetry */
static float    seen_e;         /* e at the last sample where the line was visible */
static int8_t   edge_side;     /* last outer sensor that saw the line: -1 = left (S1), +1 = right (S4), 0 = none yet */
static uint32_t corner_ms;
static float    corner_ang;


typedef struct {
    TIM_HandleTypeDef *pwm_tim;
    uint32_t           pwm_ch;
    GPIO_TypeDef      *a_port;
    uint16_t           a_pin;
    GPIO_TypeDef      *b_port;
    uint16_t           b_pin;
    uint32_t           enc_ch;     /* TIM_CHANNEL_2 or TIM_CHANNEL_3 on TIM2 */
    bool               reverse;    /* true if "forward" turns the wheel backwards */
    /* state */
    float              ref;        /* wheel speed setpoint, rad/s, signed */
    float              meas;       /* measured speed magnitude, rad/s */
    float              integ;      /* PI integrator, duty units */
    int8_t             dir;        /* +1 forward, -1 backward */
} Wheel;

typedef struct {
    volatile uint32_t last_cap;
    volatile uint32_t dt;          /* ticks between the last two pulses */
    volatile uint32_t last_ms;
    volatile uint8_t  primed;
} Enc;

enum { RIGHT = 0, LEFT = 1 };

/* Wheel table: edit here if your wiring differs (swap rows, or set .reverse). */
static Wheel wheel[2] = {
	/* RIGHT: EN1 = PB1 = TIM3 CH4, direction B1/B2 (PB14/PB15), Encoder 2 (PA2 = TIM2 CH3) */
    { &htim3, TIM_CHANNEL_4, B1_GPIO_Port, B1_Pin, B2_GPIO_Port, B2_Pin,
      TIM_CHANNEL_3, false, 0.0f, 0.0f, 0.0f, 1 },
	/* LEFT : EN2 = PB0 = TIM3 CH3, direction A1/A2 (PB12/PB13), Encoder 1 (PA1 = TIM2 CH2) */
    { &htim3, TIM_CHANNEL_3, A1_GPIO_Port, A1_Pin, A2_GPIO_Port, A2_Pin,
      TIM_CHANNEL_2, true, 0.0f, 0.0f, 0.0f, 1 },
};

static Enc enc[2];

/* ======================= State ======================= */

static volatile uint32_t tick_ms;
static volatile uint8_t  flag10, flag20;
static volatile uint8_t  imu_flag;
static uint8_t           rx_byte;
static volatile uint8_t  rx_buf[32];              /* received commands, filled by the interrupt */
static volatile uint8_t  rx_head, rx_tail;

static bool     start_on;          /* line-following enabled */
static uint8_t  mode;              /* 0 = line following, 1 = Bluetooth */
static uint8_t  game_mode;         /* 0 = black line, 1 = white line */
static float    last_e, e_int;
static uint32_t lost_ms;
static bool     imu_ok;
static float    gyro_bias;         /* raw counts */
static float    gyro_rad;          /* latest gyro yaw rate, rad/s */
static float    yaw_fused;         /* fused yaw rate, rad/s */
static float    heading;           /* leaky-integrated heading, rad */
static bool     slip;
static uint32_t last_imu_ms;

static char     tx_buf[128];

/* Call once after all MX_..._Init() functions (USER CODE BEGIN 2). */
void Robot_Init(void);

/* Call repeatedly inside while(1) (USER CODE BEGIN 3). Never blocks. */
void Robot_Loop(void);

#endif /* ROBOT_H */
