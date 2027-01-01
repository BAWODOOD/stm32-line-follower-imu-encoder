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
#define LINE_LOST_STOP_MS  1500u
#define TELEMETRY_MS       250u

#define D_TERM_MAX         2.0f      /* limit of the heading (damping) term, rad/s */
#define CORNER_HOLD_MS     400u      /* after a corner: heading term off, gyro braking on, for this long */
#define CORNER_SPIN_W      4.5f      /* each wheel, opposite directions: spin on the spot at a corner, rad/s */
#define CORNER_KG          1.0f      /* braking of the leftover spin after the corner, turn per rad/s of gyro */
#define CORNER_MAX_MS      2500u     /* give up: stay at a corner (line lost) longer than this */
#define CORNER_MAX_RAD     4.0f      /* give up: turned more than this (about 230 deg) without finding the line */
#define CORNER_LOST_MS     40u

/* ======================= Internal types ======================= */

#define MPU_ADDR           (0x68u << 1)
#define DEG2RAD            0.0174533f
#define TWO_PI_F           6.2831853f

#define STALL_RAMP         1500.0f   /* duty per second added while a wheel is stalled */
#define STALL_TICKS        15u       /* 10 ms ticks without encoder pulses before the ramp starts */
#define REV_DUTY           600.0f    /* duty while a wheel brakes to reverse */
#define REV_DONE_W         1.0f      /* below this speed the wheel has stopped and starts the other way */
#define REV_MIN_REF        3.0f      /* only brake for real reversals, not for a small negative reference */

#define BASE_W             6.0f
#define TURN_KP            0.28f     /* rad/s per sensor unit */
#define TURN_KI            0.05f      /* rad/s per (unit * s) */
#define TURN_KD_H          6.1f      /* rad/s per rad of gyro heading (= Kd * v) */
#define TURN_BOOST         3.5f
#define TURN_I_LIMIT       1.0f      /* rad/s */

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

static uint32_t corner_hold;
static int8_t   edge_side;
static bool     spinning;      /* a corner spin is in progress */
static int8_t   spin_dir;      /* latched direction of the current spin: +1 right, -1 left */
static uint32_t corner_ms;
static float    corner_ang;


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

static char     tx_buf[96];

/* Call once after all MX_..._Init() functions (USER CODE BEGIN 2). */
void Robot_Init(void);

/* Call repeatedly inside while(1) (USER CODE BEGIN 3). Never blocks. */
void Robot_Loop(void);

#endif /* ROBOT_H */
