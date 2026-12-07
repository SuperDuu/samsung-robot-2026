/**
  ******************************************************************************
  * @file    servo.h
  * @brief   2-mode Servo driver (0-270 deg positional & 360 deg continuous speed)
  *          for the 6 PWM outputs on MainRB (TIM3 CH3/4, TIM12 CH1/2, TIM4 CH3/4).
  *          Requires 50 Hz timer base: PSC = 83, ARR = 19999 -> 1 tick = 1 us.
  ******************************************************************************
  */

#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifdef UNIT_TEST_HOST
#include "mock_hal.h"
#else
#include "main.h"
#endif

#include <stdbool.h>
#include <stdint.h>

#define SERVO_PWM_MIN_US               500U
#define SERVO_PWM_NEUTRAL_US           1500U
#define SERVO_PWM_MAX_US               2500U
#define SERVO_180_MAX_DEG              180.0f
#define SERVO_270_MAX_DEG              270.0f
#define SERVO_CLAMP_DEFAULT_OPEN_DEG   35.0f  /* Physical KẸP VÀO angle on R1 linkage */
#define SERVO_CLAMP_DEFAULT_CLOSE_DEG  0.0f   /* Physical NHẢ RA angle at boot / release */
#define SERVO_CLAMP_LIFT_DELAY_MS      200U   /* Wait 300ms after clamping before lifting */
#define SERVO_CLAMP_LIFT_DURATION_MS   100U   /* Lift upward for 100ms then stop */
#define SERVO_CLAMP_LIFT_SPEED_SIGN    (+1.0f) /* +1.0f = DRIVE_CMD_SERVO1_FWD (Right Stick UP) */
#define SERVO_R1_AUTO_START_HOLD_MS    1000U  /* Hold R1 >1.0s when releasing clamp (35->0 deg) to trigger R2 START */
#define SERVO_R1_AUTO_START_REPEAT_MS  500U   /* Re-send R2 START pulse periodically while continuously held */
#define SERVO_R1_AUTO_START_PULSE_MS   250U   /* Active START burst window (>= 5x20ms RF frames, then clean release) */
#define SERVO_360_DEFAULT_HALF_SPAN_US 500U   /* 1000..2000 us continuous range (pass 1000 for 500..2500 us) */
#define SERVO_DEFAULT_DEADBAND_PCT     2.0f

/* Logical actuator channel mapping on Robot R1:
 *  - SERVO_360_CH1:  SERVO_CH_4 (PB15 - TIM12_CH2, J36) - Continuous 360 #1 (Right Stick UP/DOWN)
 *  - SERVO_360_CH2:  SERVO_CH_5 (PB8  - TIM4_CH3,  J37) - Continuous 360 #2 (Right Stick LEFT/RIGHT)
 *  - SERVO_CLAMP_CH: SERVO_CH_6 (PB9  - TIM4_CH4,  J38) - Positional 180 Clamp (R1 toggle: initial 0 deg <-> open 40 deg)
 */
#define SERVO_360_CH1                  SERVO_CH_4
#define SERVO_360_CH2                  SERVO_CH_5
#define SERVO_CLAMP_CH                 SERVO_CH_6

typedef enum
{
  SERVO_CH_1 = 0U, /* PB0  - TIM3_CH3  (J2)  */
  SERVO_CH_2 = 1U, /* PB1  - TIM3_CH4  (J34) */
  SERVO_CH_3 = 2U, /* PB14 - TIM12_CH1 (J35) */
  SERVO_CH_4 = 3U, /* PB15 - TIM12_CH2 (J36) */
  SERVO_CH_5 = 4U, /* PB8  - TIM4_CH3  (J37) */
  SERVO_CH_6 = 5U, /* PB9  - TIM4_CH4  (J38) */
  SERVO_NUM_CHANNELS = 6U
} Servo_Channel_t;

typedef enum
{
  SERVO_MODE_UNCONFIGURED   = 0U,
  SERVO_MODE_ANGLE_270      = 1U,
  SERVO_MODE_CONTINUOUS_360 = 2U,
  SERVO_MODE_ANGLE_180      = 3U
} Servo_Mode_t;

typedef struct
{
  Servo_Mode_t mode;
  uint16_t     min_us;
  uint16_t     neutral_us;
  uint16_t     max_us;
  float        deadband_pct;
  bool         inverted;
  bool         started;
  uint16_t     current_us;
  float        last_cmd;
} Servo_ChannelState_t;

HAL_StatusTypeDef Servo_Init(TIM_HandleTypeDef *htim3,
                             TIM_HandleTypeDef *htim4,
                             TIM_HandleTypeDef *htim12);

HAL_StatusTypeDef Servo_Config270(Servo_Channel_t ch,
                                  uint16_t min_us,
                                  uint16_t max_us,
                                  bool inverted);

HAL_StatusTypeDef Servo_Config180(Servo_Channel_t ch,
                                  uint16_t min_us,
                                  uint16_t max_us,
                                  bool inverted);

HAL_StatusTypeDef Servo_Config360(Servo_Channel_t ch,
                                  uint16_t neutral_us,
                                  uint16_t half_span_us,
                                  float deadband_pct,
                                  bool inverted);

/* Mode 1: Positional 0.0 .. 270.0 degrees (linearly mapped to min_us..max_us) */
HAL_StatusTypeDef Servo_SetAngle270(Servo_Channel_t ch, float angle_deg);

/* Mode 3: Positional 0.0 .. 180.0 degrees (linearly mapped to min_us..max_us) */
HAL_StatusTypeDef Servo_SetAngle180(Servo_Channel_t ch, float angle_deg);

/* Mode 2: Continuous 360 rotation (-100.0% CCW .. 0.0% stop .. +100.0% CW) */
HAL_StatusTypeDef Servo_SetSpeed360(Servo_Channel_t ch, float speed_pct);

/* Convenience helper for 360 mode: dir > 0 CW, dir < 0 CCW, dir == 0 stop */
HAL_StatusTypeDef Servo_SetDirection360(Servo_Channel_t ch, int8_t dir, float speed_abs_pct);

/* Stops 360 continuous servo at neutral_us, or cuts PWM pulse (0 us) on 270 servo */
HAL_StatusTypeDef Servo_Stop(Servo_Channel_t ch);
void Servo_StopAll360(void);

HAL_StatusTypeDef Servo_WriteRawUs(Servo_Channel_t ch, uint16_t pulse_us);
bool Servo_GetState(Servo_Channel_t ch, Servo_ChannelState_t *out_state);

typedef enum
{
  SERVO_CLAMP_LIFT_IDLE       = 0U,
  SERVO_CLAMP_LIFT_WAIT_CLAMP = 1U,
  SERVO_CLAMP_LIFT_RAISING    = 2U
} Servo_ClampLiftPhase_t;

typedef struct
{
  Servo_ClampLiftPhase_t phase;
  uint32_t               phase_start_ms;
} Servo_ClampLiftSeq_t;

/* Initializes/resets the non-blocking clamp-then-lift sequence state */
void Servo_ClampLiftInit(Servo_ClampLiftSeq_t *seq);

/* Starts 0.7s clamp-grip delay followed by 0.5s lift when clamp closes */
void Servo_ClampLiftTriggerClose(Servo_ClampLiftSeq_t *seq, uint32_t now_ms);

/* Cancels any pending delay or active auto-lift immediately */
void Servo_ClampLiftCancel(Servo_ClampLiftSeq_t *seq);

/* Advances state machine at now_ms; returns true while lift motor must run upward */
bool Servo_ClampLiftStep(Servo_ClampLiftSeq_t *seq, uint32_t now_ms, float *out_lift_dir);

typedef struct
{
  bool     release_hold_armed;
  bool     auto_start_fired;
  bool     pulse_active;
  uint32_t hold_start_ms;
  uint32_t pulse_until_ms;
} Servo_R1ReleaseAuto_t;

/* Initializes/resets the R1 clamp-release >1s auto-START trigger state */
void Servo_R1ReleaseAutoInit(Servo_R1ReleaseAuto_t *seq);
void Servo_R1ReleaseAutoReset(Servo_R1ReleaseAuto_t *seq);

/* Steps R1 long-release trigger at now_ms.
 * Arms ONLY when r1_toggle_to_open is true (transitioning from clamped -> open)
 * and asserts true if held > SERVO_R1_AUTO_START_HOLD_MS (for >= PULSE_MS). */
bool Servo_R1ReleaseAutoStep(Servo_R1ReleaseAuto_t *seq,
                             bool r1_pressed,
                             bool r1_toggle_to_open,
                             uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* INC_SERVO_H_ */
