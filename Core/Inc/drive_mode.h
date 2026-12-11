/**
  ******************************************************************************
  * @file    drive_mode.h
  * @brief   Drive modes REGULAR / GLIDE on top of the VESC ADC app.
  *
  * The VESC ADC app keeps driving the motor from throttle (ADC1) and brake (ADC2).
  * This module only changes the VESC's temporary limits (COMM_SET_MCCONF_TEMP,
  * RAM only): max ERPM (speed limit) and the motor current max scale (drive on/off).
  * Inputs are the VESC broadcasts STATUS (ERPM) and STATUS_6 (ADC pin voltages).
  *
  *   REGULAR  speed limit = DRIVE_SPEED_LIMIT_KMH_X10, drive always on.
  *   GLIDE    the speed limit L follows the rider:
  *            - throttle full:     L = speed when full is reached, afterwards only
  *                                 raised when a push makes the scooter faster
  *            - throttle partial:  L sinks, faster the less throttle is given
  *            - released / brake:  L follows the speed down (never above it)
  *            - L below GLIDE_MIN_KMH_X10: no drive at all (current max scale 0)
  *   Both     L is never above DRIVE_SPEED_LIMIT_KMH_X10.
  *
  * Mode switch (button or CAN): only while standing still with throttle released.
  *
  * CAN (standard 11-bit ids, ignored by the VESC core):
  *   DRIVE_CAN_SID_CMD     -> this node, B0: 0 = REGULAR, 1 = GLIDE, 2 = toggle
  *   DRIVE_CAN_SID_STATUS  <- this node, every DRIVE_STATUS_PERIOD_MS and on change:
  *     B0    mode (0 = REGULAR, 1 = GLIDE)
  *     B1    flags, see DRIVE_FLAG_*
  *     B2-3  u16 speed km/h*10
  *     B4-5  u16 active speed limit km/h*10
  *     B6    throttle 0..100 %
  *     B7    rolling counter
  *
  * SPDX-License-Identifier: MIT
  ******************************************************************************
  */
#ifndef DRIVE_MODE_H
#define DRIVE_MODE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Configuration
 * ------------------------------------------------------------------------- */
/* Overall speed limit (both modes) */
#define DRIVE_SPEED_LIMIT_KMH_X10       250

/* CAN ids and publish rate */
#define DRIVE_CAN_SID_CMD               0x200U
#define DRIVE_CAN_SID_STATUS            0x201U
#define DRIVE_STATUS_PERIOD_MS          500U

/* Control loop. VESC Tool: CAN status rate 1 = 50 Hz with STATUS + STATUS_6. */
#define DRIVE_TASK_PERIOD_MS            20U
#define DRIVE_ESC_TIMEOUT_MS            100U   /* STATUS / STATUS_6 older = stale */

/* Standing still: |ERPM| below this for at least this long */
#define DRIVE_STANDSTILL_ERPM           150
#define DRIVE_STANDSTILL_TIME_MS        300U

/* Throttle on ADC1: pin voltages of 0 % and 100 %. Copy them from VESC Tool
   (App Settings -> ADC -> Mapping: ADC1 minimum / maximum voltage). */
#define DRIVE_THROTTLE_MIN_MV           450
#define DRIVE_THROTTLE_MAX_MV           2100
#define DRIVE_THROTTLE_FULL_PCT         95     /* at or above = full throttle */
#define DRIVE_THROTTLE_FULL_HYST_PCT    5      /* full ends below FULL - HYST */
#define DRIVE_THROTTLE_RELEASED_PCT     5      /* at or below = released */

/* Brake on ADC2 is binary */
#define DRIVE_BRAKE_ON_MV               1500

/* Glide */
#define GLIDE_MIN_KMH_X10               20     /* limit below this: no drive (push faster to engage) */
#define GLIDE_RAISE_STEP_KMH_X10        2      /* a push must exceed the limit by this */
#define GLIDE_RAISE_SAMPLES             2      /* ... in this many samples in a row */
#define GLIDE_DECAY_KMH_X10_PER_S       12     /* limit decay at 0 % throttle; scales
                                                  linearly to 0 at 100 %, e.g.
                                                  75 % -> 0.3 km/h/s, 25 % -> 0.9 km/h/s.
                                                  The limit only cuts drive, it never
                                                  brakes: keep this below the coasting
                                                  deceleration (~0.5-1 km/h/s) */

/* Writing the limits to the VESC (each write = 8 frames + 1 ack frame) */
#define DRIVE_WRITE_STEP_KMH_X10        3      /* rewrite when the limit moved this much */
#define DRIVE_WRITE_MIN_INTERVAL_MS     100U
#define DRIVE_ACK_TIMEOUT_MS            150U
#define DRIVE_REFRESH_MS                2000U  /* rewrite anyway (VESC reboot loses them) */
#define DRIVE_CONF_RETRY_MS             500U   /* retry reading the VESC limits */

/* Plausibility of the VESC setup info (the speed limit is computed from it) */
#define DRIVE_WHEEL_MIN_MM              100
#define DRIVE_WHEEL_MAX_MM              500

/* DRIVE_CAN_SID_STATUS B1 */
#define DRIVE_FLAG_GLIDE_DRIVE          0x01U  /* glide: limit high enough, motor may drive */
#define DRIVE_FLAG_REQUEST_REJECTED     0x02U  /* last switch request was refused */
#define DRIVE_FLAG_VESC_ACKED           0x04U  /* VESC acknowledged the current limits */
#define DRIVE_FLAG_ESC_STALE            0x08U  /* no fresh STATUS / STATUS_6 */
#define DRIVE_FLAG_NO_SPEED_LIMIT       0x10U  /* VESC setup unknown/implausible: drive blocked */
#define DRIVE_FLAG_BRAKE                0x20U
#define DRIVE_FLAG_THROTTLE_FULL        0x40U

/* ---------------------------------------------------------------------------
 * Types
 * ------------------------------------------------------------------------- */
typedef enum {
  DRIVE_MODE_REGULAR = 0,
  DRIVE_MODE_GLIDE   = 1,
} drive_mode_t;

typedef enum {
  DRIVE_REQ_REGULAR = 0,
  DRIVE_REQ_GLIDE   = 1,
  DRIVE_REQ_TOGGLE  = 2,
} drive_request_t;

/* Snapshot for printing */
typedef struct {
  drive_mode_t mode;
  bool     conf_read;           /* VESC limits read */
  bool     speed_limit_ok;      /* setup info plausible, speed limit known */
  bool     esc_fresh;           /* STATUS and STATUS_6 fresh */
  bool     standstill;
  bool     drive_enabled;       /* current max scale > 0 is wanted */
  bool     vesc_acked;          /* last write acknowledged and up to date */
  bool     request_rejected;
  bool     throttle_full;
  bool     braking;
  uint8_t  throttle_pct;
  int16_t  throttle_mV;         /* ADC1 */
  int16_t  brake_mV;            /* ADC2 */
  int32_t  erpm;
  int32_t  speed_kmh_x10;
  int32_t  limit_kmh_x10;       /* speed limit wanted right now */
  int32_t  glide_kmh_x10;       /* glide hold speed, also while below GLIDE_MIN */
  int32_t  max_erpm;            /* highest ERPM since boot */
  int32_t  max_kmh_x10;         /* highest speed since boot */
  int32_t  max_mark_kmh_x10;    /* highest speed since drive_mode_mark_max() */
  uint32_t esc_age_ms;          /* age of the older of STATUS / STATUS_6 */
} drive_info_t;

/* ---------------------------------------------------------------------------
 * API (main-loop context only)
 * ------------------------------------------------------------------------- */
void drive_mode_init(uint8_t esc_id);   /* after vesc_can_init(); starts in REGULAR */
void drive_mode_task(void);             /* every main-loop iteration */

/* Ask for a mode change. Applied at once if standing still with throttle released,
   otherwise refused (printed + DRIVE_FLAG_REQUEST_REJECTED). Returns true if the
   requested mode is active afterwards. */
bool drive_mode_request(drive_request_t req, const char *source);

/* vesc_can_sid_handler_t: register with vesc_can_set_sid_handler() */
void drive_mode_on_sid(uint16_t sid, const uint8_t *data, uint8_t len);

void drive_mode_get_info(drive_info_t *info);
void drive_mode_mark_max(void);         /* restart "highest speed since mark" */
drive_mode_t drive_mode_get(void);
const char *drive_mode_name(drive_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* DRIVE_MODE_H */
