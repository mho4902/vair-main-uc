/**
  ******************************************************************************
  * @file    drive_mode.c
  * @brief   Drive modes REGULAR / GLIDE: speed limit and drive enable written to
  *          the VESC as temporary limits. See drive_mode.h for the behaviour.
  *
  * Data flow (every DRIVE_TASK_PERIOD_MS):
  *   STATUS (ERPM) + STATUS_6 (ADC1 throttle, ADC2 brake)   -> inputs_update()
  *   glide limit L                                          -> glide_update()
  *   wanted {max ERPM, drive on/off}                        -> wanted_update()
  *   COMM_SET_MCCONF_TEMP when the wanted limits changed    -> limits_sync()
  *
  * Only max_erpm and current_max_scale are changed. All other temporary limits
  * are written back exactly as they were read from the VESC at start-up.
  *
  * SPDX-License-Identifier: MIT
  ******************************************************************************
  */
#include "drive_mode.h"

#include <stdio.h>

#include "main.h"
#include "vesc_can.h"

/* ---------------------------------------------------------------------------
 * Private data
 * ------------------------------------------------------------------------- */
#define PI_F  3.14159265f

static uint8_t      s_esc_id = 0;
static drive_mode_t s_mode   = DRIVE_MODE_REGULAR;

/* VESC limits read at start-up */
static bool     s_conf_read      = false;
static bool     s_speed_limit_ok = false;     /* setup info plausible */
static vesc_can_mcconf_temp_t s_base;          /* written back unchanged */
static float    s_drive_scale    = 1.0f;      /* current_max_scale while driving */
static float    s_erpm_per_kmh_x10 = 0.0f;    /* ERPM for 0.1 km/h */
static float    s_limit_erpm     = 0.0f;      /* DRIVE_SPEED_LIMIT_KMH_X10 in ERPM */
static uint32_t s_conf_req_tick  = 0;

/* Inputs, refreshed every task period */
static bool     s_esc_fresh      = false;
static uint32_t s_esc_age_ms     = UINT32_MAX;
static int32_t  s_erpm           = 0;
static int16_t  s_throttle_mV    = 0;
static int16_t  s_brake_mV       = 0;
static uint8_t  s_throttle_pct   = 0;
static bool     s_throttle_full  = false;
static bool     s_braking        = false;
static uint32_t s_standstill_since = 0;       /* 0 = moving or unknown */
static bool     s_standstill     = false;

/* Glide */
static float    s_glide_erpm     = 0.0f;      /* glide speed limit L */
static uint8_t  s_raise_count    = 0;
static bool     s_prev_hold      = false;

/* Wanted limits */
static float    s_want_erpm      = 0.0f;
static bool     s_want_drive     = false;

/* Limit writes */
static bool     s_ever_sent      = false;
static float    s_sent_erpm      = 0.0f;
static bool     s_sent_drive     = false;
static uint32_t s_sent_tick      = 0;
static bool     s_ack_pending    = false;
static bool     s_acked          = false;     /* last write acknowledged */
static bool     s_in_sync        = false;     /* acknowledged and equal to wanted */

/* Status frame, requests, statistics */
static uint32_t s_task_tick      = 0;
static uint32_t s_publish_tick   = 0;
static bool     s_publish_now    = false;
static uint8_t  s_counter        = 0;
static bool     s_request_rejected = false;
static int32_t  s_max_erpm_boot  = 0;
static int32_t  s_max_erpm_mark  = 0;

/* ---------------------------------------------------------------------------
 * Helpers
 * ------------------------------------------------------------------------- */
static uint32_t tick_now(void)
{
  uint32_t t = HAL_GetTick();
  return (t == 0U) ? 1U : t;   /* 0 means "never" */
}

/* true if tick t (0 = never) is at or after `since` */
static bool tick_after(uint32_t t, uint32_t since)
{
  return (t != 0U) && ((uint32_t)(t - since) < 0x80000000UL);
}

static uint32_t age_ms(uint32_t tick, uint32_t now)
{
  return (tick == 0U) ? UINT32_MAX : (uint32_t)(now - tick);
}

static float abs_f(float v)
{
  return (v < 0.0f) ? -v : v;
}

static float kmh_x10_to_erpm(int32_t kmh_x10)
{
  return (float)kmh_x10 * s_erpm_per_kmh_x10;
}

/* 0 if the setup info is unknown */
static int32_t erpm_to_kmh_x10(float erpm)
{
  if (!s_speed_limit_ok)
  {
    return 0;
  }
  float v = erpm / s_erpm_per_kmh_x10;
  return (int32_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static void print_x10(int32_t v)
{
  uint32_t a = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
  printf("%s%lu.%lu", (v < 0) ? "-" : "", (unsigned long)(a / 10U), (unsigned long)(a % 10U));
}

/* ---------------------------------------------------------------------------
 * VESC limits read at start-up
 * ------------------------------------------------------------------------- */
static void conf_apply(const vesc_can_mcconf_temp_t *c)
{
  s_base      = *c;
  s_conf_read = true;

  /* If this board restarted in GLIDE, the VESC still holds a 0 scale */
  s_drive_scale = (c->current_max_scale > 0.01f) ? c->current_max_scale : 1.0f;

  /* Float compares are false for NaN, so garbage counts as implausible */
  bool ok = (c->motor_poles >= 2U) && ((c->motor_poles & 1U) == 0U) &&
            (c->gear_ratio > 0.05f) && (c->gear_ratio < 50.0f) &&
            (c->wheel_diameter >= ((float)DRIVE_WHEEL_MIN_MM / 1000.0f)) &&
            (c->wheel_diameter <= ((float)DRIVE_WHEEL_MAX_MM / 1000.0f));
  if (ok)
  {
    /* ERPM per m/s = pole pairs * gear ratio * 60 / (pi * d), as the VESC's
       COMM_SET_MCCONF_TEMP_SETUP; 0.1 km/h = 1/36 m/s */
    float erpm_per_mps = ((float)c->motor_poles / 2.0f) * c->gear_ratio * 60.0f /
                         (PI_F * c->wheel_diameter);
    s_erpm_per_kmh_x10 = erpm_per_mps / 36.0f;
    s_limit_erpm       = kmh_x10_to_erpm(DRIVE_SPEED_LIMIT_KMH_X10);
  }
  s_speed_limit_ok = ok;

  int32_t wheel_mm = ((c->wheel_diameter > 0.0f) && (c->wheel_diameter < 10.0f))
                     ? (int32_t)(c->wheel_diameter * 1000.0f + 0.5f) : -1;
  int32_t gear_x1000 = ((c->gear_ratio > 0.0f) && (c->gear_ratio < 1000.0f))
                       ? (int32_t)(c->gear_ratio * 1000.0f + 0.5f) : -1;
  printf("drive: ESC %u setup: %u poles, gear ", s_esc_id, c->motor_poles);
  if (gear_x1000 >= 0)
  {
    printf("%ld.%03ld", (long)(gear_x1000 / 1000), (long)(gear_x1000 % 1000));
  }
  else
  {
    printf("?");
  }
  printf(", wheel %ld mm\r\n", (long)wheel_mm);
  if (ok)
  {
    printf("drive: speed limit ");
    print_x10(DRIVE_SPEED_LIMIT_KMH_X10);
    printf(" km/h = %ld ERPM (ESC max ERPM was %ld)\r\n", (long)(s_limit_erpm + 0.5f),
           (long)c->max_erpm);
  }
  else
  {
    printf("drive: !! setup info implausible (wheel must be %u..%u mm): speed limit unknown,\r\n"
           "drive: !! MOTOR DRIVE BLOCKED. Set it in VESC Tool and restart this board.\r\n",
           (unsigned)DRIVE_WHEEL_MIN_MM, (unsigned)DRIVE_WHEEL_MAX_MM);
  }
}

static void conf_poll(uint32_t now)
{
  const vesc_can_node_t *n = vesc_can_get_node(s_esc_id);

  if ((s_conf_req_tick != 0U) && (n != NULL) && tick_after(n->mcconf_tick, s_conf_req_tick))
  {
    conf_apply(&n->mcconf);
    return;
  }
  if ((s_conf_req_tick == 0U) || ((uint32_t)(now - s_conf_req_tick) >= DRIVE_CONF_RETRY_MS))
  {
    s_conf_req_tick = now;
    (void)vesc_can_request_mcconf_temp(s_esc_id);
  }
}

/* ---------------------------------------------------------------------------
 * Control
 * ------------------------------------------------------------------------- */
static void inputs_update(uint32_t now)
{
  const vesc_can_node_t *n = vesc_can_get_node(s_esc_id);
  uint32_t age1 = (n != NULL) ? age_ms(n->status_tick, now) : UINT32_MAX;
  uint32_t age6 = (n != NULL) ? age_ms(n->status6_tick, now) : UINT32_MAX;

  s_esc_age_ms = (age1 > age6) ? age1 : age6;
  s_esc_fresh  = (s_esc_age_ms < DRIVE_ESC_TIMEOUT_MS);
  if (n != NULL)
  {
    s_erpm        = n->erpm;
    s_throttle_mV = n->adc1_mV;
    s_brake_mV    = n->adc2_mV;
  }

  int32_t pct = (((int32_t)s_throttle_mV - DRIVE_THROTTLE_MIN_MV) * 100) /
                (DRIVE_THROTTLE_MAX_MV - DRIVE_THROTTLE_MIN_MV);
  pct = (pct < 0) ? 0 : ((pct > 100) ? 100 : pct);
  s_throttle_pct = (uint8_t)pct;
  s_braking      = (s_brake_mV > DRIVE_BRAKE_ON_MV);

  if (!s_esc_fresh)
  {
    s_throttle_full = false;
  }
  else if (s_throttle_full)
  {
    s_throttle_full = (pct >= (DRIVE_THROTTLE_FULL_PCT - DRIVE_THROTTLE_FULL_HYST_PCT));
  }
  else
  {
    s_throttle_full = (pct >= DRIVE_THROTTLE_FULL_PCT);
  }

  bool still = s_esc_fresh && (s_erpm > -DRIVE_STANDSTILL_ERPM) && (s_erpm < DRIVE_STANDSTILL_ERPM);
  if (!still)
  {
    s_standstill_since = 0;
  }
  else if (s_standstill_since == 0U)
  {
    s_standstill_since = now;
  }
  s_standstill = still && ((uint32_t)(now - s_standstill_since) >= DRIVE_STANDSTILL_TIME_MS);

  if (s_esc_fresh)
  {
    if (s_erpm > s_max_erpm_boot)
    {
      s_max_erpm_boot = s_erpm;
    }
    if (s_erpm > s_max_erpm_mark)
    {
      s_max_erpm_mark = s_erpm;
    }
  }
}

/* Glide speed limit L (s_glide_erpm). It only rises at full throttle, so the
   motor never makes the scooter faster on its own: the VESC holds slightly below
   max ERPM (current fades out from "ERPM Limit Start" * max ERPM). */
static void glide_update(uint32_t dt_ms)
{
  float erpm_pos = (s_erpm > 0) ? (float)s_erpm : 0.0f;
  bool hold = s_esc_fresh && s_speed_limit_ok && s_throttle_full && !s_braking;

  if (!s_esc_fresh || !s_speed_limit_ok)
  {
    s_glide_erpm = 0.0f;                         /* blind: no drive */
    s_raise_count = 0;
  }
  else if (s_braking || (s_throttle_pct <= DRIVE_THROTTLE_RELEASED_PCT))
  {
    if (s_glide_erpm > erpm_pos)
    {
      s_glide_erpm = erpm_pos;                   /* follow the speed down */
    }
    s_raise_count = 0;
  }
  else if (hold)
  {
    if (!s_prev_hold)
    {
      s_glide_erpm = erpm_pos;                   /* hold the speed reached now */
      s_raise_count = 0;
    }
    else if (erpm_pos > (s_glide_erpm + kmh_x10_to_erpm(GLIDE_RAISE_STEP_KMH_X10)))
    {
      if (++s_raise_count >= GLIDE_RAISE_SAMPLES)
      {
        s_glide_erpm = erpm_pos;                 /* pushed faster: hold that */
        s_raise_count = 0;
      }
    }
    else
    {
      s_raise_count = 0;
    }
  }
  else
  {
    /* Partial throttle: sink, the faster the less throttle */
    float decay = kmh_x10_to_erpm(GLIDE_DECAY_KMH_X10_PER_S) *
                  ((float)(100U - s_throttle_pct) / 100.0f) * ((float)dt_ms / 1000.0f);
    s_glide_erpm = (s_glide_erpm > decay) ? (s_glide_erpm - decay) : 0.0f;
    s_raise_count = 0;
  }

  if (s_glide_erpm > s_limit_erpm)
  {
    s_glide_erpm = s_limit_erpm;
  }
  s_prev_hold = hold;
}

static void wanted_update(void)
{
  if (!s_speed_limit_ok)
  {
    s_want_drive = false;                        /* never drive without a speed limit */
    s_want_erpm  = s_base.max_erpm;
  }
  else if (s_mode == DRIVE_MODE_REGULAR)
  {
    s_want_drive = true;
    s_want_erpm  = s_limit_erpm;
  }
  else
  {
    float min_erpm = kmh_x10_to_erpm(GLIDE_MIN_KMH_X10);
    s_want_drive = (s_glide_erpm >= min_erpm);
    /* A tiny max ERPM would still give full current at standstill, hence the
       drive switch; while off, keep the value constant to avoid useless writes */
    s_want_erpm  = s_want_drive ? s_glide_erpm : min_erpm;
  }
}

static void limits_sync(uint32_t now)
{
  if (!s_conf_read)
  {
    return;
  }

  if (s_ack_pending)
  {
    const vesc_can_node_t *n = vesc_can_get_node(s_esc_id);
    if ((n != NULL) && tick_after(n->mcconf_ack_tick, s_sent_tick))
    {
      s_ack_pending = false;
      s_acked = true;
    }
    else if ((uint32_t)(now - s_sent_tick) >= DRIVE_ACK_TIMEOUT_MS)
    {
      s_ack_pending = false;
      s_acked = false;                           /* resend below */
    }
    else
    {
      return;
    }
  }

  bool changed = !s_ever_sent || !s_acked || (s_want_drive != s_sent_drive) ||
                 (abs_f(s_want_erpm - s_sent_erpm) >= kmh_x10_to_erpm(DRIVE_WRITE_STEP_KMH_X10)) ||
                 (!s_speed_limit_ok && (s_want_erpm != s_sent_erpm));
  s_in_sync = s_acked && !changed;

  uint32_t since = (uint32_t)(now - s_sent_tick);
  if (!changed && (since < DRIVE_REFRESH_MS))
  {
    return;
  }
  /* Rate limit; slower while the ESC is silent (TX may not even be acknowledged) */
  if (s_ever_sent && (since < (s_esc_fresh ? DRIVE_WRITE_MIN_INTERVAL_MS : DRIVE_CONF_RETRY_MS)))
  {
    return;
  }

  vesc_can_mcconf_temp_t conf = s_base;
  conf.max_erpm          = s_want_erpm;
  conf.current_max_scale = s_want_drive ? s_drive_scale : 0.0f;

  s_ever_sent  = true;
  s_sent_tick  = now;
  s_sent_erpm  = s_want_erpm;
  s_sent_drive = s_want_drive;
  s_acked      = false;
  s_in_sync    = false;
  s_ack_pending = vesc_can_set_mcconf_temp(s_esc_id, &conf);
}

static uint8_t status_flags(void)
{
  uint8_t f = 0;
  if ((s_mode == DRIVE_MODE_GLIDE) && s_want_drive) { f |= DRIVE_FLAG_GLIDE_DRIVE; }
  if (s_request_rejected)                           { f |= DRIVE_FLAG_REQUEST_REJECTED; }
  if (s_in_sync)                                    { f |= DRIVE_FLAG_VESC_ACKED; }
  if (!s_esc_fresh)                                 { f |= DRIVE_FLAG_ESC_STALE; }
  if (!s_speed_limit_ok)                            { f |= DRIVE_FLAG_NO_SPEED_LIMIT; }
  if (s_braking)                                    { f |= DRIVE_FLAG_BRAKE; }
  if (s_throttle_full)                              { f |= DRIVE_FLAG_THROTTLE_FULL; }
  return f;
}

static int32_t limit_kmh_x10(void)
{
  if (!s_speed_limit_ok || !s_want_drive)
  {
    return 0;
  }
  return erpm_to_kmh_x10(s_want_erpm);
}

static void publish(void)
{
  int32_t speed = s_esc_fresh ? erpm_to_kmh_x10((float)s_erpm) : 0;
  int32_t limit = limit_kmh_x10();
  speed = (speed < 0) ? 0 : ((speed > 0xFFFF) ? 0xFFFF : speed);
  limit = (limit < 0) ? 0 : ((limit > 0xFFFF) ? 0xFFFF : limit);

  uint8_t d[8];
  d[0] = (uint8_t)s_mode;
  d[1] = status_flags();
  d[2] = (uint8_t)(speed >> 8);
  d[3] = (uint8_t)speed;
  d[4] = (uint8_t)(limit >> 8);
  d[5] = (uint8_t)limit;
  d[6] = s_throttle_pct;
  d[7] = s_counter++;
  (void)vesc_can_send_sid(DRIVE_CAN_SID_STATUS, d, sizeof(d));
}

/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */
void drive_mode_init(uint8_t esc_id)
{
  uint32_t now = tick_now();
  s_esc_id       = esc_id;
  s_mode         = DRIVE_MODE_REGULAR;
  s_task_tick    = now;
  s_publish_tick = now;
  /* The VESC limits are requested from drive_mode_task(), retried until the
     ESC answers, then the REGULAR limits are written. */
}

void drive_mode_task(void)
{
  uint32_t now = tick_now();

  if (!s_conf_read)
  {
    conf_poll(now);
  }

  uint32_t dt = (uint32_t)(now - s_task_tick);
  if (dt >= DRIVE_TASK_PERIOD_MS)
  {
    s_task_tick = now;
    if (dt > 500U)
    {
      dt = 500U;                                 /* main loop was blocked */
    }
    inputs_update(now);
    if (s_mode == DRIVE_MODE_GLIDE)
    {
      glide_update(dt);
    }
    if (s_conf_read)
    {
      wanted_update();
    }
  }

  limits_sync(now);

  if (s_publish_now || ((uint32_t)(now - s_publish_tick) >= DRIVE_STATUS_PERIOD_MS))
  {
    s_publish_now  = false;
    s_publish_tick = now;
    publish();
  }
}

bool drive_mode_request(drive_request_t req, const char *source)
{
  drive_mode_t target;

  switch (req)
  {
    case DRIVE_REQ_REGULAR: target = DRIVE_MODE_REGULAR; break;
    case DRIVE_REQ_GLIDE:   target = DRIVE_MODE_GLIDE;   break;
    case DRIVE_REQ_TOGGLE:
      target = (s_mode == DRIVE_MODE_REGULAR) ? DRIVE_MODE_GLIDE : DRIVE_MODE_REGULAR;
      break;
    default:
      printf("drive: invalid request %u from %s\r\n", (unsigned)req, source);
      return false;
  }

  s_publish_now = true;
  if (target == s_mode)
  {
    s_request_rejected = false;
    printf("drive: %s requested by %s: already active\r\n", drive_mode_name(target), source);
    return true;
  }

  inputs_update(tick_now());
  const char *why = NULL;
  if (!s_esc_fresh)
  {
    why = "no fresh speed/ADC data from the ESC (STATUS + STATUS_6 enabled?)";
  }
  else if (!s_standstill)
  {
    why = "motor is not standing still";
  }
  else if (s_throttle_pct > DRIVE_THROTTLE_RELEASED_PCT)
  {
    why = "throttle is not released";
  }
  if (why != NULL)
  {
    s_request_rejected = true;
    printf("drive: %s requested by %s REFUSED: %s (stays %s)\r\n", drive_mode_name(target),
           source, why, drive_mode_name(s_mode));
    return false;
  }

  s_mode             = target;
  s_request_rejected = false;
  s_glide_erpm       = 0.0f;
  s_raise_count      = 0;
  s_prev_hold        = false;
  if (s_conf_read)
  {
    wanted_update();                             /* written by the next limits_sync() */
  }
  printf("drive: mode %s (requested by %s)\r\n", drive_mode_name(s_mode), source);
  return true;
}

void drive_mode_on_sid(uint16_t sid, const uint8_t *data, uint8_t len)
{
  if (sid != DRIVE_CAN_SID_CMD)
  {
    return;
  }
  if ((len < 1U) || (data[0] > (uint8_t)DRIVE_REQ_TOGGLE))
  {
    printf("drive: CAN 0x%03X: invalid command (len %u, B0 %u)\r\n", (unsigned)sid, len,
           (len >= 1U) ? data[0] : 0U);
    return;
  }
  (void)drive_mode_request((drive_request_t)data[0], "CAN");
}

void drive_mode_get_info(drive_info_t *info)
{
  info->mode             = s_mode;
  info->conf_read        = s_conf_read;
  info->speed_limit_ok   = s_speed_limit_ok;
  info->esc_fresh        = s_esc_fresh;
  info->standstill       = s_standstill;
  info->drive_enabled    = s_conf_read && s_want_drive;
  info->vesc_acked       = s_in_sync;
  info->request_rejected = s_request_rejected;
  info->throttle_full    = s_throttle_full;
  info->braking          = s_braking;
  info->throttle_pct     = s_throttle_pct;
  info->throttle_mV      = s_throttle_mV;
  info->brake_mV         = s_brake_mV;
  info->erpm             = s_erpm;
  info->speed_kmh_x10    = erpm_to_kmh_x10((float)s_erpm);
  info->limit_kmh_x10    = limit_kmh_x10();
  info->glide_kmh_x10    = erpm_to_kmh_x10(s_glide_erpm);
  info->max_erpm         = s_max_erpm_boot;
  info->max_kmh_x10      = erpm_to_kmh_x10((float)s_max_erpm_boot);
  info->max_mark_kmh_x10 = erpm_to_kmh_x10((float)s_max_erpm_mark);
  info->esc_age_ms       = s_esc_age_ms;
}

void drive_mode_mark_max(void)
{
  s_max_erpm_mark = 0;
}

drive_mode_t drive_mode_get(void)
{
  return s_mode;
}

const char *drive_mode_name(drive_mode_t mode)
{
  return (mode == DRIVE_MODE_GLIDE) ? "GLIDE" : "REGULAR";
}
