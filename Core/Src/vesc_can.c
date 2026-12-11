/**
  ******************************************************************************
  * @file    vesc_can.c
  * @brief   All CAN handling of this node: FDCAN1 filters/interrupts, TX,
  *          RX ring buffer, VESC protocol decoding and the node table.
  *
  * RX path:  FDCAN1_IT0 ISR -> HAL -> HAL_FDCAN_RxFifoXCallback -> ring buffer
  *           -> vesc_can_process() (main loop) -> decode -> node table / prints
  *
  * Filters:  FIFO0 = extended frames addressed to us (low ID byte == my_id),
  *                   i.e. replies (PONG, multi-frame) -> never evicted by status floods
  *           FIFO1 = every other standard/extended frame (status, BMS, LispBM SID)
  *
  * Copyright (c) 2026 dori
  * SPDX-License-Identifier: MIT
  ******************************************************************************
  */
#include "vesc_can.h"

#include <stdio.h>
#include <string.h>

/* ---------------------------------------------------------------------------
 * Private types and data
 * ------------------------------------------------------------------------- */
typedef struct {
  uint32_t id;
  uint8_t  len;
  uint8_t  is_ext;
  uint8_t  data[8];
} rx_frame_t;

static FDCAN_HandleTypeDef *s_hfdcan = NULL;
static uint8_t s_my_id = 0;

/* Single producer (ISR) / single consumer (main loop) ring; 8-bit indices are atomic on M0+ */
static rx_frame_t s_rx_ring[VESC_CAN_RX_RING_SIZE];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

/* Multi-frame reassembly (one transfer at a time) */
static uint8_t  s_rx_buf[VESC_CAN_RX_BUFFER_SIZE];
static uint16_t s_rx_buf_len = 0;

static vesc_can_node_t s_nodes[VESC_CAN_MAX_NODES];
static bool s_node_used[VESC_CAN_MAX_NODES];

static volatile vesc_can_stats_t s_stats;

/* Last protocol error (PSR.LEC, 1..6) seen by vesc_can_process(), 0 = none since last print */
static uint8_t s_last_lec = 0;

/* Receiver of standard 11-bit frames (application protocol) */
static vesc_can_sid_handler_t s_sid_handler = NULL;

_Static_assert((VESC_CAN_RX_RING_SIZE & (VESC_CAN_RX_RING_SIZE - 1U)) == 0U, "ring size must be a power of 2");
_Static_assert(VESC_CAN_RX_RING_SIZE <= 256U, "ring indices are 8 bit");

#if VESC_CAN_DEBUG
#define VESC_LOG(...) printf(__VA_ARGS__)
#else
#define VESC_LOG(...) ((void)0)
#endif

/* ---------------------------------------------------------------------------
 * Big-endian helpers and CRC (CRC-16/XMODEM, as util/crc.c)
 * ------------------------------------------------------------------------- */
static void put_i32(uint8_t *b, int32_t v)
{
  uint32_t u = (uint32_t)v;
  b[0] = (uint8_t)(u >> 24);
  b[1] = (uint8_t)(u >> 16);
  b[2] = (uint8_t)(u >> 8);
  b[3] = (uint8_t)u;
}

static int32_t get_i32(const uint8_t *b)
{
  return (int32_t)(((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3]);
}

static int16_t get_i16(const uint8_t *b)
{
  return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

/* float32_auto: IEEE-754 bit pattern, big-endian; subnormals sent as 0 */
static void put_f32a(uint8_t *b, float f)
{
  uint32_t u;
  if ((f > -1.5e-38f) && (f < 1.5e-38f))
  {
    f = 0.0f;
  }
  memcpy(&u, &f, sizeof(u));
  put_i32(b, (int32_t)u);
}

static float get_f32a(const uint8_t *b)
{
  uint32_t u = (uint32_t)get_i32(b);
  float f;
  memcpy(&f, &u, sizeof(f));
  return f;
}

static uint16_t crc16(const uint8_t *buf, uint32_t len)
{
  uint16_t crc = 0;
  while (len--)
  {
    crc ^= (uint16_t)((uint16_t)(*buf++) << 8);
    for (int k = 0; k < 8; k++)
    {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/* HAL_GetTick() is 0 right after reset; 0 means "never" in the node table */
static uint32_t now_tick(void)
{
  uint32_t t = HAL_GetTick();
  return (t == 0U) ? 1U : t;
}

/* ---------------------------------------------------------------------------
 * Node table
 * ------------------------------------------------------------------------- */
static vesc_can_node_t *node_find(uint8_t id)
{
  for (uint8_t i = 0; i < VESC_CAN_MAX_NODES; i++)
  {
    if (s_node_used[i] && (s_nodes[i].id == id))
    {
      return &s_nodes[i];
    }
  }
  return NULL;
}

static vesc_can_node_t *node_get_or_add(uint8_t id)
{
  vesc_can_node_t *n = node_find(id);
  if (n != NULL)
  {
    return n;
  }
  for (uint8_t i = 0; i < VESC_CAN_MAX_NODES; i++)
  {
    if (!s_node_used[i])
    {
      memset(&s_nodes[i], 0, sizeof(s_nodes[i]));
      s_nodes[i].id = id;
      s_node_used[i] = true;
      return &s_nodes[i];
    }
  }
  return NULL; /* table full */
}

/* ---------------------------------------------------------------------------
 * Interrupt side
 * ------------------------------------------------------------------------- */
static void rx_drain_fifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
  FDCAN_RxHeaderTypeDef hdr;
  uint8_t data[8];

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &hdr, data) != HAL_OK)
    {
      break;
    }
    s_stats.rx_frames++;

    uint8_t head = s_rx_head;
    uint8_t next = (uint8_t)((head + 1U) & (VESC_CAN_RX_RING_SIZE - 1U));
    if (next == s_rx_tail)
    {
      s_stats.rx_ring_overflow++;
      continue;
    }

    rx_frame_t *f = &s_rx_ring[head];
    f->id     = hdr.Identifier;
    f->is_ext = (hdr.IdType == FDCAN_EXTENDED_ID) ? 1U : 0U;
    /* Classic CAN: DLC code == byte count (0..8) */
    f->len    = (hdr.DataLength > 8U) ? 8U : (uint8_t)hdr.DataLength;
    memcpy(f->data, data, f->len);
    s_rx_head = next;
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
  {
    s_stats.rx_hw_lost++;
  }
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
  {
    rx_drain_fifo(hfdcan, FDCAN_RX_FIFO0);
  }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U)
  {
    s_stats.rx_hw_lost++;
  }
  if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U)
  {
    rx_drain_fifo(hfdcan, FDCAN_RX_FIFO1);
  }
}

/* Overrides the weak default in startup_stm32c092xx.s. If FDCAN1 interrupt 0 is
   ever enabled in CubeMX, remove the generated handler from stm32c0xx_it.c. */
void FDCAN1_IT0_IRQHandler(void)
{
  if (s_hfdcan != NULL)
  {
    HAL_FDCAN_IRQHandler(s_hfdcan);
  }
}

/* ---------------------------------------------------------------------------
 * Setup
 * ------------------------------------------------------------------------- */
bool vesc_can_init(FDCAN_HandleTypeDef *hfdcan, uint8_t my_id)
{
  s_hfdcan = hfdcan;
  s_my_id  = my_id;

  /* Extended filter 0: frames addressed to us (low ID byte == my_id) -> FIFO0 */
  FDCAN_FilterTypeDef filter = {0};
  filter.IdType       = FDCAN_EXTENDED_ID;
  filter.FilterIndex  = 0;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1    = my_id;
  filter.FilterID2    = 0xFFU;
  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
  {
    return false;
  }

  /* Everything else (status/BMS broadcasts, standard frames) -> FIFO1, no remote frames */
  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO1, FDCAN_ACCEPT_IN_RX_FIFO1,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return false;
  }

  if (HAL_FDCAN_ConfigInterruptLines(hfdcan, FDCAN_IT_GROUP_RX_FIFO0 | FDCAN_IT_GROUP_RX_FIFO1,
                                     FDCAN_INTERRUPT_LINE0) != HAL_OK)
  {
    return false;
  }

  if (HAL_FDCAN_ActivateNotification(hfdcan,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                     FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST,
                                     0U) != HAL_OK)
  {
    return false;
  }

  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);

  return HAL_FDCAN_Start(hfdcan) == HAL_OK;
}

/* ---------------------------------------------------------------------------
 * Transmit
 * ------------------------------------------------------------------------- */
static bool tx_frame(uint32_t id, uint32_t id_type, const uint8_t *data, uint8_t len)
{
  static const uint8_t empty[8] = {0};
  FDCAN_TxHeaderTypeDef hdr = {0};

  if ((s_hfdcan == NULL) || (len > 8U))
  {
    return false;
  }

  hdr.Identifier          = id;
  hdr.IdType              = id_type;
  hdr.TxFrameType         = FDCAN_DATA_FRAME;
  hdr.DataLength          = len;               /* FDCAN_DLC_BYTES_n == n for n <= 8 */
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  hdr.MessageMarker       = 0;

  /* TX FIFO has only 3 slots: wait a little instead of dropping fragments */
  uint32_t start = HAL_GetTick();
  while (HAL_FDCAN_GetTxFifoFreeLevel(s_hfdcan) == 0U)
  {
    if ((HAL_GetTick() - start) >= VESC_CAN_TX_TIMEOUT_MS)
    {
      s_stats.tx_failed++;
      return false;
    }
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(s_hfdcan, &hdr, (data != NULL) ? data : empty) != HAL_OK)
  {
    s_stats.tx_failed++;
    return false;
  }
  s_stats.tx_frames++;
  return true;
}

bool vesc_can_send_eid(uint32_t eid, const uint8_t *data, uint8_t len)
{
  return tx_frame(eid & 0x1FFFFFFFU, FDCAN_EXTENDED_ID, data, len);
}

bool vesc_can_send_sid(uint16_t sid, const uint8_t *data, uint8_t len)
{
  return tx_frame(sid & 0x7FFU, FDCAN_STANDARD_ID, data, len);
}

static uint32_t make_eid(vesc_can_packet_id_t pkt, uint8_t node_id)
{
  return ((uint32_t)pkt << 8) | node_id;
}

static bool send_i32_cmd(vesc_can_packet_id_t pkt, uint8_t target_id, int32_t value)
{
  uint8_t d[4];
  put_i32(d, value);
  return vesc_can_send_eid(make_eid(pkt, target_id), d, 4);
}

bool vesc_can_ping(uint8_t target_id)
{
  uint8_t d[1] = { s_my_id };
  return vesc_can_send_eid(make_eid(VESC_CAN_PKT_PING, target_id), d, 1);
}

/* Same framing as bldc comm_can_send_buffer() */
bool vesc_can_send_buffer(uint8_t target_id, const uint8_t *data, uint16_t len,
                          vesc_can_send_mode_t mode)
{
  uint8_t f[8];

  if ((data == NULL) || (len == 0U) || (len > VESC_CAN_RX_BUFFER_SIZE))
  {
    return false;
  }

  if (len <= 6U)
  {
    f[0] = s_my_id;
    f[1] = (uint8_t)mode;
    memcpy(&f[2], data, len);
    return vesc_can_send_eid(make_eid(VESC_CAN_PKT_PROCESS_SHORT_BUFFER, target_id), f, (uint8_t)(len + 2U));
  }

  /* FILL_RX_BUFFER: offsets 0, 7, ... 252 (8-bit offset) */
  uint16_t i = 0;
  for (; (i < len) && (i <= 255U); i += 7U)
  {
    uint16_t rest = (uint16_t)(len - i);
    uint8_t n = (uint8_t)((rest < 7U) ? rest : 7U);
    f[0] = (uint8_t)i;
    memcpy(&f[1], &data[i], n);
    if (!vesc_can_send_eid(make_eid(VESC_CAN_PKT_FILL_RX_BUFFER, target_id), f, (uint8_t)(n + 1U)))
    {
      return false;
    }
  }

  /* FILL_RX_BUFFER_LONG: 16-bit offset for the rest */
  for (; i < len; i += 6U)
  {
    uint16_t rest = (uint16_t)(len - i);
    uint8_t n = (uint8_t)((rest < 6U) ? rest : 6U);
    f[0] = (uint8_t)(i >> 8);
    f[1] = (uint8_t)i;
    memcpy(&f[2], &data[i], n);
    if (!vesc_can_send_eid(make_eid(VESC_CAN_PKT_FILL_RX_BUFFER_LONG, target_id), f, (uint8_t)(n + 2U)))
    {
      return false;
    }
  }

  uint16_t crc = crc16(data, len);
  f[0] = s_my_id;
  f[1] = (uint8_t)mode;
  f[2] = (uint8_t)(len >> 8);
  f[3] = (uint8_t)len;
  f[4] = (uint8_t)(crc >> 8);
  f[5] = (uint8_t)crc;
  return vesc_can_send_eid(make_eid(VESC_CAN_PKT_PROCESS_RX_BUFFER, target_id), f, 6);
}

bool vesc_can_request_fw_version(uint8_t target_id)
{
  uint8_t cmd = VESC_COMM_FW_VERSION;
  return vesc_can_send_buffer(target_id, &cmd, 1, VESC_CAN_SEND_PROCESS_AND_REPLY);
}

bool vesc_can_request_values(uint8_t target_id)
{
  uint8_t cmd[5];
  cmd[0] = VESC_COMM_GET_VALUES_SELECTIVE;
  put_i32(&cmd[1], (int32_t)VESC_VALUES_MASK);
  return vesc_can_send_buffer(target_id, cmd, sizeof(cmd), VESC_CAN_SEND_PROCESS_AND_REPLY);
}

bool vesc_can_request_mcconf_temp(uint8_t target_id)
{
  uint8_t cmd = VESC_COMM_GET_MCCONF_TEMP;
  return vesc_can_send_buffer(target_id, &cmd, 1, VESC_CAN_SEND_PROCESS_AND_REPLY);
}

bool vesc_can_set_mcconf_temp(uint8_t target_id, const vesc_can_mcconf_temp_t *conf)
{
  /* [48][store][forward_can][ack][divide_by_controllers] + 10 x f32a */
  uint8_t cmd[5 + 10 * 4];
  uint16_t i = 0;

  if (conf == NULL)
  {
    return false;
  }
  cmd[i++] = VESC_COMM_SET_MCCONF_TEMP;
  cmd[i++] = 0;   /* store: no, RAM only */
  cmd[i++] = 0;   /* forward_can: no, only this VESC */
  cmd[i++] = 1;   /* ack: yes */
  cmd[i++] = 0;   /* divide_by_controllers: no */
  const float values[10] = {
    conf->current_min_scale, conf->current_max_scale, conf->min_erpm, conf->max_erpm,
    conf->min_duty, conf->max_duty, conf->watt_min, conf->watt_max,
    conf->in_current_min, conf->in_current_max
  };
  for (uint8_t k = 0; k < 10U; k++)
  {
    put_f32a(&cmd[i], values[k]);
    i = (uint16_t)(i + 4U);
  }
  return vesc_can_send_buffer(target_id, cmd, i, VESC_CAN_SEND_PROCESS_AND_REPLY);
}

bool vesc_can_set_duty(uint8_t target_id, int32_t duty_x1e5)
{
  return send_i32_cmd(VESC_CAN_PKT_SET_DUTY, target_id, duty_x1e5);
}

bool vesc_can_set_current_mA(uint8_t target_id, int32_t current_mA)
{
  return send_i32_cmd(VESC_CAN_PKT_SET_CURRENT, target_id, current_mA);
}

bool vesc_can_set_brake_current_mA(uint8_t target_id, int32_t current_mA)
{
  return send_i32_cmd(VESC_CAN_PKT_SET_CURRENT_BRAKE, target_id, current_mA);
}

bool vesc_can_set_erpm(uint8_t target_id, int32_t erpm)
{
  return send_i32_cmd(VESC_CAN_PKT_SET_RPM, target_id, erpm);
}

/* ---------------------------------------------------------------------------
 * Decoding (main loop context)
 * ------------------------------------------------------------------------- */
/* COMM_GET_VALUES_SELECTIVE reply: [50][u32 mask][fields of the set bits, in bit order] */
static void decode_values(vesc_can_node_t *n, const uint8_t *p, uint16_t len)
{
  /* Wire size of fields 0..15 (commands.c); higher bits are never requested */
  static const uint8_t field_size[16] = { 2, 2, 4, 4, 4, 4, 2, 4, 2, 4, 4, 4, 4, 4, 4, 1 };

  if (len < 5U)
  {
    return;
  }
  uint32_t mask = (uint32_t)get_i32(&p[1]);
  uint16_t i = 5;

  for (uint8_t bit = 0; bit < 16U; bit++)
  {
    if ((mask & (1UL << bit)) == 0U)
    {
      continue;
    }
    if ((uint16_t)(i + field_size[bit]) > len)
    {
      return; /* truncated */
    }
    const uint8_t *f = &p[i];
    switch (bit)
    {
      case VESC_VALUES_BIT_TEMP_FET:      n->temp_fet_x10   = get_i16(f); break;          /* f16(1e1) */
      case VESC_VALUES_BIT_TEMP_MOTOR:    n->temp_motor_x10 = get_i16(f); break;          /* f16(1e1) */
      case VESC_VALUES_BIT_CURRENT_MOTOR: n->current_x10    = (int16_t)(get_i32(f) / 10); break; /* f32(1e2) */
      case VESC_VALUES_BIT_CURRENT_IN:    n->current_in_x10 = (int16_t)(get_i32(f) / 10); break; /* f32(1e2) */
      case VESC_VALUES_BIT_DUTY:          n->duty_x1000     = get_i16(f); break;          /* f16(1e3) */
      case VESC_VALUES_BIT_ERPM:          n->erpm           = get_i32(f); break;          /* f32(1e0) */
      case VESC_VALUES_BIT_V_IN:          n->v_in_x10       = get_i16(f); break;          /* f16(1e1) */
      case VESC_VALUES_BIT_TACHOMETER:    n->tachometer     = get_i32(f); break;
      case VESC_VALUES_BIT_FAULT:         n->fault_code     = f[0]; break;
      default: break;
    }
    i = (uint16_t)(i + field_size[bit]);
  }
  n->values_tick = now_tick();
}

/* A complete COMM_* packet arrived (reply to one of our requests) */
static void handle_comm_packet(uint8_t sender, const uint8_t *p, uint16_t len)
{
  vesc_can_node_t *n = node_get_or_add(sender);

  switch (p[0])
  {
    case VESC_COMM_FW_VERSION:
      /* [0][major][minor][HW_NAME\0][UUID 12][pairing][test][hw_type]... */
      if ((n != NULL) && (len >= 3U))
      {
        n->fw_major = p[1];
        n->fw_minor = p[2];
        uint16_t k = 0;
        while ((k < (VESC_CAN_HW_NAME_LEN - 1U)) && ((3U + k) < len) && (p[3U + k] != 0U))
        {
          n->hw_name[k] = (char)p[3U + k];
          k++;
        }
        n->hw_name[k] = '\0';
        n->fw_tick = now_tick();
        VESC_LOG("VESC %u: FW %u.%02u, HW \"%s\"\r\n", sender, n->fw_major, n->fw_minor, n->hw_name);
      }
      break;

    case VESC_COMM_GET_VALUES_SELECTIVE:
      if (n != NULL)
      {
        decode_values(n, p, len);
        VESC_LOG("VESC %u: values, fault %u\r\n", sender, n->fault_code);
      }
      break;

    case VESC_COMM_GET_MCCONF_TEMP:
      /* [91] + 10 x f32a + u8 poles + f32a gear ratio + f32a wheel diameter */
      if ((n != NULL) && (len >= 50U))
      {
        vesc_can_mcconf_temp_t *c = &n->mcconf;
        c->current_min_scale = get_f32a(&p[1]);
        c->current_max_scale = get_f32a(&p[5]);
        c->min_erpm          = get_f32a(&p[9]);
        c->max_erpm          = get_f32a(&p[13]);
        c->min_duty          = get_f32a(&p[17]);
        c->max_duty          = get_f32a(&p[21]);
        c->watt_min          = get_f32a(&p[25]);
        c->watt_max          = get_f32a(&p[29]);
        c->in_current_min    = get_f32a(&p[33]);
        c->in_current_max    = get_f32a(&p[37]);
        c->motor_poles       = p[41];
        c->gear_ratio        = get_f32a(&p[42]);
        c->wheel_diameter    = get_f32a(&p[46]);
        n->mcconf_tick = now_tick();
        VESC_LOG("VESC %u: mcconf temp, max erpm %ld\r\n", sender, (long)c->max_erpm);
      }
      break;

    case VESC_COMM_SET_MCCONF_TEMP:
      if (n != NULL)
      {
        n->mcconf_ack_tick = now_tick();
      }
      break;

    default:
      VESC_LOG("VESC %u: COMM reply id=%u, %u bytes (not decoded)\r\n", sender, p[0], len);
      break;
  }
}

static void rx_buffer_fill(uint16_t offset, const uint8_t *d, uint8_t n)
{
  if (offset == 0U)
  {
    s_rx_buf_len = 0; /* new transfer */
  }
  if ((offset != s_rx_buf_len) || ((uint32_t)offset + n > VESC_CAN_RX_BUFFER_SIZE))
  {
    return; /* out of order or too long: drop, CRC check will fail */
  }
  memcpy(&s_rx_buf[offset], d, n);
  s_rx_buf_len = (uint16_t)(offset + n);
}

static void handle_ext_frame(uint32_t eid, const uint8_t *d, uint8_t len)
{
  if ((eid >> 16) != 0U)
  {
    return; /* not a VESC frame */
  }
  uint8_t cmd = (uint8_t)(eid >> 8);
  uint8_t id  = (uint8_t)eid;
  vesc_can_node_t *n;

  switch (cmd)
  {
    /* ---- Status broadcasts: id = sender ---- */
    case VESC_CAN_PKT_STATUS:
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->erpm        = get_i32(&d[0]);
        n->current_x10 = get_i16(&d[4]);
        n->duty_x1000  = get_i16(&d[6]);
        n->status_tick = now_tick();
      }
      break;

    case VESC_CAN_PKT_STATUS_2:
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->amp_hours_x1e4     = get_i32(&d[0]);
        n->amp_hours_chg_x1e4 = get_i32(&d[4]);
      }
      break;

    case VESC_CAN_PKT_STATUS_3:
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->watt_hours_x1e4     = get_i32(&d[0]);
        n->watt_hours_chg_x1e4 = get_i32(&d[4]);
      }
      break;

    case VESC_CAN_PKT_STATUS_4:
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->temp_fet_x10   = get_i16(&d[0]);
        n->temp_motor_x10 = get_i16(&d[2]);
        n->current_in_x10 = get_i16(&d[4]);
        n->pid_pos_x50    = get_i16(&d[6]);
      }
      break;

    case VESC_CAN_PKT_STATUS_5:
      if ((len >= 6U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->tachometer = get_i32(&d[0]);
        n->v_in_x10   = get_i16(&d[4]);
      }
      break;

    case VESC_CAN_PKT_STATUS_6:
      /* 4 x f16(1e3): ADC1 V, ADC2 V, ADC3 V, PPM -> V*1000 = mV */
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->adc1_mV      = get_i16(&d[0]);
        n->adc2_mV      = get_i16(&d[2]);
        n->adc3_mV      = get_i16(&d[4]);
        n->ppm_x1000    = get_i16(&d[6]);
        n->status6_tick = now_tick();
      }
      break;

    /* ---- BMS broadcast: id = BMS id ---- */
    case VESC_CAN_PKT_BMS_SOC_SOH_TEMP_STAT:
      if ((len >= 8U) && ((n = node_get_or_add(id)) != NULL))
      {
        n->bms_v_cell_min_mV = get_i16(&d[0]);   /* f16(1e3) V */
        n->bms_v_cell_max_mV = get_i16(&d[2]);
        n->bms_soc           = d[4];
        n->bms_soh           = d[5];
        n->bms_t_cell_max    = (int8_t)d[6];
        n->bms_flags         = d[7];
        n->bms_tick          = now_tick();
      }
      break;

    case VESC_CAN_PKT_NOTIFY_BOOT:
      VESC_LOG("VESC %u: boot \"%.*s\"\r\n", id, (int)len, (const char *)d);
      break;

    /* ---- Frames addressed to us: id = my id ---- */
    case VESC_CAN_PKT_PONG:
      if ((id == s_my_id) && (len >= 1U) && ((n = node_get_or_add(d[0])) != NULL))
      {
        n->hw_type   = (len >= 2U) ? d[1] : (uint8_t)VESC_HW_TYPE_VESC;
        n->pong_tick = now_tick();
        VESC_LOG("VESC %u: pong, hw_type %u\r\n", n->id, n->hw_type);
      }
      break;

    case VESC_CAN_PKT_FILL_RX_BUFFER:
      if ((id == s_my_id) && (len >= 1U))
      {
        rx_buffer_fill(d[0], &d[1], (uint8_t)(len - 1U));
      }
      break;

    case VESC_CAN_PKT_FILL_RX_BUFFER_LONG:
      if ((id == s_my_id) && (len >= 2U))
      {
        rx_buffer_fill((uint16_t)(((uint16_t)d[0] << 8) | d[1]), &d[2], (uint8_t)(len - 2U));
      }
      break;

    case VESC_CAN_PKT_PROCESS_RX_BUFFER:
      if ((id == s_my_id) && (len >= 6U))
      {
        uint16_t total = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
        uint16_t crc   = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
        if ((total != 0U) && (total == s_rx_buf_len) && (crc16(s_rx_buf, total) == crc))
        {
          handle_comm_packet(d[0], s_rx_buf, total);
        }
        else
        {
          VESC_LOG("VESC %u: multi-frame reply dropped (got %u of %u bytes or bad CRC)\r\n",
                   d[0], s_rx_buf_len, total);
        }
        s_rx_buf_len = 0;
      }
      break;

    case VESC_CAN_PKT_PROCESS_SHORT_BUFFER:
      if ((id == s_my_id) && (len >= 3U))
      {
        handle_comm_packet(d[0], &d[2], (uint16_t)(len - 2U));
      }
      break;

    default:
      break; /* BMS, IO board, GNSS, commands for other nodes: not used here */
  }
}

/* Reading PSR clears LEC, so do it in one place and remember the error.
   After bus-off the FDCAN sets CCCR.INIT and stays off; clearing INIT restarts it
   (it rejoins after 129 x 11 recessive bits). */
static void bus_monitor(void)
{
  if (s_hfdcan == NULL)
  {
    return;
  }
  uint32_t psr = READ_REG(s_hfdcan->Instance->PSR);
  uint8_t lec = (uint8_t)(psr & FDCAN_PSR_LEC);
  if ((lec != FDCAN_PROTOCOL_ERROR_NONE) && (lec != FDCAN_PROTOCOL_ERROR_NO_CHANGE))
  {
    s_last_lec = lec;
    s_stats.bus_errors++;
  }
  if (((psr & FDCAN_PSR_BO) != 0U) && ((READ_REG(s_hfdcan->Instance->CCCR) & FDCAN_CCCR_INIT) != 0U))
  {
    s_stats.bus_off++;
    CLEAR_BIT(s_hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
  }
}

void vesc_can_process(void)
{
  static uint32_t reported_lost = 0;

  bus_monitor();

  while (s_rx_tail != s_rx_head)
  {
    rx_frame_t f = s_rx_ring[s_rx_tail];   /* copy before freeing the slot */
    s_rx_tail = (uint8_t)((s_rx_tail + 1U) & (VESC_CAN_RX_RING_SIZE - 1U));

    if (f.is_ext)
    {
      handle_ext_frame(f.id, f.data, f.len);
    }
    else
    {
      /* Standard frames are not VESC protocol (application ids, LispBM can-send-sid) */
      if (s_sid_handler != NULL)
      {
        s_sid_handler((uint16_t)f.id, f.data, f.len);
      }
      VESC_LOG("CAN RX SID 0x%03lX len=%u data=", (unsigned long)f.id, f.len);
      for (uint8_t i = 0; i < f.len; i++)
      {
        VESC_LOG("%02X ", f.data[i]);
      }
      VESC_LOG("\r\n");
    }
  }

  uint32_t lost = s_stats.rx_hw_lost + s_stats.rx_ring_overflow;
  if (lost != reported_lost)
  {
    VESC_LOG("CAN RX: %lu frames lost so far\r\n", (unsigned long)lost);
    reported_lost = lost;
  }
}

void vesc_can_set_sid_handler(vesc_can_sid_handler_t handler)
{
  s_sid_handler = handler;
}

/* ---------------------------------------------------------------------------
 * Read access
 * ------------------------------------------------------------------------- */
const vesc_can_node_t *vesc_can_get_node(uint8_t id)
{
  return node_find(id);
}

const vesc_can_node_t *vesc_can_get_node_by_index(uint8_t i)
{
  return ((i < VESC_CAN_MAX_NODES) && s_node_used[i]) ? &s_nodes[i] : NULL;
}

void vesc_can_get_stats(vesc_can_stats_t *stats)
{
  __disable_irq();
  stats->rx_frames        = s_stats.rx_frames;
  stats->rx_ring_overflow = s_stats.rx_ring_overflow;
  stats->rx_hw_lost       = s_stats.rx_hw_lost;
  stats->tx_frames        = s_stats.tx_frames;
  stats->tx_failed        = s_stats.tx_failed;
  stats->bus_errors       = s_stats.bus_errors;
  stats->bus_off          = s_stats.bus_off;
  __enable_irq();
}

const char *vesc_can_fault_name(uint8_t fault_code)
{
  static const char *const names[VESC_FAULT_COUNT] = {
    "NONE", "OVER_VOLTAGE", "UNDER_VOLTAGE", "DRV", "ABS_OVER_CURRENT",
    "OVER_TEMP_FET", "OVER_TEMP_MOTOR", "GATE_DRIVER_OVER_VOLTAGE",
    "GATE_DRIVER_UNDER_VOLTAGE", "MCU_UNDER_VOLTAGE", "BOOTING_FROM_WATCHDOG_RESET",
    "ENCODER_SPI", "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE", "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE",
    "FLASH_CORRUPTION", "HIGH_OFFSET_CURRENT_SENSOR_1", "HIGH_OFFSET_CURRENT_SENSOR_2",
    "HIGH_OFFSET_CURRENT_SENSOR_3", "UNBALANCED_CURRENTS", "BRK", "RESOLVER_LOT",
    "RESOLVER_DOS", "RESOLVER_LOS", "FLASH_CORRUPTION_APP_CFG", "FLASH_CORRUPTION_MC_CFG",
    "ENCODER_NO_MAGNET", "ENCODER_MAGNET_TOO_STRONG", "PHASE_FILTER", "ENCODER_FAULT",
    "LV_OUTPUT_FAULT", "ENCODER_SLIP", "OVERSPEED", "UNDERSPEED", "ABS_OVERSPEED"
  };
  return (fault_code < VESC_FAULT_COUNT) ? names[fault_code] : "UNKNOWN";
}

void vesc_can_print_bus_errors(void)
{
  static const char *const lecNames[] = {
    "none", "stuff", "form", "ACK (no node acknowledged)",
    "bit1 (sent recessive, read dominant)", "bit0 (sent dominant, read recessive)",
    "CRC", "no change"
  };
  FDCAN_ProtocolStatusTypeDef ps;
  FDCAN_ErrorCountersTypeDef ec;

  if (s_hfdcan == NULL)
  {
    return;
  }
  bus_monitor(); /* pick up an error that happened since the last process() call */
  if ((HAL_FDCAN_GetProtocolStatus(s_hfdcan, &ps) != HAL_OK) ||
      (HAL_FDCAN_GetErrorCounters(s_hfdcan, &ec) != HAL_OK))
  {
    printf("CAN ERR: could not read status\r\n");
    return;
  }

  if ((s_last_lec == 0U) && (ps.BusOff == 0U) && (ps.ErrorPassive == 0U) && (ps.Warning == 0U) &&
      (ec.TxErrorCnt == 0U) && (ec.RxErrorCnt == 0U))
  {
    return;
  }

  printf("CAN ERR: last=%s, TEC=%lu REC=%lu%s%s%s (errors %lu, bus-off %lu)\r\n",
         lecNames[s_last_lec & 0x7U],
         (unsigned long)ec.TxErrorCnt, (unsigned long)ec.RxErrorCnt,
         (ps.Warning != 0U)      ? " WARNING"       : "",
         (ps.ErrorPassive != 0U) ? " ERROR-PASSIVE" : "",
         (ps.BusOff != 0U)       ? " BUS-OFF"       : "",
         (unsigned long)s_stats.bus_errors, (unsigned long)s_stats.bus_off);
  s_last_lec = 0;
}
