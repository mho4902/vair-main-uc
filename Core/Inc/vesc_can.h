/**
  ******************************************************************************
  * @file    vesc_can.h
  * @brief   VESC CAN protocol (FW 7.00) on FDCAN1: packet/command IDs and API.
  *
  * Every VESC frame is a classic CAN data frame with a 29-bit extended ID:
  *     EID = ((uint32_t)packet_id << 8) | node_id
  * For commands the node byte is the TARGET id (255 = broadcast), for status
  * broadcasts it is the SENDER id. All multi-byte payload values are big-endian.
  *
  * Usage:
  *   vesc_can_init(&hfdcan1, MY_ID);   once, after MX_FDCAN1_Init()
  *   vesc_can_process();               in every main-loop iteration
  *   vesc_can_ping(), vesc_can_request_fw_version(), ...   to write
  *   vesc_can_get_node(), vesc_can_get_node_by_index()     to read
  *
  * Copyright (c) 2026 dori
  * SPDX-License-Identifier: MIT
  ******************************************************************************
  */
#ifndef VESC_CAN_H
#define VESC_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "main.h"

/* ---------------------------------------------------------------------------
 * Configuration
 * ------------------------------------------------------------------------- */
#define VESC_CAN_ID_BROADCAST     255U   /* command target "all VESCs" */
#define VESC_CAN_MAX_NODES        8U     /* nodes remembered in the node table */
#define VESC_CAN_RX_RING_SIZE     64U    /* frames buffered between ISR and main loop (power of 2) */
#define VESC_CAN_RX_BUFFER_SIZE   512U   /* multi-frame reassembly buffer (PACKET_MAX_PL_LEN) */
#define VESC_CAN_TX_TIMEOUT_MS    5U     /* wait for a free TX FIFO slot (same as the VESC) */
#define VESC_CAN_HW_NAME_LEN      16U    /* stored length of the HW name incl. '\0' */

/* 1 = print events (pong, FW version, standard frames, lost frames) on the UART.
   0 = decode silently; read the results with vesc_can_get_node(). */
#ifndef VESC_CAN_DEBUG
#define VESC_CAN_DEBUG            0
#endif

/* Fields requested by vesc_can_request_values() (COMM_GET_VALUES_SELECTIVE bit numbers) */
#define VESC_VALUES_BIT_TEMP_FET      0U
#define VESC_VALUES_BIT_TEMP_MOTOR    1U
#define VESC_VALUES_BIT_CURRENT_MOTOR 2U
#define VESC_VALUES_BIT_CURRENT_IN    3U
#define VESC_VALUES_BIT_DUTY          6U
#define VESC_VALUES_BIT_ERPM          7U
#define VESC_VALUES_BIT_V_IN          8U
#define VESC_VALUES_BIT_TACHOMETER    13U
#define VESC_VALUES_BIT_FAULT         15U
#define VESC_VALUES_MASK  ((1UL << VESC_VALUES_BIT_TEMP_FET)      | (1UL << VESC_VALUES_BIT_CURRENT_MOTOR) | \
                           (1UL << VESC_VALUES_BIT_CURRENT_IN)    | (1UL << VESC_VALUES_BIT_DUTY)          | \
                           (1UL << VESC_VALUES_BIT_ERPM)          | (1UL << VESC_VALUES_BIT_V_IN)          | \
                           (1UL << VESC_VALUES_BIT_TACHOMETER)    | (1UL << VESC_VALUES_BIT_FAULT))

/* ---------------------------------------------------------------------------
 * CAN_PACKET_ID: upper byte of the extended ID (bldc datatypes.h).
 * Fixed wire values, never renumber.
 * ------------------------------------------------------------------------- */
typedef enum {
  /* Motor control commands (target id), each resets the VESC app timeout */
  VESC_CAN_PKT_SET_DUTY                    = 0,   /* f32(1e5) duty -1..1 */
  VESC_CAN_PKT_SET_CURRENT                 = 1,   /* f32(1e3) A, send 4 bytes only */
  VESC_CAN_PKT_SET_CURRENT_BRAKE           = 2,   /* f32(1e3) A */
  VESC_CAN_PKT_SET_RPM                     = 3,   /* i32 ERPM */
  VESC_CAN_PKT_SET_POS                     = 4,   /* f32(1e6) deg */
  /* Multi-frame transport */
  VESC_CAN_PKT_FILL_RX_BUFFER              = 5,   /* [u8 offset][<=7 B] */
  VESC_CAN_PKT_FILL_RX_BUFFER_LONG         = 6,   /* [u16 offset][<=6 B] */
  VESC_CAN_PKT_PROCESS_RX_BUFFER           = 7,   /* [sender][mode][u16 len][u16 crc] */
  VESC_CAN_PKT_PROCESS_SHORT_BUFFER        = 8,   /* [sender][mode][<=6 B payload] */
  /* Status broadcasts (sender id) */
  VESC_CAN_PKT_STATUS                      = 9,   /* i32 ERPM, i16 I*10, i16 duty*1000 */
  VESC_CAN_PKT_SET_CURRENT_REL             = 10,  /* f32(1e5) [+ f16(1e3) off-delay] */
  VESC_CAN_PKT_SET_CURRENT_BRAKE_REL       = 11,  /* f32(1e5) */
  VESC_CAN_PKT_SET_CURRENT_HANDBRAKE       = 12,  /* f32(1e3) A */
  VESC_CAN_PKT_SET_CURRENT_HANDBRAKE_REL   = 13,  /* f32(1e5) */
  VESC_CAN_PKT_STATUS_2                    = 14,  /* i32 Ah*1e4, i32 Ah chg*1e4 */
  VESC_CAN_PKT_STATUS_3                    = 15,  /* i32 Wh*1e4, i32 Wh chg*1e4 */
  VESC_CAN_PKT_STATUS_4                    = 16,  /* i16 Tfet*10, Tmot*10, Iin*10, pos*50 */
  /* Discovery and setup */
  VESC_CAN_PKT_PING                        = 17,  /* [u8 sender_id] */
  VESC_CAN_PKT_PONG                        = 18,  /* [u8 responder_id][u8 hw_type] */
  VESC_CAN_PKT_DETECT_APPLY_ALL_FOC        = 19,  /* motor spins! */
  VESC_CAN_PKT_DETECT_APPLY_ALL_FOC_RES    = 20,
  VESC_CAN_PKT_CONF_CURRENT_LIMITS         = 21,
  VESC_CAN_PKT_CONF_STORE_CURRENT_LIMITS   = 22,  /* writes VESC flash */
  VESC_CAN_PKT_CONF_CURRENT_LIMITS_IN      = 23,
  VESC_CAN_PKT_CONF_STORE_CURRENT_LIMITS_IN = 24, /* writes VESC flash */
  VESC_CAN_PKT_CONF_FOC_ERPMS              = 25,
  VESC_CAN_PKT_CONF_STORE_FOC_ERPMS        = 26,  /* writes VESC flash */
  VESC_CAN_PKT_STATUS_5                    = 27,  /* i32 tacho, i16 Vin*10 */
  VESC_CAN_PKT_POLL_TS5700N8501_STATUS     = 28,
  VESC_CAN_PKT_CONF_BATTERY_CUT            = 29,
  VESC_CAN_PKT_CONF_STORE_BATTERY_CUT      = 30,  /* writes VESC flash */
  VESC_CAN_PKT_SHUTDOWN                    = 31,
  /* IO board / power switch */
  VESC_CAN_PKT_IO_BOARD_ADC_1_TO_4         = 32,
  VESC_CAN_PKT_IO_BOARD_ADC_5_TO_8         = 33,
  VESC_CAN_PKT_IO_BOARD_ADC_9_TO_12        = 34,
  VESC_CAN_PKT_IO_BOARD_DIGITAL_IN         = 35,
  VESC_CAN_PKT_IO_BOARD_SET_OUTPUT_DIGITAL = 36,
  VESC_CAN_PKT_IO_BOARD_SET_OUTPUT_PWM     = 37,
  /* BMS broadcasts (BMS id) */
  VESC_CAN_PKT_BMS_V_TOT                   = 38,
  VESC_CAN_PKT_BMS_I                       = 39,
  VESC_CAN_PKT_BMS_AH_WH                   = 40,
  VESC_CAN_PKT_BMS_V_CELL                  = 41,
  VESC_CAN_PKT_BMS_BAL                     = 42,
  VESC_CAN_PKT_BMS_TEMPS                   = 43,
  VESC_CAN_PKT_BMS_HUM                     = 44,
  VESC_CAN_PKT_BMS_SOC_SOH_TEMP_STAT       = 45,
  VESC_CAN_PKT_PSW_STAT                    = 46,
  VESC_CAN_PKT_PSW_SWITCH                  = 47,
  VESC_CAN_PKT_BMS_HW_DATA_1               = 48,
  VESC_CAN_PKT_BMS_HW_DATA_2               = 49,
  VESC_CAN_PKT_BMS_HW_DATA_3               = 50,
  VESC_CAN_PKT_BMS_HW_DATA_4               = 51,
  VESC_CAN_PKT_BMS_HW_DATA_5               = 52,
  VESC_CAN_PKT_BMS_AH_WH_CHG_TOTAL         = 53,
  VESC_CAN_PKT_BMS_AH_WH_DIS_TOTAL         = 54,
  VESC_CAN_PKT_UPDATE_PID_POS_OFFSET       = 55,
  VESC_CAN_PKT_POLL_ROTOR_POS              = 56,
  VESC_CAN_PKT_NOTIFY_BOOT                 = 57,  /* first 8 chars of HW name */
  VESC_CAN_PKT_STATUS_6                    = 58,  /* 4 x f16(1e3): ADC1..3, PPM */
  /* GNSS (processed by every VESC) */
  VESC_CAN_PKT_GNSS_TIME                   = 59,
  VESC_CAN_PKT_GNSS_LAT                    = 60,
  VESC_CAN_PKT_GNSS_LON                    = 61,
  VESC_CAN_PKT_GNSS_ALT_SPEED_HDOP         = 62,
  VESC_CAN_PKT_UPDATE_BAUD                 = 63,  /* changes + stores the bus baud rate! */
  VESC_CAN_PKT_BMS_STATUS_1                = 64,
  VESC_CAN_PKT_BMS_STATUS_2                = 65,
  VESC_CAN_PKT_BMS_STATUS_3                = 66,
  VESC_CAN_PKT_BMS_STATUS_4                = 67,
  VESC_CAN_PKT_BMS_STATUS_5                = 68,
} vesc_can_packet_id_t;

/* ---------------------------------------------------------------------------
 * COMM_PACKET_ID: first payload byte of a multi-frame packet (bldc datatypes.h).
 * Subset that is useful over CAN; the full list goes up to 159.
 * ------------------------------------------------------------------------- */
typedef enum {
  VESC_COMM_FW_VERSION               = 0,
  VESC_COMM_GET_VALUES               = 4,
  VESC_COMM_SET_DUTY                 = 5,
  VESC_COMM_SET_CURRENT              = 6,
  VESC_COMM_SET_CURRENT_BRAKE        = 7,
  VESC_COMM_SET_RPM                  = 8,
  VESC_COMM_SET_POS                  = 9,
  VESC_COMM_SET_HANDBRAKE            = 10,
  VESC_COMM_REBOOT                   = 29,
  VESC_COMM_ALIVE                    = 30,
  VESC_COMM_FORWARD_CAN              = 34,
  VESC_COMM_SET_MCCONF_TEMP          = 48,  /* temporary limits (RAM, store=0) */
  VESC_COMM_SET_MCCONF_TEMP_SETUP    = 49,
  VESC_COMM_GET_VALUES_SELECTIVE     = 50,
  VESC_COMM_PING_CAN                 = 62,
  VESC_COMM_SET_CURRENT_REL          = 84,
  VESC_COMM_CAN_FWD_FRAME            = 85,
  VESC_COMM_SET_BATTERY_CUT          = 86,
  VESC_COMM_SET_CAN_MODE             = 89,
  VESC_COMM_GET_MCCONF_TEMP          = 91,
  VESC_COMM_BMS_GET_VALUES           = 96,
  VESC_COMM_GET_STATS                = 128,
  VESC_COMM_SHUTDOWN                 = 156,
  VESC_COMM_FW_INFO                  = 157,
  VESC_COMM_CAN_UPDATE_BAUD_ALL      = 158,
  VESC_COMM_MOTOR_ESTOP              = 159,
} vesc_comm_packet_id_t;

/* send_mode byte of PROCESS_(RX|SHORT)_BUFFER */
typedef enum {
  VESC_CAN_SEND_PROCESS_AND_REPLY = 0,  /* process, reply over CAN to sender */
  VESC_CAN_SEND_FORWARD_TO_HOST   = 1,  /* replies arrive with this mode */
  VESC_CAN_SEND_PROCESS_NO_REPLY  = 2,
  VESC_CAN_SEND_PROCESS_LOCAL     = 3,
} vesc_can_send_mode_t;

/* mc_fault_code (bldc datatypes.h), see vesc_can_fault_name() */
typedef enum {
  VESC_FAULT_NONE = 0,
  VESC_FAULT_OVER_VOLTAGE,
  VESC_FAULT_UNDER_VOLTAGE,
  VESC_FAULT_DRV,
  VESC_FAULT_ABS_OVER_CURRENT,
  VESC_FAULT_OVER_TEMP_FET,
  VESC_FAULT_OVER_TEMP_MOTOR,
  VESC_FAULT_GATE_DRIVER_OVER_VOLTAGE,
  VESC_FAULT_GATE_DRIVER_UNDER_VOLTAGE,
  VESC_FAULT_MCU_UNDER_VOLTAGE,
  VESC_FAULT_BOOTING_FROM_WATCHDOG_RESET,
  VESC_FAULT_ENCODER_SPI,
  VESC_FAULT_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE,
  VESC_FAULT_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE,
  VESC_FAULT_FLASH_CORRUPTION,
  VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_1,
  VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_2,
  VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_3,
  VESC_FAULT_UNBALANCED_CURRENTS,
  VESC_FAULT_BRK,
  VESC_FAULT_RESOLVER_LOT,
  VESC_FAULT_RESOLVER_DOS,
  VESC_FAULT_RESOLVER_LOS,
  VESC_FAULT_FLASH_CORRUPTION_APP_CFG,
  VESC_FAULT_FLASH_CORRUPTION_MC_CFG,
  VESC_FAULT_ENCODER_NO_MAGNET,
  VESC_FAULT_ENCODER_MAGNET_TOO_STRONG,
  VESC_FAULT_PHASE_FILTER,
  VESC_FAULT_ENCODER_FAULT,
  VESC_FAULT_LV_OUTPUT_FAULT,
  VESC_FAULT_ENCODER_SLIP,
  VESC_FAULT_OVERSPEED,
  VESC_FAULT_UNDERSPEED,
  VESC_FAULT_ABS_OVERSPEED,
  VESC_FAULT_COUNT
} vesc_fault_code_t;

/* HW_TYPE in PONG / FW_VERSION */
typedef enum {
  VESC_HW_TYPE_VESC          = 0,
  VESC_HW_TYPE_VESC_BMS      = 1,
  VESC_HW_TYPE_CUSTOM_MODULE = 2,
} vesc_hw_type_t;

/* Motor limits read by COMM_GET_MCCONF_TEMP and written by COMM_SET_MCCONF_TEMP */
typedef struct {
  float   current_min_scale;        /* 0..1 */
  float   current_max_scale;        /* 0..1 */
  float   min_erpm;                 /* negative = reverse limit */
  float   max_erpm;
  float   min_duty;
  float   max_duty;
  float   watt_min;
  float   watt_max;
  float   in_current_min;
  float   in_current_max;
  uint8_t motor_poles;              /* read only (for speed calculation) */
  float   gear_ratio;               /* read only */
  float   wheel_diameter;           /* read only, m */
} vesc_can_mcconf_temp_t;

/* ---------------------------------------------------------------------------
 * Node table: everything learned about one node id (scaled integers, no floats).
 * A *_tick of 0 means "never received".
 * ------------------------------------------------------------------------- */
typedef struct {
  uint8_t  id;

  /* PONG */
  uint32_t pong_tick;
  uint8_t  hw_type;                 /* vesc_hw_type_t */

  /* COMM_FW_VERSION reply */
  uint32_t fw_tick;
  uint8_t  fw_major;
  uint8_t  fw_minor;
  char     hw_name[VESC_CAN_HW_NAME_LEN];

  /* STATUS 1..6 (only sent if enabled in VESC Tool: App Settings -> General) */
  uint32_t status_tick;             /* last STATUS (1) frame */
  int32_t  erpm;                    /* STATUS   */
  int16_t  current_x10;             /* STATUS   motor current A*10 */
  int16_t  duty_x1000;              /* STATUS   */
  int32_t  amp_hours_x1e4;          /* STATUS_2 */
  int32_t  amp_hours_chg_x1e4;      /* STATUS_2 */
  int32_t  watt_hours_x1e4;         /* STATUS_3 */
  int32_t  watt_hours_chg_x1e4;     /* STATUS_3 */
  int16_t  temp_fet_x10;            /* STATUS_4 degC*10 */
  int16_t  temp_motor_x10;          /* STATUS_4 degC*10 */
  int16_t  current_in_x10;          /* STATUS_4 input current A*10 */
  int16_t  pid_pos_x50;             /* STATUS_4 */
  int32_t  tachometer;              /* STATUS_5 */
  int16_t  v_in_x10;                /* STATUS_5 input voltage V*10 */
  uint32_t status6_tick;            /* last STATUS_6 frame */
  int16_t  adc1_mV;                 /* STATUS_6 ADC1 pin voltage (ADC app: throttle) */
  int16_t  adc2_mV;                 /* STATUS_6 ADC2 pin voltage (ADC app: brake) */
  int16_t  adc3_mV;                 /* STATUS_6 ADC3 pin voltage */
  int16_t  ppm_x1000;               /* STATUS_6 PPM input -1000..1000 */

  /* COMM_GET_VALUES_SELECTIVE reply (vesc_can_request_values). It also updates
     erpm, current_x10, current_in_x10, duty_x1000, v_in_x10, temp_fet_x10, tachometer. */
  uint32_t values_tick;
  uint8_t  fault_code;              /* vesc_fault_code_t */

  /* COMM_GET_MCCONF_TEMP reply / COMM_SET_MCCONF_TEMP ack */
  uint32_t mcconf_tick;
  vesc_can_mcconf_temp_t mcconf;
  uint32_t mcconf_ack_tick;

  /* BMS_SOC_SOH_TEMP_STAT broadcast (VESC BMS, ~10 Hz) */
  uint32_t bms_tick;
  int16_t  bms_v_cell_min_mV;
  int16_t  bms_v_cell_max_mV;
  uint8_t  bms_soc;                 /* 0..255 = 0..100 % */
  uint8_t  bms_soh;                 /* 0..255 = 0..100 % */
  int8_t   bms_t_cell_max;          /* degC */
  uint8_t  bms_flags;               /* bit0 charging, bit1 balancing, bit2 charge allowed, bit3 charge ok */
} vesc_can_node_t;

/* Receive statistics */
typedef struct {
  uint32_t rx_frames;               /* frames taken out of the hardware FIFOs */
  uint32_t rx_ring_overflow;        /* frames dropped because the software ring was full */
  uint32_t rx_hw_lost;              /* hardware FIFO overflow events */
  uint32_t tx_frames;
  uint32_t tx_failed;               /* TX FIFO stayed full / HAL error */
  uint32_t bus_errors;              /* protocol errors seen (LEC) */
  uint32_t bus_off;                 /* bus-off events (recovered automatically) */
} vesc_can_stats_t;

/* Called from vesc_can_process() (main-loop context) for every received standard
   11-bit frame. The VESC core ignores standard ids, so the application uses them. */
typedef void (*vesc_can_sid_handler_t)(uint16_t sid, const uint8_t *data, uint8_t len);

/* ---------------------------------------------------------------------------
 * Setup and main loop
 * ------------------------------------------------------------------------- */
/* Configure filters + RX interrupts and start FDCAN. hfdcan must be initialised
   (MX_FDCAN1_Init) but not started. Returns false on a HAL error. */
bool vesc_can_init(FDCAN_HandleTypeDef *hfdcan, uint8_t my_id);

/* Decode all frames received since the last call, track bus errors and restart the
   controller after a bus-off. Call it often from the main loop. */
void vesc_can_process(void);

/* Register the receiver of standard 11-bit frames (NULL = only log them). */
void vesc_can_set_sid_handler(vesc_can_sid_handler_t handler);

/* ---------------------------------------------------------------------------
 * Write access (all return false if the frame could not be queued)
 * ------------------------------------------------------------------------- */
bool vesc_can_send_eid(uint32_t eid, const uint8_t *data, uint8_t len);   /* raw 29-bit frame */
bool vesc_can_send_sid(uint16_t sid, const uint8_t *data, uint8_t len);   /* raw 11-bit frame (e.g. LispBM event-can-sid) */

bool vesc_can_ping(uint8_t target_id);                                     /* reply -> node.pong_tick */
bool vesc_can_send_buffer(uint8_t target_id, const uint8_t *data, uint16_t len,
                          vesc_can_send_mode_t mode);                     /* any COMM_* packet */
bool vesc_can_request_fw_version(uint8_t target_id);                       /* reply -> node.fw_* */
bool vesc_can_request_values(uint8_t target_id);                           /* VESC_VALUES_MASK -> node.values_tick, fault_code, ... */
bool vesc_can_request_mcconf_temp(uint8_t target_id);                      /* -> node.mcconf_tick, node.mcconf */

/* Set the temporary motor limits in the VESC's RAM (never stored to flash, lost on
   VESC reboot). The VESC acknowledges -> node.mcconf_ack_tick. */
bool vesc_can_set_mcconf_temp(uint8_t target_id, const vesc_can_mcconf_temp_t *conf);

/* Motor commands: the VESC releases the motor after its app timeout (~1 s),
   so resend them periodically (e.g. 50 Hz). THESE CAN SPIN THE MOTOR. */
bool vesc_can_set_duty(uint8_t target_id, int32_t duty_x1e5);              /* -100000..100000 */
bool vesc_can_set_current_mA(uint8_t target_id, int32_t current_mA);
bool vesc_can_set_brake_current_mA(uint8_t target_id, int32_t current_mA);
bool vesc_can_set_erpm(uint8_t target_id, int32_t erpm);

/* ---------------------------------------------------------------------------
 * Read access
 * ------------------------------------------------------------------------- */
const vesc_can_node_t *vesc_can_get_node(uint8_t id);          /* NULL if never heard */
const vesc_can_node_t *vesc_can_get_node_by_index(uint8_t i);  /* iterate 0..VESC_CAN_MAX_NODES-1, NULL = unused */
void vesc_can_get_stats(vesc_can_stats_t *stats);
const char *vesc_can_fault_name(uint8_t fault_code);

/* Print the error state if something went wrong: last protocol error since the
   previous call, TEC/REC, warning/passive/bus-off and the error/bus-off counters. */
void vesc_can_print_bus_errors(void);

#ifdef __cplusplus
}
#endif

#endif /* VESC_CAN_H */
