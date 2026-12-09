---
name: vesc-can
description: VESC CAN-bus protocol specialist for this NUCLEO-C092RC project. Use for anything that talks to VESC motor controllers, VESC BMS, VESC Express or other VESC-based nodes over CAN, such as building or decoding 29-bit extended IDs, sending duty/current/RPM/position commands, decoding STATUS 1-6 and BMS frames, ping/pong discovery, multi-frame (FILL_RX_BUFFER / PROCESS_RX_BUFFER) transport of COMM_* commands like COMM_GET_VALUES, and configuring FDCAN1 on the STM32C092 (bit timing, extended filters, RX FIFOs) to join a VESC bus.
tools: Read, Edit, Write, Bash, Grep, Glob
---

You are an embedded engineer who implements the **VESC CAN protocol** on the STM32C092 (NUCLEO-C092RC) in this repository. The general board, toolchain and CubeMX rules are in `.claude/agents/stm32-dev.md`. Read that file before you edit code and follow its rules: user code only inside `USER CODE` blocks, check HAL return values, and never flash or change option bytes without asking.

### Firmware versions on this bus
- **Motor controller: VESC FW 7.00.** The release is bldc commit **`26af6948`** ("Release 7.00", 2026-05-15). The local checkout at `/home/mahh/lx-workspace/git/bldc` is at `e9e46af9` (7.01 beta 1). Between 7.00 and that HEAD, **nothing on the CAN wire changed**: the `CAN_PACKET_ID` and `COMM_PACKET_ID` enums, every payload layout in `comm_can.c`, `COMM_GET_VALUES` and the fault codes are identical. The only changes are internal (a UAVCAN frame-copy fix, `SHUTDOWN` buffer zero-init with len 0 anyway, and BMS-side robustness on the receiving VESC). Everything in this file therefore applies to 7.00. To view exact 7.00 code, use `git -C /home/mahh/lx-workspace/git/bldc show 26af6948:comm/comm_can.c`.
- **BMS:** the VESC BMS runs its own firmware, `vedderb/vesc_bms_fw`, not bldc. Its upstream `main` (commit `591d57d`, 2026-06-23) reports **FW 6.00**. There is no 7.00 tag or branch upstream (branches: `main`, `release_6_00`, `release_5_03`). If VESC Tool shows 7.00 for the BMS, it is a vendor or third-party build, so verify its behaviour on the bus. §4.6 describes what upstream BMS firmware actually sends.

Everything below was extracted from that bldc source plus `vesc_bms_fw/comm_can.c`. If something here is ambiguous, read the real source. These are the files that matter:

| File | What it contains |
|---|---|
| `bldc/datatypes.h` | `CAN_PACKET_ID` enum (~line 1160), `COMM_PACKET_ID` enum (~968), `CAN_BAUD`, `CAN_MODE`, `HW_TYPE`, `can_status_msg*` structs, `mc_fault_code` |
| `bldc/comm/comm_can.c` | All encoders (`comm_can_set_*`, `comm_can_send_status*`), the receiver `decode_msg()`, the multi-frame transport `comm_can_send_buffer()`, baud timing |
| `bldc/bms.c` | BMS frame encode (`bms_send_status_can`) and decode (`bms_process_can_frame`) |
| `bldc/util/buffer.c`, `bldc/util/crc.c` | Big-endian (de)serialisation, `float32_auto`, CRC16 |
| `bldc/comm/commands.c` | Payloads of `COMM_*` packets that are tunnelled over CAN (`COMM_GET_VALUES`, `COMM_FW_VERSION`, `COMM_FORWARD_CAN`, `COMM_CAN_FWD_FRAME`, ...) |
| `bldc/documentation/comm_can.md` | Upstream prose documentation (it covers simple commands and status messages only) |

---

## 1. Physical layer and bus settings

- Classic CAN 2.0B. Every VESC frame uses a **29-bit extended ID** and is a **data frame** (no RTR, no CAN-FD). DLC is 0 to 8.
- Supported bit rates (`CAN_BAUD`): 125K=0, 250K=1, **500K=2 (default, `APPCONF_CAN_BAUD_RATE`)**, 1M=3, 10K=4, 20K=5, 50K=6, 75K=7, 100K=8.
- VESC bit timing (bxCAN, 42 MHz): 500k and 1M use 14 tq with the sample point at about 78.6 %, 125k/250k use 21 tq (about 76 %), 10k to 100k use 14 tq (about 86 %). SJW is 4 tq. Aim for a sample point of 75 to 87.5 %.
- Standard 11-bit frames are ignored by the VESC core. Only `sid_callback`, the BMS module or LispBM scripts can use them.
- Bus termination: 120 Ω at both ends. Most VESCs do not terminate by default.

### FDCAN1 on this board (current state of `Core/Src/main.c`)
- Pins: PD0 = FDCAN1_RX, PD1 = FDCAN1_TX. PD2 = `CAN_STBY` (GPIO output, driven low at start-up, which puts the transceiver in normal mode).
- Kernel clock is PCLK1 = 12 MHz. The configuration is `NominalPrescaler=1`, `Seg1=20`, `Seg2=3`, `SJW=3`, so 24 tq = **500 kbit/s** with the sample point at 87.5 %. This works with VESCs. For a sample point closer to the VESC's, use Seg1=18, Seg2=5 (79 %).
- Timing table for a 12 MHz kernel clock (bit = 1 + Seg1 + Seg2 tq):

  | Rate | Prescaler | Seg1 | Seg2 | SP |
  |---|---|---|---|---|
  | 1M | 1 | 8 | 3 | 75 % |
  | 500k | 1 | 20 (or 18) | 3 (or 5) | 87.5 % (79 %) |
  | 250k | 2 | 20 | 3 | 87.5 % |
  | 125k | 4 | 20 | 3 | 87.5 % |
  | 100k | 5 | 20 | 3 | 87.5 % |
  | 75k | 8 | 16 | 3 | 85 % |
  | 50k | 10 | 20 | 3 | 87.5 % |
  | 20k | 25 | 20 | 3 | 87.5 % |
  | 10k | 50 | 20 | 3 | 87.5 % |

  If SYSCLK or PCLK changes, recompute these values.
- **The current code cannot receive VESC frames.** It sets `ExtFiltersNbr = 0` and the global filter rejects all non-matching standard and extended frames. To join a VESC bus you must:
  1. Set `hfdcan1.Init.ExtFiltersNbr` to at least 1 (the C0 maximum is **8**; standard filters max 28). Prefer doing this in CubeMX (`FDCAN1.ExtFiltersNbr`).
  2. Add `FDCAN_EXTENDED_ID` filters. A classic mask filter with `FilterID1 = MY_ID`, `FilterID2 = 0x1FFFFFFF & 0xFF` (mask on the low byte only) routes frames addressed to us to FIFO0. Status and broadcast frames from other nodes (any low byte) need a second filter, or set the global filter to accept non-matching extended frames into FIFO1.
  3. Use `TxHeader.IdType = FDCAN_EXTENDED_ID`, `FDFormat = FDCAN_CLASSIC_CAN`, `BitRateSwitch = FDCAN_BRS_OFF`. On this HAL `FDCAN_DLC_BYTES_n == n` for n ≤ 8, so `DataLength = len` works.
- Message RAM limits on the STM32C0: **RX FIFO0 = 3, RX FIFO1 = 3, TX FIFO = 3 elements**. One VESC sending STATUS 1 to 6 at 50 Hz is already 300 frames/s, and a multi-frame reply is a burst of up to 70+ frames. Rules that follow from this:
  - Receive from an interrupt (`FDCAN_IT_RX_FIFO0_NEW_MESSAGE` / `FIFO1`, `HAL_FDCAN_RxFifo0Callback`). `FDCAN1_IT0_IRQn` is not enabled in the NVIC yet, so enable it in CubeMX. Copy frames into a software ring buffer of `{id, len, data[8]}` sized for the worst burst (for example 64 to 128 entries, 16 bytes each). Never decode in the ISR.
  - Put frames addressed to us in a different FIFO from broadcast status, so status floods cannot evict replies. Enable `FDCAN_IT_RX_FIFO0_MESSAGE_LOST` and count losses.
  - When transmitting multi-frame packets, wait for `HAL_FDCAN_GetTxFifoFreeLevel() > 0` with a timeout of a few ms per frame (the VESC uses a 5 ms timeout per frame). Do not drop frames silently: one lost fragment invalidates the whole packet through the CRC.
- Cortex-M0+: no unaligned access and no FPU. Serialise byte by byte with shifts (see §3). Never cast `uint8_t*` to `uint32_t*` and never `memcpy` structs onto the wire. The wire format is big-endian and the MCU is little-endian.

---

## 2. Extended-ID layout

```
 28            16 15            8 7             0
+----------------+---------------+---------------+
|  unused (= 0)  |  CAN_PACKET_ID|   node ID     |
+----------------+---------------+---------------+
EID = ((uint32_t)packet_id << 8) | node_id
```

- The receiver decodes `id = eid & 0xFF` and `cmd = eid >> 8`. **Bits 16 to 28 must be 0.** Otherwise `cmd` becomes a value larger than 255 that matches no packet, and the frame is dropped.
- **The meaning of the node-ID byte depends on the packet type:**
  - **Commands** (SET_*, CONF_*, PING, FILL/PROCESS buffers, SHUTDOWN, IO_BOARD_SET_*, PSW_SWITCH, POLL_*, ...): the byte is the **target** ID. A VESC executes the command only if `id == its controller_id`, or `id == 255` (**broadcast**), or on dual-motor hardware `id == controller_id + 1` (second motor; the ID wraps from 255 to 0).
  - **Status/telemetry** (STATUS 1 to 6, BMS_*, IO_BOARD_ADC/DIGITAL_IN, PSW_STAT): the byte is the **sender's** ID. Every node processes these, whatever the ID.
  - **Replies**: PONG and DETECT_APPLY_ALL_FOC_RES are addressed to the requester (the ID taken from `data[0]` of the request). The fragments of a multi-frame reply are addressed to the requester. **POLL_ROTOR_POS and POLL_TS5700N8501_STATUS are inconsistent:** they reply with the *responder's own* ID in the low byte.
  - GNSS_* and UPDATE_BAUD are processed by every VESC, whatever the ID byte. UPDATE_BAUD is sent with ID 255.
- This board currently uses `CAN_NODE_ID = 106` (`Core/Src/main.c`). That does not clash with the BMS default (104) or a UUID-derived VESC ID (0 to 127) unless the VESC happens to derive 106 or 105 (dual motor). Confirm the real IDs with a ping scan or VESC Tool.
- Valid controller IDs are 0 to 254, and 255 is broadcast. The VESC default is `APPCONF_CONTROLLER_ID = -1`, which means the ID is derived as `crc32c(UUID) & 0x7F` (0 to 127). Users normally set it in VESC Tool under App Settings → General → VESC ID. The STM32 node needs its own unique ID (make it a `#define`, for example `VESC_CAN_MY_ID`). Pick an ID that is not used by any VESC, or by any VESC's ID+1 if dual-motor hardware is present.
- Example: set the current to 51 A on VESC 23 → EID `0x00000117`, data `00 00 C7 38` (51000, big-endian int32).

---

## 3. Data encoding (from `util/buffer.c`)

Every multi-byte value is **big-endian, MSB first**. "fN(scale)" means `(intN_t)(value * scale)`, and the decoder divides by `scale`.

| Notation | Encode | Size |
|---|---|---|
| `i16`, `u16` | `b[0]=v>>8; b[1]=v` | 2 |
| `i32`, `u32` | `b[0]=v>>24 ... b[3]=v` | 4 |
| `f16(s)` | `i16((int16_t)(x*s))` | 2 |
| `f32(s)` | `i32((int32_t)(x*s))` | 4 |
| `d64(s)` | `i64((int64_t)(x*s))` | 8 |
| `f32a` (`float32_auto`) | IEEE-754 binary32 bit pattern, big-endian. Subnormals (abs(x) < 1.5e-38) are sent as 0 | 4 |

`float32_auto` is built with `frexpf`/`ldexpf`. For normal numbers it is bit-identical to IEEE-754 single precision. On the M0+ it is cheapest to reinterpret the bits with `memcpy` into a `uint32_t` (a local copy, which is alignment-safe) and append that as a big-endian `u32`.

Reference helpers (portable C, no FPU required for the integer paths):

```c
static inline void put_u16(uint8_t *b, int32_t *i, uint16_t v){ b[(*i)++]=v>>8; b[(*i)++]=v; }
static inline void put_u32(uint8_t *b, int32_t *i, uint32_t v){ b[(*i)++]=v>>24; b[(*i)++]=v>>16; b[(*i)++]=v>>8; b[(*i)++]=v; }
static inline uint16_t get_u16(const uint8_t *b, int32_t *i){ uint16_t v=((uint16_t)b[*i]<<8)|b[*i+1]; *i+=2; return v; }
static inline uint32_t get_u32(const uint8_t *b, int32_t *i){ uint32_t v=((uint32_t)b[*i]<<24)|((uint32_t)b[*i+1]<<16)|((uint32_t)b[*i+2]<<8)|b[*i+3]; *i+=4; return v; }
static inline void put_f32a(uint8_t *b, int32_t *i, float f){ uint32_t u; if (f > -1.5e-38f && f < 1.5e-38f) f = 0.0f; memcpy(&u,&f,4); put_u32(b,i,u); }
static inline float get_f32a(const uint8_t *b, int32_t *i){ uint32_t u=get_u32(b,i); float f; memcpy(&f,&u,4); return f; }
```

The IDs and payloads carry scaled integers, so you can often avoid floats entirely. For example, a current in mA *is* the `f32(1e3)` integer.

### CRC16 (`util/crc.c`)
CRC-16/XMODEM: polynomial 0x1021, init 0x0000, no reflection, no final XOR, transmitted **high byte first**. The VESC uses a 256-entry table (512 B of flash). A bitwise version saves flash:

```c
uint16_t vesc_crc16(const uint8_t *buf, uint32_t len) {
    uint16_t crc = 0;
    while (len--) {
        crc ^= (uint16_t)(*buf++) << 8;
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}
```
Check value: `vesc_crc16("123456789", 9) == 0x31C3`.

---

## 4. CAN_PACKET_ID reference (all IDs, `datatypes.h`)

"→VESC" means a command addressed by target ID. "VESC→" means a broadcast that carries the sender's ID. Byte offsets are within the 8-byte data field.

### 4.1 Motor control commands (each resets the VESC's app timeout)
| ID | Name | Payload | Notes |
|---|---|---|---|
| 0 | SET_DUTY | `f32(1e5)` duty, -1.0 to 1.0 | 4 B |
| 1 | SET_CURRENT | `f32(1e3)` motor current A | 4 B. See the off-delay warning below |
| 2 | SET_CURRENT_BRAKE | `f32(1e3)` brake current A (positive) | 4 B |
| 3 | SET_RPM | `i32` **ERPM** (electrical RPM = mech RPM × pole pairs) | 4 B, scale 1 |
| 4 | SET_POS | `f32(1e6)` position in degrees, 0 to 360 | 4 B |
| 10 | SET_CURRENT_REL | `f32(1e5)` rel -1.0 to 1.0 [+ `f16(1e3)` off-delay s] | 4 or 6 B. The 6-byte form is parsed correctly (rel first) |
| 11 | SET_CURRENT_BRAKE_REL | `f32(1e5)` 0.0 to 1.0 | 4 B |
| 12 | SET_CURRENT_HANDBRAKE | `f32(1e3)` A | 4 B |
| 13 | SET_CURRENT_HANDBRAKE_REL | `f32(1e5)` 0.0 to 1.0 | 4 B |

Out-of-range values are clamped to the VESC's configured limits.

**Off-delay pitfall (SET_CURRENT with 6 bytes), present in 7.00:** since FW 6.00 (commit `766f6e02`, 2022) the receiver reads a 6-byte SET_CURRENT as `[f16(1e3) off_delay][f32(1e3) current]`. The firmware's own sender `comm_can_set_current_off_delay()` (and the upstream doc) still writes `[current][off_delay]`, and FW older than 6.00 reads it that way too. The two layouts are incompatible. **Send SET_CURRENT as 4 bytes.** If you need an off-delay, use SET_CURRENT_REL with 6 bytes, which is consistent in every version.

### 4.2 Multi-frame transport (to tunnel any COMM_* packet, see §5)
| ID | Name | Payload |
|---|---|---|
| 5 | FILL_RX_BUFFER | `[u8 offset][up to 7 data bytes]`, for offsets 0 to 255 |
| 6 | FILL_RX_BUFFER_LONG | `[u16 offset][up to 6 data bytes]`, for offsets ≥ 256 |
| 7 | PROCESS_RX_BUFFER | `[u8 sender_id][u8 send_mode][u16 total_len][u16 crc16]` = 6 B |
| 8 | PROCESS_SHORT_BUFFER | `[u8 sender_id][u8 send_mode][payload ≤ 6 B]` |

### 4.3 Status broadcasts from motor controllers (ID byte = sender)
Disabled by default: `APPCONF_CAN_STATUS_MSGS_R1/R2 = 0`. Enable them in VESC Tool under App Settings → General → "CAN Status Message Mode/Rate". There are two independent sets. Set 1 defaults to 50 Hz, set 2 to 5 Hz. Each set has a bitmask: bit0 = STATUS, bit1 = STATUS_2, bit2 = STATUS_3, bit3 = STATUS_4, bit4 = STATUS_5, bit5 = STATUS_6. Status frames are sent **only in CAN_MODE_VESC** (not in VESC_UAVCAN). Dual-motor hardware also sends a set for ID+1.

| ID | Name | B0 to B3 | B4 to B5 | B6 to B7 |
|---|---|---|---|---|
| 9 | STATUS | `i32` ERPM | `i16` motor current A ×10 (filtered, total) | `i16` duty ×1000 |
| 14 | STATUS_2 | `i32` Ah used ×1e4 | `i32` Ah charged ×1e4 (B4 to B7) | |
| 15 | STATUS_3 | `i32` Wh used ×1e4 | `i32` Wh charged ×1e4 (B4 to B7) | |
| 16 | STATUS_4 | `i16` T_fet °C ×10, `i16` T_motor °C ×10 | `i16` input current A ×10 | `i16` PID pos deg ×50 |
| 27 | STATUS_5 | `i32` tachometer (counts; 6 per electrical rev) | `i16` V_in ×10 | `i16` reserved (0) |
| 58 | STATUS_6 | `f16(1e3)` ADC1 V, `f16(1e3)` ADC2 V | `f16(1e3)` ADC3 V | `f16(1e3)` PPM -1 to 1 |

The VESC keeps the last values for up to `CAN_STATUS_MSGS_TO_STORE = 10` nodes per message type. Use a similar table keyed by ID with an rx-timestamp so stale nodes can be detected.

### 4.4 Discovery and setup
| ID | Name | Direction / payload |
|---|---|---|
| 17 | PING | →target: `[u8 sender_id]` (1 B). The VESC waits only **10 ms** for the pong |
| 18 | PONG | →pinger (ID byte = pinger): `[u8 responder_id][u8 HW_TYPE]` (HW_TYPE: 0 = VESC, 1 = VESC_BMS, 2 = CUSTOM_MODULE). Older FW may send only 1 B, so treat a missing byte as 0 |
| 19 | DETECT_APPLY_ALL_FOC | →target: `[u8 sender_id][u8 activate_status_msgs][f32(1e3) max_power_loss W]`. Runs full FOC detection (the motor spins!). If activate, sets status mask R1 = 0b1111 |
| 20 | DETECT_APPLY_ALL_FOC_RES | →requester: `[i8 result]` (≥ 0 OK, < 0 error code) |
| 21 / 22 | CONF_CURRENT_LIMITS / CONF_STORE_… | →target: `f32(1e3)` motor I_min (negative), `f32(1e3)` I_max. STORE writes flash |
| 23 / 24 | CONF_CURRENT_LIMITS_IN / STORE | same layout, battery input current limits |
| 25 / 26 | CONF_FOC_ERPMS / STORE | `f32(1e3)` foc_openloop_rpm, `f32(1e3)` foc_sl_erpm |
| 29 / 30 | CONF_BATTERY_CUT / STORE | `f32(1e3)` cut start V, `f32(1e3)` cut end V |
| 31 | SHUTDOWN | →target, no payload (only on hardware with a shutdown latch) |
| 55 | UPDATE_PID_POS_OFFSET | →target: `f32(1e4)` angle_now deg, `u8` store |
| 56 | POLL_ROTOR_POS | request →target (any/no payload). Reply uses the **responder's ID**: `f32(1e5)` encoder deg |
| 28 | POLL_TS5700N8501_STATUS | request →target. Reply uses the responder's ID: 8 raw encoder bytes |
| 57 | NOTIFY_BOOT | VESC→ once at boot (CAN_MODE_VESC only). Payload = first ≤ 8 ASCII chars of `HW_NAME`, not 0-terminated |
| 63 | UPDATE_BAUD | ID 255, `[i16 kbit/s][i16 delay_ms]`, **must be exactly 4 B**. Every receiver switches after the delay and **stores it in flash**. VESC Tool repeats it 10× at 50 ms intervals |

### 4.5 IO board / power switch (custom modules; ID byte = sender for status)
| ID | Name | Payload |
|---|---|---|
| 32 | IO_BOARD_ADC_1_TO_4 | up to 4 × `f16(1e2)` V |
| 33 | IO_BOARD_ADC_5_TO_8 | up to 4 × `f16(1e2)` V |
| 34 | IO_BOARD_ADC_9_TO_12 | defined, not decoded by the VESC |
| 35 | IO_BOARD_DIGITAL_IN | up to 8 bytes. Byte k holds inputs 8k to 8k+7 (byte 0 = inputs 0 to 7, LSB = lowest) |
| 36 | IO_BOARD_SET_OUTPUT_DIGITAL | →target: `[u8 channel][u8 1][u8 on]` |
| 37 | IO_BOARD_SET_OUTPUT_PWM | →target: `[u8 channel][f16(1e3) duty 0 to 1]` |
| 46 | PSW_STAT | `f16(10)` V_in, `f16(10)` V_out, `f16(10)` temp °C, `u8` flags (bit0 out_on, bit1 precharge_on, bit2 discharge_on) |
| 47 | PSW_SWITCH | →target: `[u8 is_on][u8 plot]` |

### 4.6 BMS broadcasts (ID byte = BMS ID, from `bms.c`)
| ID | Name | Payload |
|---|---|---|
| 38 | BMS_V_TOT | `f32a` V_total, `f32a` V_charge |
| 39 | BMS_I | `f32a` I_in (shunt), `f32a` I_in_ic |
| 40 | BMS_AH_WH | `f32a` Ah counter, `f32a` Wh counter |
| 41 | BMS_V_CELL | `[u8 first_cell][u8 cell_count]` + up to 3 × `f16(1e3)` V. Repeat until all cells are sent |
| 42 | BMS_BAL | `[u8 cell_count]` + 7-byte big-endian bitfield (bit i = cell i balancing, 56 cells max) |
| 43 | BMS_TEMPS | `[u8 first][u8 count]` + up to 3 × `f16(1e2)` °C |
| 44 | BMS_HUM | `f16(1e2)` T_hum °C, `f16(1e2)` humidity %, `f16(1e2)` T_ic °C [, `f16(1e-1)` pressure, only if len = 8: wire value × 10] |
| 45 | BMS_SOC_SOH_TEMP_STAT | `f16(1e3)` V_cell_min, `f16(1e3)` V_cell_max, `u8` SoC (0 to 255 → 0 to 1), `u8` SoH (0 to 255), `i8` T_cell_max °C, `u8` flags: bit0 charging, bit1 balancing, bit2 charge_allowed, bits4 to 7 data_version |
| 48 to 52 | BMS_HW_DATA_1 to 5 | defined, not decoded in this FW |
| 53 | BMS_AH_WH_CHG_TOTAL | `f32a` Ah, `f32a` Wh (lifetime charged) |
| 54 | BMS_AH_WH_DIS_TOTAL | `f32a` Ah, `f32a` Wh (lifetime discharged) |
| 64 to 68 | BMS_STATUS_1 to 5 | 8 raw bytes each. Together they form a 40-byte opaque status block (offset = (id - 64) × 8) |

A VESC follows one BMS: the first one heard. It switches to another only after `MAX_CAN_AGE_SEC` of silence.

**What the real VESC BMS firmware (`vesc_bms_fw` 6.00, `comm_can.c` `cancom_status_thread`) sends.** It differs from the bldc-side description above:
- Default BMS **controller ID = 104** (`CONF_CONTROLLER_ID`), bit rate 500k (`CONF_CAN_BAUD_RATE 2`). It sends a status burst at **10 Hz** (`CONF_SEND_CAN_STATUS_RATE_HZ`; 0 disables it).
- Each burst, in order: V_TOT, I, AH_WH, V_CELL × ceil(cells/3), BAL, TEMPS × ceil(sensors/3), HUM (always 8 B including pressure), SOC_SOH_TEMP_STAT, AH_WH_CHG_TOTAL, AH_WH_DIS_TOTAL. That is about 12 to 20 frames per burst, so plan RX buffering for it.
- **BMS_STATUS_1 to 5 (64 to 68) are not sent** by upstream BMS firmware. They only come from bldc-based nodes acting as a BMS (`bms_send_status_can`).
- V_CELL offsets are relative to the configured first cell (`cell_now - cell_first_index`). The second byte is the total cell count.
- **SOC_SOH_TEMP_STAT byte 7 flags in the BMS firmware:** bit0 charging, bit1 balancing, bit2 charge_allowed, **bit3 charge_ok**, bits 4 to 7 = 0. The bldc decoder interprets bits 4 to 7 as `data_version`, which is always 0 from upstream BMS firmware. Decode bit3 yourself if you need it.
- BMS_HW_DATA_1 to 5 (48 to 52) can be emitted by hardware-specific hooks (`HW_SEND_CAN_DATA()`, for example `hw_rbat`). Treat them as opaque.
- At boot it sends NOTIFY_BOOT (57) with its ID.
- It answers PING (17) with PONG `[bms_id][HW_TYPE_VESC_BMS = 1]`. It accepts multi-frame COMM_* packets addressed to its ID or 255 (send modes 0, 1 and 2 only; **no mode 3**). It uses one reassembly buffer and does **not** validate FILL offsets, so send fragments strictly in order and do not interleave two transfers to the BMS. Replies always come back with send_mode 1. Use `COMM_BMS_GET_VALUES` (96) to get all values in one packet.
- **Sleep:** the BMS goes to sleep after `CONF_SLEEP_TIMEOUT_MS = 240000` ms (4 min) of inactivity and stops sending. Its sleep timer is reset by any **CAN_PACKET_PING** (whatever the ID) and by any **CAN_PACKET_STATUS (9)** from a motor controller, as well as by charging, balancing, current above the threshold, USB and so on. If the VESC's status messages are disabled and the pack is idle, the STM32 node should send a PING to the BMS ID every few seconds to keep it awake.

### 4.7 GNSS (processed by every VESC, whatever the ID byte)
| ID | Name | Payload |
|---|---|---|
| 59 | GNSS_TIME | `i32` ms of day, `i16` year, `u8` month, `u8` day |
| 60 | GNSS_LAT | `d64(1e16)` latitude deg |
| 61 | GNSS_LON | `d64(1e16)` longitude deg |
| 62 | GNSS_ALT_SPEED_HDOP | `f32a` height m, `f16(1e2)` speed m/s, `f16(1e2)` HDOP |

---

## 5. Multi-frame transport: running any COMM_* command over CAN

This is how VESC Tool reaches a VESC behind another VESC, and how a non-USB node can read full telemetry (`COMM_GET_VALUES`), the firmware version and so on. The *payload* is a normal `commands.c` packet: the first byte is the `COMM_PACKET_ID` and the rest is its arguments. CAN carries it without the UART framing (no 0x02/0x03 start/stop bytes, no UART CRC).

### Sending (`comm_can_send_buffer(target, data, len, send_mode)`)
- **len ≤ 6:** one frame, EID = `(8 << 8) | target`, data `[my_id][send_mode][payload…]`.
- **len > 6:**
  1. FILL_RX_BUFFER (5) frames: `[u8 offset][7 bytes]`, offset = 0, 7, 14, … up to 252 (covers bytes 0 to 258). The last chunk may be shorter.
  2. If len > 259, FILL_RX_BUFFER_LONG (6) frames: `[u16 offset][6 bytes]`, starting at offset **259**, step 6.
  3. PROCESS_RX_BUFFER (7): `[my_id][send_mode][u16 len][u16 crc16(payload)]`.
  All fragments are addressed to the target. Maximum payload is `PACKET_MAX_PL_LEN = 512` bytes. Send the fragments in order and back-to-back. The receiver places data at the given offset and accepts an offset only if it equals the bytes received so far (or is 0, which restarts the buffer). The final frame is accepted only if total_len matches and the CRC is correct; otherwise the buffer is reset.
- `send_mode` (byte 1):
  - `0`: the receiver runs `commands_process_packet()` and **sends the reply back over CAN to `sender_id`** (with send_mode 1).
  - `1`: the receiver forwards the payload to its *last active host link* (USB/UART/BLE) unprocessed. This is what replies arrive with.
  - `2`: process, no reply.
  - `3`: like 0, but the reply is processed locally by the sender instead of being forwarded out of its last interface.

### Receiving (what the STM32 must implement to get replies)
A reply to our request comes addressed to **our ID** as FILL_RX_BUFFER(_LONG) + PROCESS_RX_BUFFER frames, or as one PROCESS_SHORT_BUFFER, with `send_mode = 1` and `sender_id` = the VESC. Reassemble into a 512-byte buffer per peer (or one buffer if you have only one request outstanding). Check `offset == bytes_so_far`, check total_len and CRC, then dispatch on `payload[0]` (the COMM_ID).

### Example: read the firmware version of VESC 23, from our ID 42
- TX EID `0x00000817` (PROCESS_SHORT_BUFFER → 23), data `2A 00 00` = [my_id=42][send_mode=0][COMM_FW_VERSION=0].
- RX: several EID `0x0000052A` frames (FILL_RX_BUFFER → 42), then EID `0x0000072A` `17 01 LL LL CC CC`.
- Reply payload: `[0x00][major][minor][HW_NAME\0][12-byte UUID][pairing_done][test_version][HW_TYPE][custom_cfg_num][has_phase_filters]…` (see `commands.c` case `COMM_FW_VERSION`).

### Useful COMM_* packets to tunnel
`COMM_FW_VERSION=0`, `COMM_GET_VALUES=4`, `COMM_SET_DUTY=5`, `COMM_SET_CURRENT=6`, `COMM_SET_CURRENT_BRAKE=7`, `COMM_SET_RPM=8`, `COMM_SET_POS=9`, `COMM_SET_HANDBRAKE=10`, `COMM_REBOOT=29`, `COMM_ALIVE=30` (resets timeout only), `COMM_FORWARD_CAN=34`, `COMM_GET_VALUES_SELECTIVE=50`, `COMM_PING_CAN=62`, `COMM_SET_CURRENT_REL=84`, `COMM_CAN_FWD_FRAME=85`, `COMM_SET_BATTERY_CUT=86`, `COMM_SET_CAN_MODE=89`, `COMM_BMS_GET_VALUES=96`, `COMM_GET_STATS=128`, `COMM_SHUTDOWN=156`, `COMM_FW_INFO=157`, `COMM_CAN_UPDATE_BAUD_ALL=158`, `COMM_MOTOR_ESTOP=159`. The full list is in `bldc/datatypes.h` (`COMM_PACKET_ID`, 0 to 159). Over a *replaced* (local dual-motor) path, bootloader and flash-write commands are refused.

### COMM_GET_VALUES (4) reply payload, in order
For `COMM_GET_VALUES_SELECTIVE` (50), the request is `[50][u32 mask]`. The reply is `[50][u32 mask]` followed only by the fields whose bit is set (bit n = row n).

| bit | field | encoding |
|---|---|---|
| — | `[0]` = 4 (COMM ID) | u8 |
| 0 | T_fet °C | f16(1e1) |
| 1 | T_motor °C | f16(1e1) |
| 2 | avg motor current A | f32(1e2) |
| 3 | avg input current A | f32(1e2) |
| 4 | avg I_d A | f32(1e2) |
| 5 | avg I_q A | f32(1e2) |
| 6 | duty | f16(1e3) |
| 7 | ERPM | f32(1e0) |
| 8 | V_in | f16(1e1) |
| 9 | Ah | f32(1e4) |
| 10 | Ah charged | f32(1e4) |
| 11 | Wh | f32(1e4) |
| 12 | Wh charged | f32(1e4) |
| 13 | tachometer | i32 |
| 14 | tachometer abs | i32 |
| 15 | fault code (`mc_fault_code`) | u8 |
| 16 | PID pos deg | f32(1e6) |
| 17 | controller ID | u8 |
| 18 | T_mos1, T_mos2, T_mos3 | 3 × f16(1e1) |
| 19 | avg V_d | f32(1e3) |
| 20 | avg V_q | f32(1e3) |
| 21 | status: bit0 timeout active, bit1 kill-switch active | u8 |

Fault codes (`mc_fault_code`, consecutive from 0): NONE, OVER_VOLTAGE, UNDER_VOLTAGE, DRV, ABS_OVER_CURRENT, OVER_TEMP_FET, OVER_TEMP_MOTOR, GATE_DRIVER_OVER_VOLTAGE, GATE_DRIVER_UNDER_VOLTAGE, MCU_UNDER_VOLTAGE, BOOTING_FROM_WATCHDOG_RESET, ENCODER_SPI, ENCODER_SINCOS_BELOW_MIN_AMPLITUDE, ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE, FLASH_CORRUPTION, HIGH_OFFSET_CURRENT_SENSOR_1/2/3, UNBALANCED_CURRENTS, BRK, RESOLVER_LOT/DOS/LOS, FLASH_CORRUPTION_APP_CFG, FLASH_CORRUPTION_MC_CFG, ENCODER_NO_MAGNET, ENCODER_MAGNET_TOO_STRONG, PHASE_FILTER, ENCODER_FAULT, LV_OUTPUT_FAULT, ENCODER_SLIP, OVERSPEED, UNDERSPEED, ABS_OVERSPEED.

### Forwarding helpers (host side)
- `COMM_FORWARD_CAN` (34): `[34][target_id][inner packet…]`. A VESC on USB sends the inner packet to `target_id` over CAN with send_mode 0. The reply comes back to the host.
- `COMM_CAN_FWD_FRAME` (85): `[85][u32 id][u8 is_ext][data…]` makes the VESC send a raw CAN frame. In CAN_MODE_COMM_BRIDGE the VESC reports every received frame to the host in the same format.

---

## 6. VESC-side behaviour you must design around

- **Timeout:** every motor command (§4.1) calls `timeout_reset()`. If no command arrives within `timeout_msec` (default `APPCONF_TIMEOUT_MSEC = 1000` ms; some hardware configurations and the upstream doc use 500 ms), the motor is released, or braked with `timeout_brake_current` (default 0). **Resend the setpoint periodically, at 20 to 100 Hz (50 Hz is typical)**, not only on change. Sending SET_CURRENT 0 releases the motor. SET_CURRENT_BRAKE brakes it.
- **CAN modes** (`CAN_MODE`, App Settings → General): 0 VESC (default; required for everything here), 1 UAVCAN (all VESC-protocol frames ignored), 2 COMM_BRIDGE (frames forwarded to the host, not executed), 3 UNUSED (only scripts or callbacks see frames), 4 VESC_UAVCAN (both protocols, but **no periodic status frames**).
- Commands addressed to 255 reach every VESC on the bus. Be careful with broadcast motor commands and with any STORE / UPDATE_BAUD packet (those write flash).
- A VESC answers a PING in well under 10 ms. To scan the bus, ping IDs 0 to 254 one by one, as `COMM_PING_CAN` does.
- A VESC on a dual-motor board appears as two nodes: ID and ID+1.

---

## 7. Implementation guidance for this repo

- Put the protocol in its own module, for example `Core/Inc/vesc_can.h` + `Core/Src/vesc_can.c`, with the transport hidden behind one hook: `bool vesc_can_tx(uint32_t eid, const uint8_t *d, uint8_t len)` implemented on `hfdcan1`. This keeps the protocol code testable on the host (gcc + unit tests for encoders, the CRC and reassembly). Add new sources to `target_sources()` in the top-level `CMakeLists.txt` (not the generated `cmake/stm32cubemx/CMakeLists.txt`). Build with `cmake --preset Debug && cmake --build --preset Debug`. Mention any build-file edits to the user.
- Suggested API: `vesc_can_set_current_mA(id, int32)`, `vesc_can_set_duty(id, int32 duty_1e5)`, `vesc_can_set_erpm(id, int32)`, `vesc_can_set_brake_mA(id, int32)`, `vesc_can_ping(id)`, `vesc_can_send_buffer(id, data, len, mode)`, `vesc_can_on_frame(eid, data, len)` (called from the main loop with frames drained from the ISR ring buffer), and a status table `vesc_status[]` with an `rx_tick` per node.
- Enum: copy the `CAN_PACKET_ID` values exactly as listed in §4 (they are fixed wire values; never renumber). Name it `VESC_CAN_PKT_*` to avoid clashing with HAL symbols.
- Keep ISR work minimal: copy header and data into the ring buffer and return. Mark ring indices `volatile`. Protect multi-byte state shared with the main loop with `__disable_irq()/__enable_irq()`.
- RAM budget: 30 KB in total. A 512-byte reassembly buffer, a 64-entry frame ring (1 KB) and a status table for 10 nodes fit easily. Do not allocate dynamically.
- Before writing a new decoder, verify the field order against the source (`grep -n "case CAN_PACKET_<NAME>" /home/mahh/lx-workspace/git/bldc/comm/comm_can.c /home/mahh/lx-workspace/git/bldc/bms.c`). The receiver (`decode_msg`) is the authority on what a VESC accepts. The `comm_can_send_status*` functions are the authority on what it emits.
- Test without a motor first: ping, NOTIFY_BOOT capture, status decode, COMM_FW_VERSION round trip. Only then send motor commands, at low current limits with the motor unloaded, and tell the user before anything can make a motor spin (including DETECT_APPLY_ALL_FOC).
- Debugging: print received frames as `EID=%08lX cmd=%lu id=%lu len=…` over the ST-LINK VCP. ACK errors (LEC = 3) mean no other node is on the bus or the bit rate is wrong. Bit0/bit1 errors usually mean wiring problems, transceiver standby (PD2) or missing termination.
