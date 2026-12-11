# CAN interface

The bus runs at 500 kbit/s, classic CAN. The VESC protocol uses 29-bit extended IDs.
The application frames of this board use **standard 11-bit IDs**, which the VESC
core ignores.

| Node | CAN ID |
|---|---|
| Main µC (this board) | 106 |
| VESC motor controller | 104 |
| VESC BMS | 3 |

The IDs are `#define`s in [`Core/Src/main.c`](../Core/Src/main.c).

## Application frames (standard IDs)

### `0x200`: drive mode command → main µC

| Byte | Content |
|---|---|
| B0 | `0` = REGULAR, `1` = GLIDE, `2` = toggle |

The command is only applied at standstill with the throttle released (see
[Drive modes](drive-modes.md#switching-the-mode)). The result is visible in the next
`0x201` frame, which is sent immediately.

For testing, you can send it from the VESC Tool LispBM console:

```lisp
(can-send-sid 0x200 (list 1))   ; GLIDE
(can-send-sid 0x200 (list 0))   ; REGULAR
```

### `0x201`: drive status ← main µC

Sent every 500 ms and immediately after every change or request. All values are
big-endian.

| Byte | Content |
|---|---|
| B0 | mode: `0` = REGULAR, `1` = GLIDE |
| B1 | flags, see below |
| B2–B3 | `u16` speed, km/h × 10 |
| B4–B5 | `u16` active speed limit, km/h × 10 (0 while drive is off) |
| B6 | throttle 0–100 % |
| B7 | rolling counter (increments every frame) |

Flags in B1:

| Bit | Meaning |
|---|---|
| 0 | glide: limit high enough, motor may drive |
| 1 | last mode request was refused |
| 2 | VESC acknowledged the current limits |
| 3 | ESC data stale (no fresh STATUS / STATUS_6) |
| 4 | VESC setup implausible: speed limit unknown, drive blocked |
| 5 | brake on |
| 6 | full throttle |

### `0x123`: button counter (test)

The main µC sends a `u32` button press counter on every button press. A LispBM test
script on the VESC can receive it with `event-can-sid`.

## VESC frames used (extended IDs)

| Direction | Frame | Purpose |
|---|---|---|
| VESC → | `STATUS` (9) | ERPM, motor current, duty, 50 Hz |
| VESC → | `STATUS_6` (58) | ADC1 (throttle), ADC2 (brake), ADC3, PPM voltages, 50 Hz |
| VESC → | `STATUS_4` / `STATUS_5` | temperatures, input current, voltage, tachometer |
| BMS → | `BMS_SOC_SOH_TEMP_STAT` (45) | state of charge, cell voltages |
| → VESC | `COMM_GET_MCCONF_TEMP` | read the temporary limits and setup info at start-up |
| → VESC | `COMM_SET_MCCONF_TEMP` | write `max_erpm` and `current_max_scale` (RAM only) |
| → VESC | `COMM_GET_VALUES_SELECTIVE` | fault code etc. for the button print |

The `COMM_*` packets use the VESC multi-frame transport (`FILL_RX_BUFFER` /
`PROCESS_RX_BUFFER`). The implementation is in
[`Core/Src/vesc_can.c`](../Core/Src/vesc_can.c).
