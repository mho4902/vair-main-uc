# Drive modes

The scooter has two drive modes, **REGULAR** and **GLIDE**. The main µC (STM32C092)
does not command the motor itself. The VESC's ADC app always drives the motor from
the throttle (ADC1) and the brake (ADC2). The main µC only changes two of the VESC's
temporary limits (`COMM_SET_MCCONF_TEMP`, RAM only, never stored to flash):

| Limit | Used for |
|---|---|
| `max_erpm` | speed limit |
| `current_max_scale` | drive on (scale as configured) / off (0) |

All other temporary limits are written back exactly as they were read from the VESC
at start-up.

The code is in [`Core/Src/drive_mode.c`](../Core/Src/drive_mode.c), and all tuning
values are `#define`s at the top of [`Core/Inc/drive_mode.h`](../Core/Inc/drive_mode.h).

## Overall speed limit

Both modes are limited to **25 km/h** (`DRIVE_SPEED_LIMIT_KMH_X10`). The firmware
converts it to ERPM from the VESC setup info (motor poles, gear ratio, wheel
diameter):

```
ERPM per m/s = (poles / 2) * gear_ratio * 60 / (pi * wheel_diameter)
```

The VESC reduces the motor current from `ERPM Limit Start × max ERPM` up to the
limit, so the motor never drives the scooter faster than 25 km/h (a full-throttle
test peaks at about 24.7 km/h). Downhill or pushing, the scooter can still go faster:
the limit only stops the motor from adding speed, it never brakes.

If the setup info is implausible (wheel diameter outside 100–500 mm, odd pole count,
gear ratio outside 0.05–50), the speed limit cannot be calculated. The firmware then
**blocks motor drive in both modes** and prints `!! MOTOR DRIVE BLOCKED` at boot.

## REGULAR

Normal riding: the throttle controls the motor current as configured in the VESC,
up to the 25 km/h limit.

## GLIDE

The motor holds the speed you push the scooter to, but never makes it faster by
itself. The firmware keeps a glide speed limit *L* and updates it every 20 ms from
the VESC broadcasts:

| Throttle / brake | What happens to *L* |
|---|---|
| Full (≥ 95 %) | When full throttle is reached, *L* = current speed. After that *L* only rises when a push makes the scooter faster (by at least 0.2 km/h for 2 samples). |
| Partial | *L* sinks by `1.2 km/h/s × (100 % − throttle)`, e.g. 75 % → 0.3 km/h/s, 25 % → 0.9 km/h/s. |
| Released (≤ 5 %) or brake on | *L* follows the speed down, so the motor never pulls the scooter back up afterwards. |
| *L* below 2 km/h | No drive at all (`current_max_scale = 0`). Push faster to engage. |

*L* is never above 25 km/h.

Things to know:

- **Holding speed:** the VESC holds slightly below *L*, because the current fades out
  between `ERPM Limit Start × L` and *L*. Expect a one-time drop of about 1–4 %,
  after which the speed stays constant. Because the speed stays below *L*, the
  limit can't creep upwards by itself.
- **Slowing down with partial throttle:** the limit can only cut drive. The
  scooter therefore slows at most as fast as it coasts (about 0.5–1 km/h/s). Keep
  `GLIDE_DECAY_KMH_X10_PER_S` below that, or every partial throttle feels like
  coasting.
- **Brake:** binary, on above 1.5 V on ADC2 (`DRIVE_BRAKE_ON_MV`).
- **Missing data:** if STATUS or STATUS_6 is older than 100 ms, glide switches
  drive off.

## Switching the mode

A mode change is accepted only when **all** of these are true:

1. The ESC data is fresh (STATUS and STATUS_6 younger than 100 ms).
2. The motor stands still: |ERPM| < 150 for at least 300 ms.
3. The throttle is released (≤ 5 %).

Otherwise the request is refused, the reason is printed on the console, and the
"request rejected" flag is set in the CAN status frame.

Ways to switch:

- **User button** on the NUCLEO board: toggles the mode.
- **CAN command** `0x200`, see [CAN interface](can-interface.md).

The board starts in REGULAR. The LEDs show the mode: **green = REGULAR, blue = GLIDE**.

## Console output

The ST-LINK virtual COM port (115200 8N1) shows:

**At boot**, the VESC setup and the speed limit in ERPM:

```
drive: ESC 104 setup: 14 poles, gear 6.000, wheel 250 mm
drive: speed limit 25.0 km/h = 22282 ERPM (ESC max ERPM was 100000)
```

**Every 10 s** and **on every button press**, the drive status:

```
[status] mode=GLIDE speed=3.1 km/h (2760 erpm) limit=3.1 km/h hold=3.1 km/h (drives from 2.0) drive=on vesc=acked esc=ok
        throttle ADC1=2.100V 100% FULL, brake ADC2=0.005V off, max speed 4.7 km/h (4186 erpm) since boot
```

| Field | Meaning |
|---|---|
| `limit` | speed limit sent to the VESC (0.0 while drive is off) |
| `hold` | glide limit *L*, also while it is below the engage speed |
| `drive` | `on` = motor may drive, `OFF` = `current_max_scale` 0 |
| `vesc` | `acked` = VESC confirmed the current limits, `PENDING` = write in progress, `NO-CONF` = limits not read yet |
| `esc` | `ok`, `STALE <age>`, or `NO DATA` (STATUS / STATUS_6 broadcasts not enabled?) |
| `max speed` | highest speed since boot; the button print also shows the highest speed since the last press |

The button print also includes the ESC values (fault, currents, voltage), the BMS
state and any CAN errors.

## Tuning

All values are in [`Core/Inc/drive_mode.h`](../Core/Inc/drive_mode.h):

| Define | Default | Meaning |
|---|---|---|
| `DRIVE_SPEED_LIMIT_KMH_X10` | 250 | overall speed limit, km/h × 10 |
| `DRIVE_THROTTLE_MIN_MV` / `MAX_MV` | 450 / 2100 | ADC1 voltage at 0 % / 100 % (copy from VESC Tool) |
| `DRIVE_THROTTLE_FULL_PCT` | 95 | full throttle threshold (5 % hysteresis) |
| `DRIVE_THROTTLE_RELEASED_PCT` | 5 | released threshold |
| `DRIVE_BRAKE_ON_MV` | 1500 | brake threshold on ADC2 |
| `GLIDE_MIN_KMH_X10` | 20 | glide drives only above this |
| `GLIDE_DECAY_KMH_X10_PER_S` | 12 | limit decay at 0 % throttle, km/h/s × 10 |
| `DRIVE_STANDSTILL_ERPM` / `TIME_MS` | 150 / 300 | standstill detection for mode switches |

## CAN bus load

- **Broadcasts:** the ESC sends STATUS and STATUS_6 at 50 Hz, about 3 % of the
  500 kbit/s bus.
- **Limit writes:** each write is 8 frames plus 1 ack frame. Writes are only sent
  when the limit moves by at least 0.3 km/h, at most every 100 ms, plus a refresh
  every 2 s.
- **Result:** while cruising, the limit writes are just the refresh. While the
  limit changes, they add at most about 3 % bus load.

## Limitations

- **Gravity:** the 25 km/h limit can't stop gravity. Downhill the scooter can go
  faster.
- **First half second after boot:** until the main µC has read and written the
  limits, the VESC runs on its own configured Max ERPM. Set that to the 25 km/h value
  as a backstop (see [VESC setup](vesc-setup.md)).
- **CAN or main µC failure:** the VESC keeps the last limits. The rider can still
  stop the motor by releasing the throttle and can still brake, because both are
  handled directly by the VESC.
