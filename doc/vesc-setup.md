# VESC setup

This is the VESC Tool configuration the main µC firmware expects (VESC firmware 7.00).
No LispBM script is needed: everything uses standard VESC broadcasts and commands.

## Motor Settings

| Setting | Value | Why |
|---|---|---|
| Motor type | FOC, detection done | |
| Max ERPM | the 25 km/h value printed at boot (22282 for 14 poles, 6:1, 250 mm) | backstop until the main µC has written its limits |
| ERPM Limit Start | 0.90–0.95 | glide holds within ~1–2 % of the pushed speed (at the default 0.8 it is ~4 %) |
| Overspeed fault (`l_additional_faults` bit 1) | **off** | glide lowers `max_erpm`; a push above it would otherwise stop the motor with a fault |
| Motor poles, gear ratio, wheel diameter | real values (here: gear 6:1, wheel 250 mm) | the 25 km/h limit is calculated from them; implausible values block drive |

## App Settings → General

| Setting | Value |
|---|---|
| App to use | ADC |
| CAN mode | VESC |
| CAN baud rate | 500k |
| VESC ID | 104 |
| CAN status rate 1 | 50 Hz with **STATUS** and **STATUS_6** |
| CAN status rate 2 | 5–10 Hz with STATUS_4 and STATUS_5 |

The firmware relies on these broadcasts. Without STATUS and STATUS_6 the console
shows `esc=NO DATA`, glide gives no drive, and mode switches are refused.

## App Settings → ADC

| Setting | Value |
|---|---|
| Control type | **Current No Reverse Brake ADC2** (ADC1 = throttle, ADC2 = brake) |
| ADC1 min / max voltage | from the mapping wizard; set max slightly (0.05–0.1 V) below the real maximum so full throttle reaches 100 % |
| Safe start | on |
| Cruise control button | off |
| Multiple ESCs | off |

Copy the ADC1 minimum and maximum voltage into `DRIVE_THROTTLE_MIN_MV` and
`DRIVE_THROTTLE_MAX_MV` in [`Core/Inc/drive_mode.h`](../Core/Inc/drive_mode.h).

### Why current control

The VESC's max-ERPM limiter only reduces the motor current. It never brakes. In
current control this means:

- the motor stops driving at the speed limit;
- a push can still make the scooter faster;
- the main µC then raises the glide limit.

The other control modes don't work for glide:

| Mode | Problem |
|---|---|
| PID speed | the throttle becomes a speed target, and the PID brakes a push back down |
| Duty cycle | pushing makes the motor regen-brake back to the duty speed |
| Built-in cruise control | holds with the speed PID and doesn't follow pushes |

## Caution: temporary limits and VESC Tool

In GLIDE mode the VESC's RAM holds the glide values (`max_erpm` = glide limit,
`current_max_scale` = 0 while drive is off). If you read the motor configuration in
VESC Tool and then **write** it, these values are stored to flash.

Before changing the VESC configuration, do one of these:

- switch to REGULAR at standstill;
- power-cycle the VESC.
