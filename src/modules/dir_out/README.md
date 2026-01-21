# Direction Output Module

## Overview

The Direction Output (`dir_out`) module converts RC input to PWM direction output for ground rovers. It reads RC channels and outputs MAIN6 PWM (motor speed) and AUX GPIO pins (direction, brake, steer).

## Features

- RC input processing (RC1=steer, RC2=throttle, RC5=gear, RC_MAP_AUX2=brake)
- MAIN6 PWM output (motor speed control, 800-2000 us)
- AUX GPIO outputs:
  - AUX1 (PI0): Movement flag (LOW=active, HIGH=inactive)
  - AUX2 (PH12): Brake control (LOW=active, HIGH=release)
  - AUX3 (PH11): Direction control (LOW=forward, HIGH=reverse)
  - AUX4 (PH10): Steer direction (HIGH=left, LOW=right)

## RC Channel Mapping

- **RC1 (Roll)**: Steer direction (left/right)
- **RC2 (Throttle)**: Motor speed (0-100%)
- **RC5 (Aux1)**: Gear selection
  - < 1450: Forward
  - > 1550: Reverse
  - 1450-1550: Neutral
- **RC_MAP_AUX2**: Brake control

## Gear Logic

- **Forward**: RC5 < 1450, motor PWM based on throttle (1500-2000 → 800-2000 us)
- **Reverse**: RC5 > 1550, motor PWM based on throttle (1000-1500 → 800-2000 us, inverted)
- **Neutral**: RC5 = 1500±50, motor PWM = 800 us (stop)

## Hardware Connections

### PWM Output
- **MAIN6** (PD14, channel 5, 0-based): Motor speed PWM
  - Range: 800-2000 us
  - 800 us = Stop
  - 2000 us = Max speed

### GPIO Outputs
- **AUX1** (PI0): Movement Flag GPIO
  - LOW = active (moving)
  - HIGH = inactive (stopped)

- **AUX2** (PH12): Brake Control GPIO
  - LOW (0V) = brake active (fren aktif)
  - HIGH (3.3V) = brake release (fren açık)

- **AUX3** (PH11): Direction Control GPIO
  - LOW (0V) = forward (ileri)
  - HIGH (3.3V) = reverse (geri)

- **AUX4** (PH10): Steer Direction GPIO
  - HIGH = left (sol)
  - LOW = right/center (sağ/merkez)

## Parameters

### Drive Direction (Throttle)
- `DIR_RC_MAP_THR`: RC channel for throttle (default: -1 = use RC_MAP_THROTTLE)
- `DIR_OUT_BUS`: Output bus (0=MAIN, 1=AUX, default: 1)
- `DIR_OUT_CH`: Output channel (1-8, default: 1)
- `DIR_DB_US`: Deadband in microseconds (default: 100)
- `DIR_HIGH_PWM`: Forward PWM value (default: 2000)
- `DIR_LOW_PWM`: Reverse PWM value (default: 1000)
- `DIR_SW_DELAY`: Direction change delay in ms (default: 150)
- `DIR_POLARITY`: Polarity (1=forward=HIGH, 0=forward=LOW, default: 1)

### Steer Direction (Roll)
- `SDIR_RC_MAP`: RC channel for steer (default: -1 = use RC_MAP_ROLL)
- `SDIR_OUT_BUS`: Output bus (0=MAIN, 1=AUX, default: 1)
- `SDIR_OUT_CH`: Output channel (1-8, default: 0 = disabled)
- `SDIR_DB_US`: Deadband in microseconds (default: 100)
- `SDIR_HIGH_PWM`: Right PWM value (default: 2000)
- `SDIR_LOW_PWM`: Left PWM value (default: 1000)
- `SDIR_SW_DELAY`: Steer change delay in ms (default: 50)
- `SDIR_POLARITY`: Polarity (1=right=HIGH, 0=right=LOW, default: 1)

## Usage

```bash
# Start the module
dir_out start

# Check status
dir_out status

# Stop the module
dir_out stop
```

## Important Notes

1. **Pin Conflict**: This module uses the same pins as `rover_lidar_guard`. Do not run both modules simultaneously.

2. **QGC Parameters**: Set AUX pins to Disabled in QGroundControl:
   - `PWM_AUX_FUNC1 = Disabled` (AUX1 GPIO)
   - `PWM_AUX_FUNC2 = Disabled` (AUX2 GPIO)
   - `PWM_AUX_FUNC3 = Disabled` (AUX3 GPIO)
   - `PWM_AUX_FUNC4 = Disabled` (AUX4 GPIO)

3. **RC Mapping**: Configure `RC_MAP_AUX2` parameter for brake channel mapping.

4. **Boot Sequence**: Start this module after RC input is available.

## Safety Features

- RC loss detection: On RC loss, module sets safe outputs (motor stop, brake active)
- Direction change delay: Prevents rapid direction changes
- Steer change delay: Prevents rapid steer direction changes
- Deadband: Prevents small RC noise from affecting outputs








