/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file rover_lidar_guard_pins.h
 *
 * Hardware pin definitions for Rover Lidar Guard module
 *
 * Pin assignments for Pixhawk 6X (px4_fmu-v6x):
 * - MAIN6 (PD14, channel 5, 0-based): Motor speed PWM output
 * - AUX1 (PI0): Movement Flag GPIO (LOW=active/moving, HIGH=inactive/stopped)
 * - AUX2 (PH12): Brake Control GPIO (LOW=brake active, HIGH=brake release)
 * - AUX3 (PH11): Direction Control GPIO (LOW=forward, HIGH=reverse)
 * - AUX4 (PH10): Steer Direction GPIO (HIGH=left, LOW=right/center)
 */

#pragma once

#include <px4_platform_common/px4_config.h>

#ifdef __PX4_NUTTX
#include <nuttx/arch.h>
#include <arch/board/board.h>
#include <stm32_gpio.h>
#endif

// PWM Channel for Motor Speed (MAIN6 = channel 5, 0-based index)
#define RLG_PWM_CHANNEL_MAIN6    5

// GPIO Pin Definitions (using PROBE pins from board.h)
#ifdef CONFIG_BOARD_USE_PROBES
// AUX1 - Movement Flag (PI0)
#define RLG_GPIO_AUX1_MOVEMENT   PROBE_1   // PI0

// AUX2 - Brake Control (PH12)
#define RLG_GPIO_AUX2_BRAKE      PROBE_2   // PH12

// AUX3 - Direction Control (PH11)
#define RLG_GPIO_AUX3_DIRECTION  PROBE_3   // PH11

// AUX4 - Steer Direction (PH10)
#define RLG_GPIO_AUX4_STEER      PROBE_4   // PH10
#else
// Fallback definitions if PROBE pins are not available
// These need to match the board-specific GPIO definitions
#define RLG_GPIO_AUX1_MOVEMENT   (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTI|GPIO_PIN0)
#define RLG_GPIO_AUX2_BRAKE      (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN12)
#define RLG_GPIO_AUX3_DIRECTION  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN11)
#define RLG_GPIO_AUX4_STEER     (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN10)
#endif

// GPIO Logic Levels
#define RLG_GPIO_LOW     0
#define RLG_GPIO_HIGH    1

// GPIO States for Movement Flag
#define RLG_MOVEMENT_ACTIVE     RLG_GPIO_LOW   // LOW = moving
#define RLG_MOVEMENT_INACTIVE   RLG_GPIO_HIGH  // HIGH = stopped

// GPIO States for Brake Control
#define RLG_BRAKE_ACTIVE        RLG_GPIO_LOW   // LOW = brake active (fren aktif)
#define RLG_BRAKE_RELEASE       RLG_GPIO_HIGH  // HIGH = brake release (fren açık)

// GPIO States for Direction Control
#define RLG_DIRECTION_FORWARD   RLG_GPIO_LOW   // LOW = forward (ileri)
#define RLG_DIRECTION_REVERSE   RLG_GPIO_HIGH  // HIGH = reverse (geri)

// GPIO States for Steer Direction
#define RLG_STEER_LEFT          RLG_GPIO_HIGH  // HIGH = left (sol)
#define RLG_STEER_RIGHT         RLG_GPIO_LOW   // LOW = right/center (sağ/merkez)

