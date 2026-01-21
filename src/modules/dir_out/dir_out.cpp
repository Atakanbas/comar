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
 * @file dir_out.cpp
 *
 * Direction Output Module - Implementation
 *
 * This module converts RC input to PWM direction output.
 * It reads RC channels (RC1=steer, RC2=throttle, RC5=gear, RC_MAP_AUX2=brake)
 * and outputs MAIN6 PWM (motor speed) and AUX GPIO pins (direction, brake, steer).
 */

#include "dir_out.h"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

#include <math.h>
#include <string.h>

#ifdef __PX4_NUTTX
#include <px4_platform_common/px4_config.h>
#include <nuttx/arch.h>
#include <arch/board/board.h>
#include <stm32_gpio.h>
#endif

// Include pin definitions from rover_lidar_guard (same pins)
#include "../rover_lidar_guard/rover_lidar_guard_pins.h"

#define MODULE_NAME "dir_out"

// PWM Channel for Motor Speed (MAIN6 = channel 5, 0-based index)
#define DIR_OUT_PWM_CHANNEL_MAIN6    5

// GPIO Pin Definitions (using same pins as rover_lidar_guard)
#define DIR_OUT_GPIO_AUX1_MOVEMENT   RLG_GPIO_AUX1_MOVEMENT
#define DIR_OUT_GPIO_AUX2_BRAKE     RLG_GPIO_AUX2_BRAKE
#define DIR_OUT_GPIO_AUX3_DIRECTION RLG_GPIO_AUX3_DIRECTION
#define DIR_OUT_GPIO_AUX4_STEER     RLG_GPIO_AUX4_STEER

// Gear thresholds (RC5 channel)
#define GEAR_FORWARD_THRESHOLD  1450  // Below this = forward
#define GEAR_REVERSE_THRESHOLD  1550  // Above this = reverse
#define GEAR_NEUTRAL_CENTER     1500  // Center ±50 = neutral

// RC Channel mappings (0-based indices)
#define RC_CHANNEL_ROLL     0    // RC1 (roll) -> steer
#define RC_CHANNEL_THROTTLE 1    // RC2 (throttle) -> speed
#define RC_CHANNEL_GEAR     4    // RC5 (aux1) -> gear (forward/reverse/neutral)
// RC_MAP_AUX2 -> brake (will be read from parameter)

DirOut::DirOut() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
	// Initialize last RC values
	for (int i = 0; i < input_rc_s::RC_INPUT_MAX_CHANNELS; i++) {
		_last_rc_values[i] = UINT16_MAX;
	}
}

DirOut::~DirOut()
{
	// Disable PWM and GPIO outputs
	if (_pwm_initialized) {
		up_pwm_servo_set(DIR_OUT_PWM_CHANNEL_MAIN6, 800);
		up_pwm_update(1 << DIR_OUT_PWM_CHANNEL_MAIN6);
	}

	// Set GPIOs to safe state
	set_gpio_output(DIR_OUT_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
	set_gpio_output(DIR_OUT_GPIO_AUX2_BRAKE, RLG_BRAKE_RELEASE);
	set_gpio_output(DIR_OUT_GPIO_AUX3_DIRECTION, RLG_DIRECTION_FORWARD);
	set_gpio_output(DIR_OUT_GPIO_AUX4_STEER, RLG_STEER_RIGHT);

	perf_free(_loop_perf);
	perf_free(_rc_lost_perf);
}

bool DirOut::init()
{
	if (!hw_init()) {
		PX4_ERR("Hardware initialization failed");
		return false;
	}

	// Schedule periodic execution at 50 Hz (20 ms interval)
	ScheduleOnInterval(20_ms);

	PX4_INFO("Direction Output initialized");
	return true;
}

bool DirOut::hw_init()
{
	// Initialize PWM channel (MAIN6 = channel 5)
	uint32_t pwm_mask = (1 << DIR_OUT_PWM_CHANNEL_MAIN6);
	int ret = up_pwm_servo_init(pwm_mask);

	if (ret < 0) {
		PX4_ERR("PWM initialization failed: %d", ret);
		return false;
	}

	// Arm PWM outputs
	up_pwm_servo_arm(true, pwm_mask);

	// Set initial PWM value
	_current_pwm = 800;
	set_pwm_output(_current_pwm);

	_pwm_initialized = true;

#ifdef __PX4_NUTTX
	// Initialize GPIO pins
	px4_arch_configgpio(DIR_OUT_GPIO_AUX1_MOVEMENT);
	px4_arch_configgpio(DIR_OUT_GPIO_AUX2_BRAKE);
	px4_arch_configgpio(DIR_OUT_GPIO_AUX3_DIRECTION);
	px4_arch_configgpio(DIR_OUT_GPIO_AUX4_STEER);

	// Set initial GPIO states
	set_gpio_output(DIR_OUT_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
	set_gpio_output(DIR_OUT_GPIO_AUX2_BRAKE, RLG_BRAKE_RELEASE);
	set_gpio_output(DIR_OUT_GPIO_AUX3_DIRECTION, RLG_DIRECTION_FORWARD);
	set_gpio_output(DIR_OUT_GPIO_AUX4_STEER, RLG_STEER_RIGHT);

	_gpio_initialized = true;
#endif

	return true;
}

void DirOut::parameters_update()
{
	// Check for parameter updates
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}
}

void DirOut::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	// Update parameters
	parameters_update();

	// Read RC input
	input_rc_s input_rc;

	if (_input_rc_sub.update(&input_rc)) {
		_last_rc_time = input_rc.timestamp;

		// Check for RC loss
		if (input_rc.rc_lost || input_rc.rc_failsafe) {
			perf_count(_rc_lost_perf);
			// Set safe outputs on RC loss
			_current_pwm = 800;
			set_pwm_output(_current_pwm);
			set_gpio_output(DIR_OUT_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
			set_gpio_output(DIR_OUT_GPIO_AUX2_BRAKE, RLG_BRAKE_ACTIVE);
			set_gpio_output(DIR_OUT_GPIO_AUX3_DIRECTION, RLG_DIRECTION_FORWARD);
			set_gpio_output(DIR_OUT_GPIO_AUX4_STEER, RLG_STEER_RIGHT);
		} else {
			// Process RC input
			process_rc_input(input_rc);
		}
	} else {
		// No RC data - check for timeout
		hrt_abstime now = hrt_absolute_time();
		if (_last_rc_time > 0 && (now - _last_rc_time) > 500_ms) {
			// RC timeout - set safe outputs
			_current_pwm = 800;
			set_pwm_output(_current_pwm);
			set_gpio_output(DIR_OUT_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
			set_gpio_output(DIR_OUT_GPIO_AUX2_BRAKE, RLG_BRAKE_ACTIVE);
		}
	}

	perf_end(_loop_perf);
}

void DirOut::process_rc_input(const input_rc_s &input_rc)
{
	hrt_abstime now = hrt_absolute_time();

	// Get RC channel values
	// RC1 (roll) -> steer
	uint16_t rc_roll = get_rc_channel(input_rc, RC_CHANNEL_ROLL, 1500);

	// RC2 (throttle) -> speed
	uint16_t rc_throttle = get_rc_channel(input_rc, RC_CHANNEL_THROTTLE, 1500);

	// RC5 (aux1) -> gear (forward/reverse/neutral)
	uint16_t rc_gear = get_rc_channel(input_rc, RC_CHANNEL_GEAR, 1500);

	// RC_MAP_AUX2 -> brake (read from parameter, default to channel 6)
	int brake_channel = 5; // Default to RC6 (0-based index 5)
	// TODO: Read from RC_MAP_AUX2 parameter
	uint16_t rc_brake = get_rc_channel(input_rc, brake_channel, 1500);

	// Determine gear state
	GearState new_gear_state = GearState::NEUTRAL;

	if (rc_gear < GEAR_FORWARD_THRESHOLD) {
		new_gear_state = GearState::FORWARD;
	} else if (rc_gear > GEAR_REVERSE_THRESHOLD) {
		new_gear_state = GearState::REVERSE;
	} else {
		new_gear_state = GearState::NEUTRAL;
	}

	// Handle gear change with delay
	if (new_gear_state != _gear_state) {
		if ((now - _gear_change_time) >= (hrt_abstime)(_param_sw_delay.get() * 1000)) {
			_gear_state = new_gear_state;
			_gear_change_time = now;
			_direction_change_time = now;
		}
	} else {
		_gear_change_time = now;
	}

	// Update direction GPIO based on gear state
	bool new_direction = false;

	if (_gear_state == GearState::REVERSE) {
		new_direction = (_param_polarity.get() == 1) ? true : false;
	} else {
		new_direction = (_param_polarity.get() == 1) ? false : true;
	}

	// Apply direction change delay
	if (new_direction != _gpio_direction) {
		if ((now - _direction_change_time) >= (hrt_abstime)(_param_sw_delay.get() * 1000)) {
			_gpio_direction = new_direction;
			_direction_change_time = now;
		}
	} else {
		_direction_change_time = now;
	}

	// Calculate motor PWM based on throttle and gear
	if (_gear_state == GearState::NEUTRAL) {
		_current_pwm = 800; // Stop
	} else {
		// Apply deadband
		uint16_t throttle_centered = rc_throttle;
		if (throttle_centered > 1500) {
			throttle_centered -= _param_db_us.get();
		} else if (throttle_centered < 1500) {
			throttle_centered += _param_db_us.get();
		}

		// Map throttle to PWM range
		if (_gear_state == GearState::FORWARD) {
			// Forward: map 1500-2000 to 800-2000
			if (throttle_centered >= 1500) {
				_current_pwm = 800 + (uint16_t)((float)(throttle_centered - 1500) / 500.0f * 1200.0f);
			} else {
				_current_pwm = 800;
			}
		} else { // REVERSE
			// Reverse: map 1000-1500 to 800-2000 (inverted)
			if (throttle_centered <= 1500) {
				_current_pwm = 800 + (uint16_t)((float)(1500 - throttle_centered) / 500.0f * 1200.0f);
			} else {
				_current_pwm = 800;
			}
		}

		// Clamp to valid range
		_current_pwm = math::constrain(_current_pwm, (uint16_t)800, (uint16_t)2000);
	}

	// Set PWM output
	set_pwm_output(_current_pwm);

	// Update brake GPIO
	bool brake_active = (rc_brake < 1500); // Below center = brake active
	set_gpio_output(DIR_OUT_GPIO_AUX2_BRAKE, brake_active ? RLG_BRAKE_ACTIVE : RLG_BRAKE_RELEASE);

	// Update movement flag GPIO
	bool moving = (_gear_state != GearState::NEUTRAL && _current_pwm > 850);
	set_gpio_output(DIR_OUT_GPIO_AUX1_MOVEMENT, moving ? RLG_MOVEMENT_ACTIVE : RLG_MOVEMENT_INACTIVE);

	// Update direction GPIO
	set_gpio_output(DIR_OUT_GPIO_AUX3_DIRECTION, _gpio_direction ? RLG_DIRECTION_REVERSE : RLG_DIRECTION_FORWARD);

	// Update steer GPIO based on roll channel
	bool steer_left = (rc_roll > 1500);
	// Apply steer change delay
	if (steer_left != _gpio_steer) {
		if ((now - _steer_change_time) >= (hrt_abstime)(_param_sdir_sw_delay.get() * 1000)) {
			_gpio_steer = steer_left;
			_steer_change_time = now;
		}
	} else {
		_steer_change_time = now;
	}

	set_gpio_output(DIR_OUT_GPIO_AUX4_STEER, _gpio_steer ? RLG_STEER_LEFT : RLG_STEER_RIGHT);
}

uint16_t DirOut::get_rc_channel(const input_rc_s &input_rc, int channel_index, uint16_t default_value)
{
	if (channel_index < 0 || channel_index >= input_rc_s::RC_INPUT_MAX_CHANNELS) {
		return default_value;
	}

	if (channel_index >= input_rc.channel_count) {
		return default_value;
	}

	uint16_t value = input_rc.values[channel_index];

	// Check if value is valid (not UINT16_MAX)
	if (value == UINT16_MAX) {
		return default_value;
	}

	return value;
}

void DirOut::set_pwm_output(uint16_t pwm_us)
{
	// Clamp PWM value to valid range
	pwm_us = math::constrain(pwm_us, (uint16_t)800, (uint16_t)2000);

	// Set PWM value
	up_pwm_servo_set(DIR_OUT_PWM_CHANNEL_MAIN6, pwm_us);
	up_pwm_update(1 << DIR_OUT_PWM_CHANNEL_MAIN6);
}

void DirOut::set_gpio_output(uint32_t gpio_pin, bool value)
{
#ifdef __PX4_NUTTX
	px4_arch_gpiowrite(gpio_pin, value);
#else
	// Not supported on non-NuttX platforms
	(void)gpio_pin;
	(void)value;
#endif
}

int DirOut::print_status()
{
	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("Direction Output Status:\n");
	PX4_INFO_RAW("  PWM Output: %d us\n", _current_pwm);
	PX4_INFO_RAW("  Gear State: %s\n", _gear_state == GearState::FORWARD ? "FORWARD" :
		     (_gear_state == GearState::REVERSE ? "REVERSE" : "NEUTRAL"));
	PX4_INFO_RAW("  GPIO Movement: %s\n", _gpio_movement ? "Active" : "Inactive");
	PX4_INFO_RAW("  GPIO Brake: %s\n", _gpio_brake ? "Active" : "Release");
	PX4_INFO_RAW("  GPIO Direction: %s\n", _gpio_direction ? "Reverse" : "Forward");
	PX4_INFO_RAW("  GPIO Steer: %s\n", _gpio_steer ? "Left" : "Right");

	perf_print_counter(_loop_perf);
	perf_print_counter(_rc_lost_perf);

	return 0;
}

int DirOut::task_spawn(int argc, char *argv[])
{
	DirOut *instance = new DirOut();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int DirOut::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int DirOut::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Direction Output module converts RC input to PWM direction output for ground rovers.

The module reads RC channels:
- RC1 (roll) -> Steer direction
- RC2 (throttle) -> Motor speed
- RC5 (aux1) -> Gear (forward/reverse/neutral)
- RC_MAP_AUX2 -> Brake

And outputs:
- MAIN6 PWM (channel 5): Motor speed control (800-2000 us)
- AUX1 GPIO (PI0): Movement flag (LOW=active, HIGH=inactive)
- AUX2 GPIO (PH12): Brake control (LOW=active, HIGH=release)
- AUX3 GPIO (PH11): Direction control (LOW=forward, HIGH=reverse)
- AUX4 GPIO (PH10): Steer direction (HIGH=left, LOW=right)

### Usage
$ dir_out start
$ dir_out status
$ dir_out stop

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("dir_out", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND("status");
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int dir_out_main(int argc, char *argv[])
{
	return DirOut::main(argc, argv);
}

