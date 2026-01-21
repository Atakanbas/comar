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
 * @file rover_lidar_guard.cpp
 *
 * Rover Lidar Guard Module - Implementation
 *
 * This module provides lidar-based obstacle avoidance/guard system for ground rovers.
 * It subscribes to obstacle_distance uORB topic (from ROS2 companion computer via DDS),
 * analyzes 6-sector obstacle data (180° FOV), and controls motor PWM and GPIO outputs
 * based on a state machine: DISABLED → DRIVE → BRAKE → AVOID
 */

#include "rover_lidar_guard.h"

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

#define MODULE_NAME "rover_lidar_guard"

RoverLidarGuard::RoverLidarGuard() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
}

RoverLidarGuard::~RoverLidarGuard()
{
	// Disable PWM and GPIO outputs
	if (_pwm_initialized) {
		up_pwm_servo_set(RLG_PWM_CHANNEL_MAIN6, 800);
		up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);
	}

	// Set GPIOs to safe state
	set_gpio_output(RLG_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
	set_gpio_output(RLG_GPIO_AUX2_BRAKE, RLG_BRAKE_RELEASE);
	set_gpio_output(RLG_GPIO_AUX3_DIRECTION, RLG_DIRECTION_FORWARD);
	set_gpio_output(RLG_GPIO_AUX4_STEER, RLG_STEER_RIGHT);

	perf_free(_loop_perf);
	perf_free(_state_change_perf);
}

bool RoverLidarGuard::init()
{
	if (!hw_init()) {
		PX4_ERR("Hardware initialization failed");
		return false;
	}

	// Schedule periodic execution at 50 Hz (20 ms interval)
	ScheduleOnInterval(20_ms);

	PX4_INFO("Rover Lidar Guard initialized");
	return true;
}

bool RoverLidarGuard::hw_init()
{
	// Initialize PWM channel (MAIN6 = channel 5)
	uint32_t pwm_mask = (1 << RLG_PWM_CHANNEL_MAIN6);
	int ret = up_pwm_servo_init(pwm_mask);

	if (ret < 0) {
		PX4_ERR("PWM initialization failed: %d", ret);
		return false;
	}

	// Arm PWM outputs
	up_pwm_servo_arm(true, pwm_mask);

	// Set initial PWM value
	_current_pwm = _param_pwm_stop_us.get();
	_target_pwm = _param_pwm_stop_us.get();
	set_pwm_output(_current_pwm);

	_pwm_initialized = true;

#ifdef __PX4_NUTTX
	// Initialize GPIO pins
	px4_arch_configgpio(RLG_GPIO_AUX1_MOVEMENT);
	px4_arch_configgpio(RLG_GPIO_AUX2_BRAKE);
	px4_arch_configgpio(RLG_GPIO_AUX3_DIRECTION);
	px4_arch_configgpio(RLG_GPIO_AUX4_STEER);

	// Set initial GPIO states
	set_gpio_output(RLG_GPIO_AUX1_MOVEMENT, RLG_MOVEMENT_INACTIVE);
	set_gpio_output(RLG_GPIO_AUX2_BRAKE, RLG_BRAKE_RELEASE);
	set_gpio_output(RLG_GPIO_AUX3_DIRECTION, RLG_DIRECTION_FORWARD);
	set_gpio_output(RLG_GPIO_AUX4_STEER, RLG_STEER_RIGHT);

	_gpio_initialized = true;
#endif

	return true;
}

void RoverLidarGuard::parameters_update()
{
	// Check for parameter updates
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}
}

void RoverLidarGuard::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	// Update parameters
	parameters_update();

	// Check if module is enabled
	if (_param_enable.get() == 0) {
		if (_state != RLGState::DISABLED) {
			_state = RLGState::DISABLED;
			update_outputs();
		}

		perf_end(_loop_perf);
		return;
	}

	// Read obstacle distance data
	obstacle_distance_s obstacle_data;
	bool obstacle_data_valid = false;
	hrt_abstime now = hrt_absolute_time();

	if (_obstacle_distance_sub.update(&obstacle_data)) {
		_last_obstacle_data_time = obstacle_data.timestamp;
		obstacle_data_valid = true;
	}

	// Check for timeout
	bool data_timeout = false;
	if (obstacle_data_valid) {
		hrt_abstime elapsed = now - _last_obstacle_data_time;
		if (elapsed > (hrt_abstime)(_param_timeout_ms.get() * 1000)) {
			data_timeout = true;
		}
	} else {
		// No data received yet or timeout
		// For autonomous operation: if no data received yet, don't timeout immediately
		// Allow module to start in DRIVE state and wait for first data
		if (_last_obstacle_data_time > 0) {
			hrt_abstime elapsed = now - _last_obstacle_data_time;
			if (elapsed > (hrt_abstime)(_param_timeout_ms.get() * 1000)) {
				data_timeout = true;
			}
		}
		// If _last_obstacle_data_time == 0, this is first run - don't timeout yet
	}

	// Analyze obstacles
	bool center_obstacle_detected = false;
	bool side_obstacle_detected = false;
	bool data_valid = obstacle_data_valid && !data_timeout;

	if (data_valid) {
		// Valid data available - analyze obstacles
		center_obstacle_detected = analyze_obstacles(obstacle_data);
		side_obstacle_detected = check_side_obstacles(obstacle_data);
	} else if (data_timeout && _param_fail_no_data.get() == 1) {
		// Timeout and fail-safe enabled -> treat as obstacle (brake for safety)
		center_obstacle_detected = true;
		side_obstacle_detected = false;
	}
	// If timeout and fail-safe disabled: keep last state (continue driving if no obstacle was detected)

	// Update state machine
	// For autonomous operation: if no obstacle detected (or timeout with fail-safe off), allow DRIVE state
	update_state_machine(center_obstacle_detected, side_obstacle_detected, data_valid, obstacle_data);

	// Update outputs
	update_outputs();

	// Debug output - continuous logging for autonomous operation
	if (_param_debug.get() == 1) {
		const char *state_names[] = {"DISABLED", "DRIVE", "BRAKE", "AVOID"};

		// Calculate center bin and distance for debug info
		int center_bin = -1;
		uint16_t center_dist = 0;
		if (data_valid && obstacle_data_valid) {
			center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
			if (center_bin >= 0 && center_bin < 72) {
				center_dist = obstacle_data.distances[center_bin];
			}
		}

		PX4_INFO("RLG: State=%s | PWM=%d | Movement=%s | Brake=%s | Center=%d(%dcm@bin%d) | Side=%d | DataValid=%d",
			 state_names[(int)_state],
			 _current_pwm,
			 _gpio_movement == RLG_MOVEMENT_ACTIVE ? "Active" : "Inactive",
			 _gpio_brake == RLG_BRAKE_ACTIVE ? "Active" : "Release",
			 center_obstacle_detected, center_dist, center_bin,
			 side_obstacle_detected,
			 obstacle_data_valid && !data_timeout);
	}

	perf_end(_loop_perf);
}

bool RoverLidarGuard::analyze_obstacles(const obstacle_distance_s &obstacle_data)
{
	// Get center window bins
	uint16_t center_bins[72];
	int num_bins = 0;

	if (!get_center_window_bins(obstacle_data, center_bins, num_bins)) {
		return false; // Not enough valid bins
	}

	// Check if any center bin is below stop threshold
	// Note: min_distance (e.g., 10cm) is a valid reading when obstacle is very close!
	for (int i = 0; i < num_bins; i++) {
		// Check if distance is below stop threshold (including min_distance values like 10cm)
		if (center_bins[i] > 0 &&
		    center_bins[i] < _param_stop_cm_cnt.get()) {
			return true; // Obstacle detected in center window
		}
	}

	return false; // No obstacle in center window
}

bool RoverLidarGuard::get_center_window_bins(const obstacle_distance_s &obstacle_data, uint16_t center_bins[], int &num_bins)
{
	num_bins = 0;

	if (obstacle_data.increment <= 0.0f) {
		return false; // Invalid increment
	}

	// Calculate center window angles
	float center_half_angle = (float)_param_cntr_half_an.get(); // degrees

	// Calculate center bin index (0° forward direction)
	// angle_offset: First bin's angle (e.g., -90°)
	// increment: Angular difference between bins (e.g., 5°)
	// Center bin = (0° - angle_offset) / increment
	int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
	int half_window_bins = (int)(center_half_angle / obstacle_data.increment + 0.5f);
	int start_bin = center_bin - half_window_bins;
	int end_bin = center_bin + half_window_bins;

	// Clamp to valid range
	start_bin = math::max(0, start_bin);
	end_bin = math::min(71, end_bin);

	// Extract center window bins
	for (int i = start_bin; i <= end_bin; i++) {
		uint16_t dist = obstacle_data.distances[i];

		// Check if distance is valid:
		// - Not UINT16_MAX (unknown)
		// - Not max_distance+1 (no obstacle marker)
		// - Greater than 0 (0 is invalid, but min_distance values like 10cm are valid!)
		if (dist != UINT16_MAX &&
		    dist != (obstacle_data.max_distance + 1) &&
		    dist > 0) {
			center_bins[num_bins++] = dist;
		}
	}

	// Check if we have enough valid bins
	return (num_bins >= _param_min_val_bin.get());
}

bool RoverLidarGuard::check_side_obstacles(const obstacle_distance_s &obstacle_data)
{
	if (_param_mode.get() == 0) {
		return false; // Avoid mode disabled
	}

	// Check left and right sectors (outside center window)
	float center_half_angle = (float)_param_cntr_half_an.get();
	float increment = obstacle_data.increment;

	if (increment <= 0.0f) {
		return false;
	}

	// Calculate center bin index (0° forward direction)
	// angle_offset: First bin's angle (e.g., -90°)
	// increment: Angular difference between bins (e.g., 5°)
	// Center bin = (0° - angle_offset) / increment
	int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
	int half_window_bins = (int)(center_half_angle / increment + 0.5f);
	int start_bin = center_bin - half_window_bins;
	int end_bin = center_bin + half_window_bins;

	// Calculate valid FOV range (150° FOV: -75° to +75°)
	// For angle_offset = -75°, valid bins are approximately 0-30
	// But we'll check based on actual data validity
	int fov_start_bin = 0;
	int fov_end_bin = 71;

	// Try to detect FOV boundaries by checking for valid data
	// For 150° FOV with angle_offset=-75°, valid range is typically bin 3-30
	// But we'll be flexible and check all bins, ignoring 65535 values

	// Check left side (bins before center window, within valid FOV)
	// Only check bins that have valid data (not 65535, not min_distance threshold)
	for (int i = fov_start_bin; i < start_bin; i++) {
		uint16_t dist = obstacle_data.distances[i];
		// Skip invalid/unknown bins (65535 or max_distance+1)
		// Note: min_distance values (e.g., 10cm) are valid readings!
		if (dist != UINT16_MAX &&
		    dist != (obstacle_data.max_distance + 1) &&
		    dist > 0 &&
		    dist < _param_stop_cm_side.get()) {
			return true; // Side obstacle detected
		}
	}

	// Check right side (bins after center window, within valid FOV)
	// Only check bins that have valid data (not 65535, not min_distance threshold)
	for (int i = end_bin + 1; i <= fov_end_bin; i++) {
		uint16_t dist = obstacle_data.distances[i];
		// Skip invalid/unknown bins (65535 or max_distance+1)
		// Note: min_distance values (e.g., 10cm) are valid readings!
		if (dist != UINT16_MAX &&
		    dist != (obstacle_data.max_distance + 1) &&
		    dist > 0 &&
		    dist < _param_stop_cm_side.get()) {
			return true; // Side obstacle detected
		}
	}

	return false;
}

void RoverLidarGuard::update_state_machine(bool center_obstacle_detected, bool side_obstacle_detected, bool data_valid, const obstacle_distance_s &obstacle_data)
{
	hrt_abstime now = hrt_absolute_time();
	hrt_abstime debounce_time = (hrt_abstime)(_param_debounce_ms.get() * 1000);

	// State transition logic with debouncing
	switch (_state) {
	case RLGState::DISABLED:
		// Transition to DRIVE if enabled and no center obstacle detected
		// For autonomous operation: start driving even if data is not valid yet (will brake if obstacle detected)
		if (_param_enable.get() == 1 && !center_obstacle_detected) {
			if (_prev_state != RLGState::DISABLED || (now - _state_change_time) >= debounce_time) {
				_state = RLGState::DRIVE;
				_state_change_time = now;
				_prev_state = RLGState::DISABLED;
				perf_count(_state_change_perf);
			}
		}
		break;

	case RLGState::DRIVE:
		// Transition to BRAKE if center obstacle detected
		if (center_obstacle_detected) {
			if (_prev_state != RLGState::DRIVE || (now - _state_change_time) >= debounce_time) {
				_state = RLGState::BRAKE;
				_state_change_time = now;
				_prev_state = RLGState::DRIVE;
				perf_count(_state_change_perf);
			}
		}
		// Transition to AVOID if side obstacle detected (and mode enabled)
		else if (side_obstacle_detected && _param_mode.get() == 1) {
			if (_prev_state != RLGState::DRIVE || (now - _state_change_time) >= debounce_time) {
				_state = RLGState::AVOID;
				_state_change_time = now;
				_prev_state = RLGState::DRIVE;
				perf_count(_state_change_perf);
			}
		}
		// Transition to DISABLED if module disabled
		else if (_param_enable.get() == 0) {
			_state = RLGState::DISABLED;
			_state_change_time = now;
			_prev_state = RLGState::DRIVE;
			perf_count(_state_change_perf);
		}
		break;

	case RLGState::BRAKE:
		// Transition to DRIVE if center obstacle cleared
		// Use hysteresis: obstacle must be above RLG_CLR_CM_CNT (clear threshold) to resume driving
		// This prevents rapid oscillation between BRAKE and DRIVE states
		if (!center_obstacle_detected) {
			// Check if obstacle distance is above clear threshold (hysteresis)
			bool obstacle_cleared = true;
			if (data_valid) {
				// Get center window bins to check actual distance
				uint16_t center_bins[72];
				int num_bins = 0;
				if (get_center_window_bins(obstacle_data, center_bins, num_bins)) {
					// Check if all center bins are above clear threshold
					obstacle_cleared = false;
					for (int i = 0; i < num_bins; i++) {
						if (center_bins[i] >= _param_clr_cm_cnt.get()) {
							obstacle_cleared = true;
							break; // At least one bin is clear
						}
					}
				}
			}

			if (obstacle_cleared) {
				if (_prev_state != RLGState::BRAKE || (now - _state_change_time) >= debounce_time) {
					_state = RLGState::DRIVE;
					_state_change_time = now;
					_prev_state = RLGState::BRAKE;
					perf_count(_state_change_perf);
				}
			}
		}
		// Transition to DISABLED if module disabled
		else if (_param_enable.get() == 0) {
			_state = RLGState::DISABLED;
			_state_change_time = now;
			_prev_state = RLGState::BRAKE;
			perf_count(_state_change_perf);
		}
		break;

	case RLGState::AVOID:
		// Transition to DRIVE if side obstacle cleared
		if (!side_obstacle_detected) {
			if (_prev_state != RLGState::AVOID || (now - _state_change_time) >= debounce_time) {
				_state = RLGState::DRIVE;
				_state_change_time = now;
				_prev_state = RLGState::AVOID;
				perf_count(_state_change_perf);
			}
		}
		// Transition to BRAKE if center obstacle detected
		else if (center_obstacle_detected) {
			if (_prev_state != RLGState::AVOID || (now - _state_change_time) >= debounce_time) {
				_state = RLGState::BRAKE;
				_state_change_time = now;
				_prev_state = RLGState::AVOID;
				perf_count(_state_change_perf);
			}
		}
		// Transition to DISABLED if module disabled
		else if (_param_enable.get() == 0) {
			_state = RLGState::DISABLED;
			_state_change_time = now;
			_prev_state = RLGState::AVOID;
			perf_count(_state_change_perf);
		}
		break;
	}
}

void RoverLidarGuard::update_outputs()
{
	hrt_abstime now = hrt_absolute_time();
	static RLGState last_state_for_output = RLGState::DISABLED;

	// Update PWM based on state
	switch (_state) {
	case RLGState::DISABLED:
		_target_pwm = _param_pwm_stop_us.get();
		_pwm_ramping = false;
		_current_pwm = _target_pwm; // Set immediately
		break;

	case RLGState::DRIVE:
		_target_pwm = _param_pwm_drive_us.get();
		// Start ramp if just entered DRIVE state (from BRAKE or DISABLED) and ramping is enabled
		if (last_state_for_output != RLGState::DRIVE) {
			// State just changed to DRIVE - start ramping
			if (_param_pwm_ramp_ms.get() > 0) {
				_pwm_ramp_start_time = now;
				_pwm_ramping = true;
			} else {
				// Ramping disabled - set PWM directly
				_pwm_ramping = false;
				_current_pwm = _target_pwm;
			}
		}
		// If already in DRIVE state, continue ramping if active (will be handled below)
		break;

	case RLGState::BRAKE:
		_target_pwm = _param_pwm_stop_us.get();
		_pwm_ramping = false;
		_current_pwm = _target_pwm; // Set immediately to stop PWM
		break;

	case RLGState::AVOID:
		_target_pwm = _param_pwm_drive_us.get();
		_pwm_ramping = false;
		_current_pwm = _target_pwm; // Set immediately
		break;
	}

	// Update last_state_for_output for next cycle
	last_state_for_output = _state;

	// Handle PWM ramping
	if (_pwm_ramping && _param_pwm_ramp_ms.get() > 0) {
		hrt_abstime ramp_elapsed = now - _pwm_ramp_start_time;
		uint32_t ramp_time_us = _param_pwm_ramp_ms.get() * 1000;

		if (ramp_elapsed < ramp_time_us) {
			// Linear interpolation
			float ramp_progress = (float)ramp_elapsed / (float)ramp_time_us;
			uint16_t start_pwm = _param_pwm_stop_us.get();
			_current_pwm = start_pwm + (uint16_t)((float)(_target_pwm - start_pwm) * ramp_progress);
		} else {
			// Ramping finished - set to target PWM
			_current_pwm = _target_pwm;
			_pwm_ramping = false;
		}
	} else {
		// No ramping or ramping disabled - set PWM directly to target
		_current_pwm = _target_pwm;
		_pwm_ramping = false;
	}

	// Set PWM output
	set_pwm_output(_current_pwm);

	// Update GPIO outputs based on state
	switch (_state) {
	case RLGState::DISABLED:
		_gpio_movement = RLG_MOVEMENT_INACTIVE;
		_gpio_brake = (_param_brk_act_lvl.get() == 0) ? RLG_BRAKE_ACTIVE : RLG_BRAKE_RELEASE;
		break;

	case RLGState::DRIVE:
		_gpio_movement = RLG_MOVEMENT_ACTIVE;
		_gpio_brake = (_param_brk_act_lvl.get() == 0) ? RLG_BRAKE_RELEASE : RLG_BRAKE_ACTIVE;
		break;

	case RLGState::BRAKE:
		_gpio_movement = RLG_MOVEMENT_INACTIVE;
		_gpio_brake = (_param_brk_act_lvl.get() == 0) ? RLG_BRAKE_ACTIVE : RLG_BRAKE_RELEASE;
		break;

	case RLGState::AVOID:
		_gpio_movement = RLG_MOVEMENT_ACTIVE;
		_gpio_brake = (_param_brk_act_lvl.get() == 0) ? RLG_BRAKE_RELEASE : RLG_BRAKE_ACTIVE;
		// Set steer direction based on which side has obstacle (simplified - always steer right for now)
		_gpio_steer = RLG_STEER_RIGHT;
		break;
	}

	// Set GPIO outputs
	set_gpio_output(RLG_GPIO_AUX1_MOVEMENT, _gpio_movement);
	set_gpio_output(RLG_GPIO_AUX2_BRAKE, _gpio_brake);
	set_gpio_output(RLG_GPIO_AUX3_DIRECTION, _gpio_direction);
	set_gpio_output(RLG_GPIO_AUX4_STEER, _gpio_steer);
}

void RoverLidarGuard::set_pwm_output(uint16_t pwm_us)
{
	// Clamp PWM value to valid range
	pwm_us = math::constrain(pwm_us, (uint16_t)800, (uint16_t)2000);

	// Set PWM value
	up_pwm_servo_set(RLG_PWM_CHANNEL_MAIN6, pwm_us);
	up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);
}

void RoverLidarGuard::set_gpio_output(uint32_t gpio_pin, bool value)
{
#ifdef __PX4_NUTTX
	px4_arch_gpiowrite(gpio_pin, value);
#else
	// Not supported on non-NuttX platforms
	(void)gpio_pin;
	(void)value;
#endif
}

int RoverLidarGuard::print_status()
{
	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("Rover Lidar Guard Status:\n");
	PX4_INFO_RAW("  Enabled: %s\n", _param_enable.get() == 1 ? "Yes" : "No");

	const char *state_names[] = {"DISABLED", "DRIVE", "BRAKE", "AVOID"};
	PX4_INFO_RAW("  State: %s\n", state_names[(int)_state]);
	PX4_INFO_RAW("  PWM Output: %d us\n", _current_pwm);
	PX4_INFO_RAW("  GPIO Movement: %s\n", _gpio_movement == RLG_MOVEMENT_ACTIVE ? "Active" : "Inactive");
	PX4_INFO_RAW("  GPIO Brake: %s\n", _gpio_brake == RLG_BRAKE_ACTIVE ? "Active" : "Release");
	PX4_INFO_RAW("  GPIO Direction: %s\n", _gpio_direction ? "Reverse" : "Forward");
	PX4_INFO_RAW("  GPIO Steer: %s\n", _gpio_steer ? "Left" : "Right");

	perf_print_counter(_loop_perf);
	perf_print_counter(_state_change_perf);

	return 0;
}

int RoverLidarGuard::task_spawn(int argc, char *argv[])
{
	RoverLidarGuard *instance = new RoverLidarGuard();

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

int RoverLidarGuard::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int RoverLidarGuard::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Rover Lidar Guard module provides lidar-based obstacle avoidance/guard system for ground rovers.

The module subscribes to obstacle_distance uORB topic (from ROS2 companion computer via DDS),
analyzes 6-sector obstacle data (180° FOV), and controls motor PWM and GPIO outputs based on
a state machine: DISABLED → DRIVE → BRAKE → AVOID

### Hardware
- MAIN6 PWM (channel 5): Motor speed control (800-2000 us)
- AUX1 GPIO (PI0): Movement flag (LOW=active, HIGH=inactive)
- AUX2 GPIO (PH12): Brake control (LOW=active, HIGH=release)
- AUX3 GPIO (PH11): Direction control (LOW=forward, HIGH=reverse)
- AUX4 GPIO (PH10): Steer direction (HIGH=left, LOW=right)

### Usage
$ rover_lidar_guard start
$ rover_lidar_guard status
$ rover_lidar_guard stop

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rover_lidar_guard", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND("status");
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int rover_lidar_guard_main(int argc, char *argv[])
{
	return RoverLidarGuard::main(argc, argv);
}

