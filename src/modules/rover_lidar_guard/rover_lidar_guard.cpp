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
#include <inttypes.h>
#include <lib/mathlib/mathlib.h>
#include <poll.h>
#include <unistd.h>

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

	// Initialize steering controller (GPIO-based)
	_steering_controller.init(_param_max_steer.get(), _param_steer_deadband.get(), _param_steer_min_duty.get());

	// Schedule periodic execution at 50 Hz (20 ms interval)
	ScheduleOnInterval(20_ms);

	PX4_INFO("Rover Lidar Guard initialized (Auto mode: %s)",
		_param_auto_mode.get() == 1 ? "ON" : "OFF");
	return true;
}

bool RoverLidarGuard::hw_init()
{
	// Initialize PWM channel for rear motor only
	// MAIN6 = channel 5 (rear motor/drive)
	uint32_t pwm_mask = (1 << RLG_PWM_CHANNEL_MAIN6);
	int ret = up_pwm_servo_init(pwm_mask);

	if (ret < 0) {
		PX4_ERR("PWM initialization failed: %d", ret);
		return false;
	}

	// Arm PWM outputs
	up_pwm_servo_arm(true, pwm_mask);

	// Set initial PWM values
	// Rear motor (MAIN6) - stopped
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
			_state_change_time = 0; // Reset for autostart
			update_outputs();
		}

		perf_end(_loop_perf);
		return;
	}

	// Autostart: If just enabled and in DISABLED state, prepare for immediate DRIVE transition
	if (_state == RLGState::DISABLED && _state_change_time == 0) {
		_state_change_time = 0; // Will trigger immediate transition in update_state_machine
	}

	// Read obstacle distance data
	obstacle_distance_s obstacle_data;
	bool obstacle_data_valid = false;
	hrt_abstime now = hrt_absolute_time();

	if (_obstacle_distance_sub.update(&obstacle_data)) {
		_last_obstacle_data_time = obstacle_data.timestamp;
		obstacle_data_valid = true;
	}

	// A) Stale data gating - Check if data is fresh
	bool data_stale = false;
	if (obstacle_data_valid) {
		hrt_abstime elapsed = now - obstacle_data.timestamp;
		if (elapsed > (hrt_abstime)(_param_timeout_ms.get() * 1000)) {
			data_stale = true;
		}
	} else if (_last_obstacle_data_time > 0) {
		// No new data received, check if last data is stale
		hrt_abstime elapsed = now - _last_obstacle_data_time;
		if (elapsed > (hrt_abstime)(_param_timeout_ms.get() * 1000)) {
			data_stale = true;
		}
	}

	// Analyze obstacles with sanitize layer
	bool center_obstacle_detected = false;
	bool side_obstacle_detected = false;
	bool data_valid = obstacle_data_valid && !data_stale;
	uint16_t sanitized_center_dist = 0;
	uint8_t data_quality = 0; // 0=INVALID, 1=RELIABLE, 2=UNRELIABLE

	if (data_valid) {
		// Valid data available - analyze obstacles with sanitize layer
		center_obstacle_detected = analyze_obstacles(obstacle_data, sanitized_center_dist, data_quality);
		side_obstacle_detected = check_side_obstacles(obstacle_data);
		_last_center_dist = sanitized_center_dist;
		_last_data_quality = data_quality;
	} else if (data_stale && _param_fail_no_data.get() == 1) {
		// Stale data and fail-safe enabled -> treat as obstacle (brake for safety)
		center_obstacle_detected = true;
		side_obstacle_detected = false;
		data_quality = 0; // INVALID
	} else {
		// Use last known values if available
		sanitized_center_dist = _last_center_dist;
		data_quality = _last_data_quality;
	}
	// If stale and fail-safe disabled: keep last state (continue driving if no obstacle was detected)

	// Check armed status
	actuator_armed_s armed;
	if (_actuator_armed_sub.copy(&armed)) {
		_armed = armed.armed;
	}

	// MODE SEPARATION: Legacy vs Autonomous
	if (_param_auto_mode.get() == 1) {
		// ===== AUTONOMOUS MODE =====
		// Full autonomous navigation with encoder feedback and steering control
		// Uses ARV_* parameters
		update_autonomous_state_machine();
		// Note: autonomous mode handles its own motor control (steering + PWM)

	} else {
		// ===== LEGACY MODE =====
		// Simple obstacle stop/go system (no steering, PWM only)
		// Uses RLG_* parameters
		update_state_machine(center_obstacle_detected, side_obstacle_detected, data_valid, data_quality, sanitized_center_dist, obstacle_data);
		update_outputs();  // PWM control based on DRIVE/BRAKE/AVOID states
	}

	// Debug output - continuous logging for autonomous operation
	if (_param_debug.get() == 1) {
		const char *state_names[] = {
			"DISABLED", "IDLE", "CRUISE", "OBSTACLE_DETECT",
			"TURN_LEFT", "TURN_RIGHT", "FORWARD_CLEAR", "RETURN_CENTER",
			"EMERGENCY_STOP", "?", "DRIVE", "BRAKE", "AVOID"
		};

		// Calculate center bin and distance for debug info
		int center_bin = -1;
		uint16_t center_dist = 0;
		hrt_abstime data_age_ms = 0;
		if (obstacle_data_valid) {
			center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
			if (center_bin >= 0 && center_bin < 72) {
				center_dist = obstacle_data.distances[center_bin];
			}
			data_age_ms = (now - obstacle_data.timestamp) / 1000;
		}

		// More readable format for live monitoring
		PX4_INFO("RLG: [%s] PWM:%d | Move:%s | Brake:%s | Obstacle:%s(%dcm@bin%d) | Side:%s | Age:%lums | Valid:%d",
			 state_names[(int)_state],
			 _current_pwm,
			 _gpio_movement == RLG_MOVEMENT_ACTIVE ? "ON" : "OFF",
			 _gpio_brake == RLG_BRAKE_ACTIVE ? "ON" : "OFF",
			 center_obstacle_detected ? "YES" : "NO", center_dist, center_bin,
			 side_obstacle_detected ? "YES" : "NO",
			 (long unsigned int)data_age_ms,
			 data_valid ? 1 : 0);
	}

	perf_end(_loop_perf);
}

bool RoverLidarGuard::analyze_obstacles(const obstacle_distance_s &obstacle_data, uint16_t &center_dist_out, uint8_t &data_quality_out)
{
	center_dist_out = 0;
	data_quality_out = 0; // 0=INVALID, 1=RELIABLE, 2=UNRELIABLE

	// 2.3) Frame kontrolü
	if (obstacle_data.frame != 12) { // MAV_FRAME_BODY_FRD = 12
		PX4_WARN("RLG: Unexpected frame=%d (expected 12=MAV_FRAME_BODY_FRD)", obstacle_data.frame);
		// Continue anyway, but log warning
	}

	// Calculate forward bin index (0° forward direction)
	int i_forward = -1;
	if (obstacle_data.increment > 0.0f) {
		i_forward = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
		i_forward = math::max(0, math::min(71, i_forward)); // Clamp to [0, 71]
	}

	if (i_forward < 0 || i_forward >= 72) {
		return false; // Invalid forward bin
	}

	// Calculate FOV window bins
	float fov_half = (float)_param_fov_deg.get() / 2.0f;
	int half_bins = (int)(fov_half / obstacle_data.increment + 0.5f);
	int start_bin = math::max(0, i_forward - half_bins);
	int end_bin = math::min(71, i_forward + half_bins);

	// 2.1) Normalize/interpret - Sanitize all bins in forward cone
	int valid_count = 0;
	int clear_count = 0;
	int min_eq_count = 0;
	int unknown_count = 0;
	uint16_t valid_distances[72];
	int valid_idx = 0;

	for (int i = start_bin; i <= end_bin; i++) {
		uint16_t raw_cm = obstacle_data.distances[i];

		// Sanitize rules
		if (raw_cm == UINT16_MAX) {
			unknown_count++;
			continue; // INVALID/UNKNOWN
		}

		if (raw_cm == ((uint16_t)obstacle_data.max_distance + 1)) {
			clear_count++;
			continue; // CLEAR (sonsuz gibi)
		}

		if (raw_cm > ((uint16_t)obstacle_data.max_distance + 1)) {
			unknown_count++;
			continue; // INVALID (corrupt)
		}

		if (raw_cm == 0) {
			valid_distances[valid_idx++] = 0;
			valid_count++;
			continue; // VALID (dokunuyor)
		}

		if (raw_cm < obstacle_data.min_distance) {
			unknown_count++;
			continue; // INVALID (fiziksel mümkün değil)
		}

		if (raw_cm == obstacle_data.min_distance) {
			min_eq_count++;
			// ŞÜPHELİ - min_distance anomaly detect'e göre karar verilecek
			continue;
		}

		// Valid measurement (0..max_distance arası ve != min_distance)
		if (raw_cm <= obstacle_data.max_distance) {
			valid_distances[valid_idx++] = raw_cm;
			valid_count++;
		}
	}

	// 2.2) Min-distance anomaly detect
	if (valid_count >= _param_min_val_bin.get()) {
		// Yeterli valid bin var - min_distance'ları zaten UNKNOWN gibi davrandık (valid_distances listesine eklemedik)
		// Continue with normal processing
	} else if (valid_count < _param_min_val_bin.get() && min_eq_count > (end_bin - start_bin + 1) / 2) {
		// %50+ min_distance -> UNRELIABLE
		data_quality_out = 2; // UNRELIABLE
		// UNRELIABLE iken state değişimi YAPMA (last_state koru)
		return false; // No obstacle detected (but data is unreliable)
	}

	if (valid_count == 0 && clear_count > 0) {
		// CLEAR kabul et (engel yok)
		data_quality_out = 1; // RELIABLE
		center_dist_out = obstacle_data.max_distance + 1; // CLEAR marker
		return false; // No obstacle
	}

	if (valid_count < _param_min_val_bin.get()) {
		// Not enough valid bins
		data_quality_out = 0; // INVALID
		return false;
	}

	// Data is RELIABLE
	data_quality_out = 1;

	// 3) Robust center distance calculation
	// Sort valid distances
	for (int i = 0; i < valid_idx - 1; i++) {
		for (int j = i + 1; j < valid_idx; j++) {
			if (valid_distances[i] > valid_distances[j]) {
				uint16_t tmp = valid_distances[i];
				valid_distances[i] = valid_distances[j];
				valid_distances[j] = tmp;
			}
		}
	}

	// Calculate robust center distance based on RLG_ROBUST_MODE
	if (_param_robust_mode.get() == 0) {
		// Minimum (most sensitive)
		center_dist_out = valid_distances[0];
	} else if (_param_robust_mode.get() == 1) {
		// Second-minimum (recommended)
		center_dist_out = (valid_idx > 1) ? valid_distances[1] : valid_distances[0];
	} else {
		// Median (most robust)
		center_dist_out = valid_distances[valid_idx / 2];
	}

	// Check if obstacle detected (below stop threshold)
	if (center_dist_out < (uint16_t)_param_stop_cm_cnt.get()) {
		return true; // Obstacle detected
	}

	return false; // No obstacle
}

bool RoverLidarGuard::get_center_window_bins(const obstacle_distance_s &obstacle_data, uint16_t center_bins[], int &num_bins)
{
	num_bins = 0;

	if (obstacle_data.increment <= 0.0f) {
		return false; // Invalid increment
	}

	// Use FOV_DEG parameter for forward cone (symmetric around 0°)
	// Forward cone = ±FOV_DEG/2 around 0° (forward direction)
	float fov_half_angle = (float)_param_fov_deg.get() / 2.0f; // degrees

	// Calculate center bin index (0° forward direction)
	// angle_offset: First bin's angle (e.g., -90° or -75°)
	// increment: Angular difference between bins (e.g., 5°)
	// Center bin = (0° - angle_offset) / increment
	int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
	int half_window_bins = (int)(fov_half_angle / obstacle_data.increment + 0.5f);
	int start_bin = center_bin - half_window_bins;
	int end_bin = center_bin + half_window_bins;

	// Wrap-around support: clamp to valid range [0, 71]
	start_bin = math::max(0, start_bin);
	end_bin = math::min(71, end_bin);

	// Extract forward cone bins (only valid distances)
	for (int i = start_bin; i <= end_bin; i++) {
		uint16_t dist = obstacle_data.distances[i];

		// Check if distance is valid (MAVLink/PX4 semantiği):
		// - Not UINT16_MAX (65535 = unknown/no data)
		// - Not max_distance+1 ("engel yok" marker)
		// - Greater than 0 (0 is invalid, but min_distance values like 10cm are valid!)
		// CRITICAL: distances[] is uint16_t, never treat 65535 as -1!
		if (dist != UINT16_MAX &&
		    dist != ((uint16_t)obstacle_data.max_distance + 1) &&
		    dist > 0) {
			center_bins[num_bins++] = dist;
		}
	}

	// B) Geçerli bin sayısı şartı: Forward cone'da yeterli valid bin var mı?
	return (num_bins >= _param_min_val_bin.get());
}

bool RoverLidarGuard::check_side_obstacles(const obstacle_distance_s &obstacle_data)
{
	if (_param_mode.get() == 0) {
		return false; // Avoid mode disabled
	}

	// Check left and right sectors (outside forward cone)
	float fov_half_angle = (float)_param_fov_deg.get() / 2.0f;
	float increment = obstacle_data.increment;

	if (increment <= 0.0f) {
		return false;
	}

	// Calculate center bin index (0° forward direction)
	// angle_offset: First bin's angle (e.g., -90° or -75°)
	// increment: Angular difference between bins (e.g., 5°)
	// Center bin = (0° - angle_offset) / increment
	int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
	int half_window_bins = (int)(fov_half_angle / increment + 0.5f);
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
		// CRITICAL: distances[] is uint16_t, values are in cm
		if (dist != UINT16_MAX &&
		    dist != ((uint16_t)obstacle_data.max_distance + 1) &&
		    dist > 0 &&
		    dist < (uint16_t)_param_stop_cm_side.get()) {
			return true; // Side obstacle detected
		}
	}

	// Check right side (bins after center window, within valid FOV)
	// Only check bins that have valid data (not 65535, not min_distance threshold)
	for (int i = end_bin + 1; i <= fov_end_bin; i++) {
		uint16_t dist = obstacle_data.distances[i];
		// Skip invalid/unknown bins (65535 or max_distance+1)
		// Note: min_distance values (e.g., 10cm) are valid readings!
		// CRITICAL: distances[] is uint16_t, values are in cm
		if (dist != UINT16_MAX &&
		    dist != ((uint16_t)obstacle_data.max_distance + 1) &&
		    dist > 0 &&
		    dist < (uint16_t)_param_stop_cm_side.get()) {
			return true; // Side obstacle detected
		}
	}

	return false;
}

void RoverLidarGuard::update_state_machine(bool center_obstacle_detected, bool side_obstacle_detected, bool data_valid, uint8_t data_quality, uint16_t center_dist, const obstacle_distance_s &obstacle_data)
{
	hrt_abstime now = hrt_absolute_time();
	hrt_abstime debounce_time = (hrt_abstime)(_param_debounce_ms.get() * 1000);
	hrt_abstime hold_brake_time = (hrt_abstime)(_param_hold_brake_ms.get() * 1000);

	// 4.2) UNRELIABLE data handling - don't change state, but apply crawl PWM if in DRIVE
	if (data_quality == 2) { // UNRELIABLE
		if (_state == RLGState::DRIVE && _param_pwm_crawl_us.get() > 0) {
			// Apply crawl PWM
			_target_pwm = (uint16_t)math::min(_param_pwm_crawl_us.get(), _param_pwm_max_us.get());
		}
		// Don't change state - keep last state
		return;
	}

	// State transition logic with debouncing
	switch (_state) {
	case RLGState::DISABLED:
		// Transition to DRIVE if enabled
		// For autonomous operation: start driving immediately when enabled (will brake if obstacle detected later)
		// Autostart: If no obstacle detected (or no valid data yet), transition to DRIVE immediately
		if (_param_enable.get() == 1) {
			// If obstacle is clearly detected with valid data, stay in DISABLED (safety)
			// Otherwise, transition to DRIVE (autostart behavior)
			if (!center_obstacle_detected || !data_valid) {
				// No obstacle or no valid data yet - start driving
				// For autostart: transition immediately without debounce on first enable
				if (_state_change_time == 0) {
					// First time entering from DISABLED (autostart) - no debounce, immediate transition
					_state = RLGState::DRIVE;
					_state_change_time = now;
					_prev_state = RLGState::DISABLED;
					perf_count(_state_change_perf);
					PX4_INFO("RLG: Autostart - transitioning to DRIVE state (PWM will be set to MAX)");
				} else if ((now - _state_change_time) >= debounce_time) {
					// Debounce time passed
					_state = RLGState::DRIVE;
					_state_change_time = now;
					_prev_state = RLGState::DISABLED;
					perf_count(_state_change_perf);
				}
			}
		}
		break;

	case RLGState::DRIVE:
		// Transition priority: BRAKE (center) > AVOID (side) > DISABLED
		// D) Debounce: condition must be continuously satisfied for debounce_time
		if (center_obstacle_detected) {
			// Center obstacle detected -> BRAKE (highest priority)
			// Check if condition is new or continuing
			if (!_last_center_obstacle) {
				// Condition just became true - start debounce timer
				_condition_start_time = now;
				_last_center_obstacle = true;
			} else {
				// Condition continues - check if debounce time passed
				hrt_abstime elapsed = now - _condition_start_time;
				if (elapsed >= debounce_time) {
					// Debounce time passed - transition to BRAKE
					_state = RLGState::BRAKE;
					_state_change_time = now;
					_brake_entry_time = now; // Record when BRAKE was entered
					_prev_state = RLGState::DRIVE;
					// Reset tracking for BRAKE state
					_last_center_obstacle = true; // Keep true so BRAKE state knows obstacle is present
					perf_count(_state_change_perf);
					PX4_WARN("RLG: State transition DRIVE -> BRAKE (obstacle at %d cm)", center_dist);
				}
			}
		} else if (side_obstacle_detected && _param_mode.get() == 1) {
			// Side obstacle detected (and mode enabled) -> AVOID
			if (!_last_side_obstacle) {
				// Condition just became true - start debounce timer
				_condition_start_time = now;
				_last_side_obstacle = true;
			} else {
				// Condition continues - check if debounce time passed
				if ((now - _condition_start_time) >= debounce_time) {
					// Debounce time passed - transition to AVOID
					_state = RLGState::AVOID;
					_state_change_time = now;
					_prev_state = RLGState::DRIVE;
					_last_side_obstacle = false; // Reset for next time
					perf_count(_state_change_perf);
				}
			}
		} else if (_param_enable.get() == 0) {
			// Module disabled -> DISABLED
			_state = RLGState::DISABLED;
			_state_change_time = now;
			_prev_state = RLGState::DRIVE;
			_last_center_obstacle = false;
			_last_side_obstacle = false;
			perf_count(_state_change_perf);
		} else {
			// No obstacle detected - but don't reset tracking if we're in the middle of a debounce
			// Only reset if we're not waiting for a transition
			if (!_last_center_obstacle && !_last_side_obstacle) {
				// No pending transitions - safe to reset
				_last_center_obstacle = false;
				_last_side_obstacle = false;
			}
			// If we have a pending transition, keep the tracking state
		}
		break;

	case RLGState::BRAKE: {
		// 4.2) Hold brake minimum time - prevent rapid oscillation
		hrt_abstime time_in_brake = now - _brake_entry_time;
		if (time_in_brake < hold_brake_time) {
			// Must hold BRAKE for minimum time - don't allow transition yet
			// Reset condition tracking to prevent early transition
			_last_center_obstacle = true;
			break;
		}

		// Transition to DRIVE if center obstacle cleared
		// D) Hysteresis + debounce: obstacle must be above RLG_CLR_CM_CNT (clear threshold) to resume driving
		// This prevents rapid oscillation between BRAKE and DRIVE states
		if (!center_obstacle_detected) {
			// Check if obstacle distance is above clear threshold (hysteresis)
			// Use sanitized center_dist from analyze_obstacles
			bool obstacle_cleared = false;
			if (data_valid && data_quality == 1) { // RELIABLE
				// Use sanitized center distance
				if (center_dist >= (uint16_t)_param_clr_cm_cnt.get()) {
					obstacle_cleared = true;
				}
			} else {
				// Not enough valid bins - treat as "no data", keep BRAKE if failsafe enabled
				obstacle_cleared = (_param_fail_no_data.get() == 0);
			}

			// Debounce: condition must be continuously satisfied for debounce_time
			if (obstacle_cleared) {
				// Obstacle cleared - check if this is a new condition or continuing
				if (_last_center_obstacle) {
					// Previous cycle had obstacle, now cleared - start debounce timer
					_condition_start_time = now;
					_last_center_obstacle = false; // Now cleared
				} else {
					// Condition continues (cleared for multiple cycles) - check debounce time
					if ((now - _condition_start_time) >= debounce_time) {
						// Debounce time passed - transition to DRIVE
						_state = RLGState::DRIVE;
						_state_change_time = now;
						_prev_state = RLGState::BRAKE;
						_last_center_obstacle = false; // Reset for next time
						perf_count(_state_change_perf);
						PX4_WARN("RLG: State transition BRAKE -> DRIVE (obstacle cleared, distance %d cm)", center_dist);
					}
				}
			} else {
				// Condition not satisfied (obstacle still present or too close) - reset tracking
				_last_center_obstacle = true; // Obstacle still present
			}
		} else {
			// Center obstacle still detected - reset condition tracking
			_last_center_obstacle = true;
		}
		// Transition to DISABLED if module disabled
		if (_param_enable.get() == 0) {
			_state = RLGState::DISABLED;
			_state_change_time = now;
			_prev_state = RLGState::BRAKE;
			_last_center_obstacle = false;
			perf_count(_state_change_perf);
		}
		break;
	}

	case RLGState::AVOID:
		// Transition to DRIVE if side obstacle cleared (with hysteresis)
		if (!side_obstacle_detected) {
			// Check if side obstacle distance is above clear threshold (hysteresis)
			bool side_obstacle_cleared = true;
			if (data_valid) {
				// Check side bins for clear threshold
				float fov_half_angle = (float)_param_fov_deg.get() / 2.0f;
				float increment = obstacle_data.increment;
				if (increment > 0.0f) {
					int center_bin = (int)((0.0f - obstacle_data.angle_offset) / increment + 0.5f);
					int half_window_bins = (int)(fov_half_angle / increment + 0.5f);
					int start_bin = math::max(0, center_bin - half_window_bins);
					int end_bin = math::min(71, center_bin + half_window_bins);

					side_obstacle_cleared = false;
					// Check left side
					for (int i = 0; i < start_bin; i++) {
						uint16_t dist = obstacle_data.distances[i];
						if (dist != UINT16_MAX &&
						    dist != ((uint16_t)obstacle_data.max_distance + 1) &&
						    dist > 0 &&
						    dist >= (uint16_t)_param_clr_cm_side.get()) {
							side_obstacle_cleared = true;
							break;
						}
					}
					// Check right side
					if (!side_obstacle_cleared) {
						for (int i = end_bin + 1; i <= 71; i++) {
							uint16_t dist = obstacle_data.distances[i];
							if (dist != UINT16_MAX &&
							    dist != ((uint16_t)obstacle_data.max_distance + 1) &&
							    dist > 0 &&
							    dist >= (uint16_t)_param_clr_cm_side.get()) {
								side_obstacle_cleared = true;
								break;
							}
						}
					}
				}
			}

			// Debounce: condition must be continuously satisfied for debounce_time
			if (side_obstacle_cleared) {
				if (_prev_state != RLGState::AVOID || (now - _state_change_time) >= debounce_time) {
					_state = RLGState::DRIVE;
					_state_change_time = now;
					_prev_state = RLGState::AVOID;
					perf_count(_state_change_perf);
				}
			} else {
				// Condition not satisfied - reset debounce timer
				_state_change_time = now;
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
		// 5) PWM hard clamp - never exceed RLG_PWM_MAX_US
		// DRIVE state: PWM = MAX (brake OFF)
		_target_pwm = (uint16_t)math::min(_param_pwm_drive_us.get(), _param_pwm_max_us.get());
		// Start ramp if just entered DRIVE state (from BRAKE or DISABLED) and ramping is enabled
		if (last_state_for_output != RLGState::DRIVE) {
			// State just changed to DRIVE - start ramping
			if (_param_pwm_ramp_ms.get() > 0) {
				_pwm_ramp_start_time = now;
				_pwm_ramping = true;
			} else {
				// Ramping disabled - set PWM directly to MAX
				_pwm_ramping = false;
				_current_pwm = _target_pwm;
			}
		} else {
			// Already in DRIVE - ensure PWM is at target (in case ramping finished)
			if (!_pwm_ramping) {
				_current_pwm = _target_pwm;
			}
		}
		// If already in DRIVE state, continue ramping if active (will be handled below)
		break;

	case RLGState::BRAKE:
		// 5) PWM hard clamp
		// BRAKE state: PWM = MIN (brake ON)
		_target_pwm = (uint16_t)math::min(_param_pwm_stop_us.get(), _param_pwm_max_us.get());
		_pwm_ramping = false;
		_current_pwm = _target_pwm; // Set immediately to MIN PWM (brake)
		break;

	case RLGState::AVOID:
		// 5) PWM hard clamp
		_target_pwm = (uint16_t)math::min(_param_pwm_drive_us.get(), _param_pwm_max_us.get());
		_pwm_ramping = false;
		_current_pwm = _target_pwm; // Set immediately
		break;
	}

	// Update last_state_for_output for next cycle
	last_state_for_output = _state;

	// Handle PWM ramping with step-based approach (RLG_RAMP_STEP_US + RLG_RAMP_PERIOD_MS)
	if (_pwm_ramping && _param_pwm_ramp_ms.get() > 0) {
		hrt_abstime ramp_elapsed = now - _pwm_ramp_start_time;
		uint32_t ramp_time_us = _param_pwm_ramp_ms.get() * 1000;

		if (ramp_elapsed < ramp_time_us) {
			// Step-based ramping: increment by RLG_RAMP_STEP_US every RLG_RAMP_PERIOD_MS
			uint16_t start_pwm = _param_pwm_stop_us.get(); // Start from stop PWM
			hrt_abstime ramp_period = (hrt_abstime)(_param_ramp_period_ms.get() * 1000);
			int steps = (int)(ramp_elapsed / ramp_period);
			uint16_t ramp_pwm = start_pwm + (steps * _param_ramp_step_us.get());
			_current_pwm = math::min(ramp_pwm, _target_pwm); // Don't exceed target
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

	// 5) PWM hard clamp - final safety check (never exceed RLG_PWM_MAX_US)
	_current_pwm = math::min(_current_pwm, (uint16_t)_param_pwm_max_us.get());
	_current_pwm = math::max(_current_pwm, (uint16_t)math::min(_param_pwm_stop_us.get(), _param_pwm_max_us.get()));

	// Set PWM output - ALWAYS update every cycle to ensure hardware is updated
	// DRIVE state: PWM = MAX (2000 us), BRAKE state: PWM = MIN (800 us)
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

	// Set PWM value - ensure both set and update are called
	up_pwm_servo_set(RLG_PWM_CHANNEL_MAIN6, pwm_us);
	up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);

	// Force update again to ensure hardware register is written (some hardware needs double update)
	up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);

	// Force update multiple times to override pwm_out driver (which runs at higher frequency)
	// This ensures our PWM value takes precedence over actuator_outputs
	up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);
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
	hrt_abstime now = hrt_absolute_time();

	// Read latest obstacle distance data (synchronized with current time)
	obstacle_distance_s obstacle_data;
	bool obstacle_data_valid = _obstacle_distance_sub.copy(&obstacle_data);
	hrt_abstime data_age_ms = 0;

	if (obstacle_data_valid) {
		data_age_ms = (now - obstacle_data.timestamp) / 1000;
	}

	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("═══════════════════════════════════════════════════════════\n");
	PX4_INFO_RAW("Rover Lidar Guard - Live Status (Synchronized)\n");
	PX4_INFO_RAW("═══════════════════════════════════════════════════════════\n");

	// Module Status
	PX4_INFO_RAW("MODULE STATUS:\n");
	PX4_INFO_RAW("  Enabled: %s\n", _param_enable.get() == 1 ? "Yes" : "No");

	const char *state_names[] = {
		"DISABLED", "IDLE", "CRUISE", "OBSTACLE_DETECT",
		"TURN_LEFT", "TURN_RIGHT", "FORWARD_CLEAR", "RETURN_CENTER",
		"EMERGENCY_STOP", "?", "DRIVE", "BRAKE", "AVOID"
	};
	PX4_INFO_RAW("  State: %s\n", state_names[(int)_state]);
	PX4_INFO_RAW("  PWM Output: %d us\n", _current_pwm);
	PX4_INFO_RAW("  GPIO Movement: %s\n", _gpio_movement == RLG_MOVEMENT_ACTIVE ? "Active" : "Inactive");
	PX4_INFO_RAW("  GPIO Brake: %s\n", _gpio_brake == RLG_BRAKE_ACTIVE ? "Active" : "Release");
	PX4_INFO_RAW("  GPIO Direction: %s\n", _gpio_direction ? "Reverse" : "Forward");
	PX4_INFO_RAW("  GPIO Steer: %s\n", _gpio_steer ? "Left" : "Right");

	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("OBSTACLE DISTANCE (Live - Synchronized):\n");

	if (obstacle_data_valid) {
		// Calculate center bin
		int center_bin = -1;
		uint16_t center_dist = 0;
		if (obstacle_data.increment > 0.0f) {
			center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
			if (center_bin >= 0 && center_bin < 72) {
				center_dist = obstacle_data.distances[center_bin];
			}
		}

		// Analyze obstacles for current data (with sanitize layer)
		uint16_t sanitized_center_dist = 0;
		uint8_t data_quality = 0;
		bool center_obstacle = analyze_obstacles(obstacle_data, sanitized_center_dist, data_quality);
		bool side_obstacle = check_side_obstacles(obstacle_data);

		// 6) Data Quality and Status
		const char *quality_names[] = {"INVALID", "RELIABLE", "UNRELIABLE"};
		PX4_INFO_RAW("  Data Age: %lu ms %s\n",
			(long unsigned int)data_age_ms,
			data_age_ms < (hrt_abstime)(_param_timeout_ms.get() * 1000) ? "(FRESH ✓)" : "(STALE ⚠️)");
		PX4_INFO_RAW("  Data Quality: %s\n", quality_names[data_quality]);
		PX4_INFO_RAW("  Frame: %d %s\n", obstacle_data.frame, obstacle_data.frame == 12 ? "(MAV_FRAME_BODY_FRD ✓)" : "(⚠️ unexpected)");
		PX4_INFO_RAW("  Angle Offset: %.1f°\n", (double)obstacle_data.angle_offset);
		PX4_INFO_RAW("  Increment: %.1f°\n", (double)obstacle_data.increment);
		PX4_INFO_RAW("  FOV: ±%.1f° (RLG_FOV_DEG=%" PRId32 ")\n", (double)_param_fov_deg.get() / 2.0, _param_fov_deg.get());
		PX4_INFO_RAW("  Center Bin: %d (0° forward)\n", center_bin);
		PX4_INFO_RAW("  Center Distance (raw): %d cm\n", center_dist);
		PX4_INFO_RAW("  Center Distance (sanitized/robust): %d cm\n", sanitized_center_dist);
		PX4_INFO_RAW("  Center Obstacle: %s\n", center_obstacle ? "YES ⚠️" : "NO ✓");
		PX4_INFO_RAW("  Side Obstacle: %s\n", side_obstacle ? "YES ⚠️" : "NO ✓");
		PX4_INFO_RAW("  Min Distance: %d cm\n", obstacle_data.min_distance);
		PX4_INFO_RAW("  Max Distance: %d cm\n", obstacle_data.max_distance);

		// Show forward cone distances (key bins)
		PX4_INFO_RAW("\n");
		PX4_INFO_RAW("  Forward Cone Distances (±%" PRId32 "°):\n", _param_fov_deg.get() / 2);
		if (center_bin >= 0 && center_bin < 72) {
			float fov_half = (float)_param_fov_deg.get() / 2.0f;
			int half_bins = (int)(fov_half / obstacle_data.increment + 0.5f);
			int start_bin = math::max(0, center_bin - half_bins);
			int end_bin = math::min(71, center_bin + half_bins);

			PX4_INFO_RAW("    Bins [%d-%d]: ", start_bin, end_bin);
			int valid_count = 0;
			for (int i = start_bin; i <= end_bin && i < 72; i++) {
				uint16_t dist = obstacle_data.distances[i];
				if (dist != UINT16_MAX && dist != ((uint16_t)obstacle_data.max_distance + 1) && dist > 0) {
					valid_count++;
				}
			}
			PX4_INFO_RAW("%d valid bins\n", valid_count);

			// Show key bins: center ±3 bins (more detailed)
			PX4_INFO_RAW("    Key bins (center ±3): ");
			for (int i = math::max(0, center_bin - 3); i <= math::min(71, center_bin + 3); i++) {
				uint16_t dist = obstacle_data.distances[i];
				float angle = obstacle_data.angle_offset + (i * obstacle_data.increment);
				if (dist == UINT16_MAX) {
					PX4_INFO_RAW("[bin%d:---] ", i);
				} else if (dist == ((uint16_t)obstacle_data.max_distance + 1)) {
					PX4_INFO_RAW("[bin%d:---] ", i);
				} else {
					PX4_INFO_RAW("[bin%d:%.0f°=%dcm] ", i, (double)angle, dist);
				}
			}
			PX4_INFO_RAW("\n");
		}

		// Thresholds
		PX4_INFO_RAW("\n");
		PX4_INFO_RAW("  Thresholds:\n");
		PX4_INFO_RAW("    Stop (Center): %" PRId32 " cm\n", _param_stop_cm_cnt.get());
		PX4_INFO_RAW("    Clear (Center): %" PRId32 " cm (Hysteresis)\n", _param_clr_cm_cnt.get());
		PX4_INFO_RAW("    Stop (Side): %" PRId32 " cm\n", _param_stop_cm_side.get());
		PX4_INFO_RAW("    Clear (Side): %" PRId32 " cm\n", _param_clr_cm_side.get());

		// Decision logic
		PX4_INFO_RAW("\n");
		PX4_INFO_RAW("  Decision Logic:\n");
		if (center_obstacle) {
			PX4_INFO_RAW("    → Center obstacle detected → BRAKE state\n");
		} else if (center_dist > 0) {
			if (center_dist < (uint16_t)_param_stop_cm_cnt.get()) {
				PX4_INFO_RAW("    → Center distance (%d cm) < Stop threshold (%" PRId32 " cm) → BRAKE\n",
					center_dist, _param_stop_cm_cnt.get());
			} else if (center_dist >= (uint16_t)_param_clr_cm_cnt.get()) {
				PX4_INFO_RAW("    → Center distance (%d cm) >= Clear threshold (%" PRId32 " cm) → DRIVE\n",
					center_dist, _param_clr_cm_cnt.get());
			} else {
				PX4_INFO_RAW("    → Center distance (%d cm) in hysteresis zone [%" PRId32 "-%" PRId32 "] → Keep current state\n",
					center_dist, _param_stop_cm_cnt.get(), _param_clr_cm_cnt.get());
			}
		}

		// 6) State transition info with timers
		PX4_INFO_RAW("\n");
		PX4_INFO_RAW("  State Transition:\n");
		hrt_abstime debounce_time = (hrt_abstime)(_param_debounce_ms.get() * 1000);
		hrt_abstime hold_brake_time = (hrt_abstime)(_param_hold_brake_ms.get() * 1000);
		hrt_abstime time_since_condition = now - _condition_start_time;

		if (_state == RLGState::BRAKE) {
			hrt_abstime time_in_brake = now - _brake_entry_time;
			if (time_in_brake < hold_brake_time) {
				PX4_INFO_RAW("    Hold Brake: %lu ms remaining (min hold time)\n",
					(long unsigned int)((hold_brake_time - time_in_brake) / 1000));
			}
		}

		if (_state == RLGState::DRIVE && center_obstacle) {
			// In DRIVE, obstacle detected - show debounce progress
			if (time_since_condition < debounce_time) {
				PX4_INFO_RAW("    Debounce: %lu ms remaining (obstacle detected, waiting...)\n",
					(long unsigned int)((debounce_time - time_since_condition) / 1000));
			} else {
				PX4_INFO_RAW("    Debounce: Ready → Should transition to BRAKE\n");
			}
		} else if (_state == RLGState::BRAKE && !center_obstacle) {
			// In BRAKE, obstacle cleared - show debounce progress
			if (time_since_condition < debounce_time) {
				PX4_INFO_RAW("    Debounce: %lu ms remaining (obstacle cleared, waiting...)\n",
					(long unsigned int)((debounce_time - time_since_condition) / 1000));
			} else {
				PX4_INFO_RAW("    Debounce: Ready → Should transition to DRIVE\n");
			}
		} else {
			PX4_INFO_RAW("    Debounce: Stable (no pending transition)\n");
		}

		// PWM info
		PX4_INFO_RAW("\n");
		PX4_INFO_RAW("  PWM Control:\n");
		PX4_INFO_RAW("    Current: %d us\n", _current_pwm);
		PX4_INFO_RAW("    Target: %d us\n", _target_pwm);
		PX4_INFO_RAW("    Max Clamp: %" PRId32 " us\n", _param_pwm_max_us.get());
		PX4_INFO_RAW("    Ramping: %s\n", _pwm_ramping ? "Yes" : "No");

	} else {
		PX4_INFO_RAW("  Data: NOT AVAILABLE\n");
		PX4_INFO_RAW("  Last Data Time: %lu ms ago\n",
			_last_obstacle_data_time > 0 ? (long unsigned int)((now - _last_obstacle_data_time) / 1000) : 0);
		if (_param_fail_no_data.get() == 1) {
			PX4_INFO_RAW("  Failsafe: ENABLED (will brake on timeout)\n");
		} else {
			PX4_INFO_RAW("  Failsafe: DISABLED (will keep last state)\n");
		}
	}

	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("PERFORMANCE:\n");
	perf_print_counter(_loop_perf);
	perf_print_counter(_state_change_perf);

	PX4_INFO_RAW("═══════════════════════════════════════════════════════════\n");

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
	if (!is_running()) {
		print_usage("not running");
		return 1;
	}

	// 7) "watch" command for live monitoring
	if (!strcmp(argv[0], "watch")) {
		int rate_hz = 5; // Default rate
		int myoptind = 1;
		int ch;
		const char *myoptarg = nullptr;

		// Parse -r <Hz> option
		while ((ch = px4_getopt(argc, argv, "r:", &myoptind, &myoptarg)) != EOF) {
			switch (ch) {
			case 'r':
				rate_hz = (int)strtol(myoptarg, nullptr, 10);
				if (rate_hz < 1) rate_hz = 1;
				if (rate_hz > 20) rate_hz = 20;
				break;

			default:
				return print_usage("unrecognized flag");
			}
		}

		// Watch loop
		hrt_abstime interval_us = 1000000 / rate_hz; // microseconds per cycle
		hrt_abstime next_print = hrt_absolute_time();

		RoverLidarGuard *instance = get_instance();
		if (!instance) {
			PX4_ERR("module not running");
			return 1;
		}

		// Setup stdin polling for exit (Ctrl+C, q, Enter, etc.)
		struct pollfd fds;
		fds.fd = 0; // stdin
		fds.events = POLLIN;

		while (true) {
			hrt_abstime now = hrt_absolute_time();

			// Check for user input (Ctrl+C, q, Enter, ESC, etc.)
			int poll_ret = poll(&fds, 1, 0);
			if (poll_ret > 0) {
				char c;
				if (read(0, &c, 1) > 0) {
					// Exit on Ctrl+C (0x03), ESC (0x1b), q, Q, Enter, or Return
					if (c == 0x03 || c == 0x1b || c == 'q' || c == 'Q' || c == '\n' || c == '\r') {
						break;
					}
				}
			}

			if (now >= next_print) {
				// Print compact status line
				const char *state_names[] = {
					"DISABLED", "IDLE", "CRUISE", "OBSTACLE_DETECT",
					"TURN_LEFT", "TURN_RIGHT", "FORWARD_CLEAR", "RETURN_CENTER",
					"EMERGENCY_STOP", "?", "DRIVE", "BRAKE", "AVOID"
				};
				obstacle_distance_s obstacle_data;
				bool has_data = instance->_obstacle_distance_sub.copy(&obstacle_data);
				uint16_t center_dist = 0;
				int center_bin = -1;

				if (has_data && obstacle_data.increment > 0.0f) {
					center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
					if (center_bin >= 0 && center_bin < 72) {
						center_dist = obstacle_data.distances[center_bin];
					}
				}

				PX4_INFO_RAW("RLG: [%s] PWM:%d/%d | Brake:%s | Center:%dcm@bin%d | Quality:%d\n",
					     state_names[(int)instance->_state],
					     instance->_current_pwm, instance->_target_pwm,
					     instance->_gpio_brake == RLG_BRAKE_ACTIVE ? "ON" : "OFF",
					     center_dist, center_bin,
					     instance->_last_data_quality);

				next_print = now + interval_us;
			}

			px4_usleep(10000); // Sleep 10ms
		}

		return 0;
	}

	return print_usage("unknown command");
}

// =============================================================================
// AUTONOMOUS CONTROL IMPLEMENTATION
// =============================================================================

void RoverLidarGuard::SteeringController::init(float max_angle_deg, float deadband_deg, float min_duty_ms)
{
	_max_angle = max_angle_deg;
	_deadband = deadband_deg;
	_min_duty_time = min_duty_ms;
	_target_angle = 0.0f;
	_at_target = false;
	_last_command_time = 0;
}

void RoverLidarGuard::SteeringController::set_target_angle(float angle_deg)
{
	// Constrain to ±max_angle
	_target_angle = math::constrain(angle_deg, -_max_angle, _max_angle);
	_at_target = false;
}

void RoverLidarGuard::SteeringController::update(float current_angle_deg, float dt, bool &aux1_enable, bool &aux4_direction)
{
	// Calculate error
	float error = _target_angle - current_angle_deg;

	// Check if within deadband
	if (fabsf(error) < _deadband) {
		// At target - stop motor
		aux1_enable = false;  // AUX1 HIGH = motor disable
		_at_target = true;
		return;
	}

	// Not at target - command motor
	hrt_abstime now = hrt_absolute_time();

	// Minimum duty time check (prevent jitter)
	if (_last_command_time > 0) {
		hrt_abstime elapsed_ms = (now - _last_command_time) / 1000;
		if (elapsed_ms < _min_duty_time) {
			// Keep previous command
			return;
		}
	}

	// Set direction based on error
	aux1_enable = true;  // AUX1 LOW = motor enable
	if (error > 0) {
		// Need to turn left (increase angle)
		aux4_direction = true;  // AUX4 HIGH = left
	} else {
		// Need to turn right (decrease angle)
		aux4_direction = false;  // AUX4 LOW = right
	}

	_last_command_time = now;
	_at_target = false;
}

void RoverLidarGuard::set_front_motor_gpio(bool enable, bool direction)
{
	// Set front motor GPIO control
	// AUX1: enable (LOW=enable, HIGH=disable)
	// AUX4: direction (HIGH=left, LOW=right)
	set_gpio_output(RLG_GPIO_AUX1_MOVEMENT, enable ? RLG_MOVEMENT_ACTIVE : RLG_MOVEMENT_INACTIVE);
	set_gpio_output(RLG_GPIO_AUX4_STEER, direction ? RLG_STEER_LEFT : RLG_STEER_RIGHT);
}

void RoverLidarGuard::set_rear_motor_speed_control(float target_speed_m_s, float current_speed_m_s)
{
	// PID speed control for rear motor
	hrt_abstime now = hrt_absolute_time();
	float dt = (_speed_pid_last_time == 0) ? 0.02f : (float)(now - _speed_pid_last_time) / 1e6f;
	_speed_pid_last_time = now;

	// Calculate error
	float error = target_speed_m_s - current_speed_m_s;

	// PID terms
	float p_term = error * _param_speed_kp.get();

	// Integral (with anti-windup)
	_speed_pid_integral += error * dt;
	_speed_pid_integral = math::constrain(_speed_pid_integral, -10.0f, 10.0f);
	float i_term = _speed_pid_integral * _param_speed_ki.get();

	// Derivative
	float d_term = 0.0f;
	if (dt > 0.001f) {
		d_term = ((error - _speed_pid_last_error) / dt) * _param_speed_kd.get();
	}
	_speed_pid_last_error = error;

	// Total PID output (PWM offset)
	float pid_output = p_term + i_term + d_term;

	// Base PWM for target speed (feedforward)
	float speed_ratio = math::constrain(target_speed_m_s / 1.0f, 0.0f, 1.0f);  // Assume 1.0 m/s = max
	float pwm_range = _param_rear_max_pwm.get() - _param_rear_min_pwm.get();
	float base_pwm = _param_rear_min_pwm.get() + (speed_ratio * pwm_range);

	// Final PWM = base + PID correction
	uint16_t pwm_us = (uint16_t)math::constrain(base_pwm + pid_output,
		(float)_param_rear_min_pwm.get(),
		(float)_param_rear_max_pwm.get());

	// Set rear motor PWM (MAIN6)
	pwm_us = math::constrain(pwm_us, (uint16_t)800, (uint16_t)2000);
	up_pwm_servo_set(RLG_PWM_CHANNEL_MAIN6, pwm_us);
	up_pwm_update(1 << RLG_PWM_CHANNEL_MAIN6);
}

RoverLidarGuard::ManeuverType RoverLidarGuard::analyze_obstacle_maneuver(const obstacle_distance_s &obstacle_data)
{
	// Analyze obstacle data to determine maneuver type for AUTONOMOUS mode
	// Uses ARV_* parameters (not RLG_* which are for legacy mode)
	// Sectors: 0=far left, 1=left, 2=center-left, 3=center-right, 4=right, 5=far right

	bool has_data = (obstacle_data.timestamp != 0) && (obstacle_data.increment > 0.0f);
	if (!has_data) {
		return ManeuverType::NONE; // No data, no maneuver
	}

	// Calculate sector indices (assuming 5° bins)
	int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
	int left_bin = center_bin - 6;   // ~30 degrees left (6 bins × 5°)
	int right_bin = center_bin + 6;  // ~30 degrees right

	// Get distances (convert UINT16_MAX to high value for comparison)
	uint16_t center_dist = obstacle_data.distances[center_bin];
	uint16_t left_dist = (left_bin >= 0 && left_bin < 72) ? obstacle_data.distances[left_bin] : UINT16_MAX;
	uint16_t right_dist = (right_bin >= 0 && right_bin < 72) ? obstacle_data.distances[right_bin] : UINT16_MAX;

	// Convert UINT16_MAX to max_distance for cleaner logic
	if (center_dist == UINT16_MAX) center_dist = obstacle_data.max_distance;
	if (left_dist == UINT16_MAX) left_dist = obstacle_data.max_distance;
	if (right_dist == UINT16_MAX) right_dist = obstacle_data.max_distance;

	// Use AUTONOMOUS mode parameters (ARV_* family)
	uint16_t safe_dist_cm = (uint16_t)_param_safe_dist.get();   // ARV_SAFE_DIST (default 120cm)
	uint16_t side_dist_cm = (uint16_t)_param_side_dist.get();   // ARV_SIDE_DIST (default 80cm)

	// Store for state machine use
	_obstacle_ahead = (center_dist < safe_dist_cm);
	_left_clear = (left_dist > side_dist_cm);
	_right_clear = (right_dist > side_dist_cm);
	_left_avg_dist = left_dist;
	_right_avg_dist = right_dist;
	_left_wider = (left_dist > right_dist);

	// Decision logic
	if (!_obstacle_ahead) {
		return ManeuverType::NONE; // Path clear
	}

	// Obstacle ahead - decide turn direction
	if (_left_clear && !_right_clear) {
		return ManeuverType::TURN_LEFT;
	} else if (_right_clear && !_left_clear) {
		return ManeuverType::TURN_RIGHT;
	} else if (_left_clear && _right_clear) {
		// Both sides clear - choose wider side
		return _left_wider ? ManeuverType::TURN_LEFT : ManeuverType::TURN_RIGHT;
	} else {
		// Both sides blocked - try turning towards wider side if any clearance
		if (_left_avg_dist > 50 || _right_avg_dist > 50) {
			return _left_wider ? ManeuverType::TURN_LEFT : ManeuverType::TURN_RIGHT;
		}
		return ManeuverType::STUCK; // Completely blocked
	}
}

void RoverLidarGuard::execute_maneuver(ManeuverType type)
{
	_current_maneuver = type;

	switch (type) {
	case ManeuverType::NONE:
		// No maneuver - cruise straight
		_steering_controller.set_target_angle(0.0f);
		_target_speed = _param_cruise_speed.get();
		break;

	case ManeuverType::TURN_LEFT:
		// Turn left at maneuver angle (negative for left)
		_steering_controller.set_target_angle(-_param_maneuver_angle.get());
		_target_speed = _param_maneuver_speed.get();
		break;

	case ManeuverType::TURN_RIGHT:
		// Turn right at maneuver angle (positive for right)
		_steering_controller.set_target_angle(_param_maneuver_angle.get());
		_target_speed = _param_maneuver_speed.get();
		break;

	case ManeuverType::REVERSE_AND_TURN:
		// TODO: Implement reverse logic if needed
		_target_speed = 0.0f;
		break;

	case ManeuverType::STUCK:
		// Stop
		_target_speed = 0.0f;
		_steering_controller.set_target_angle(0.0f);
		break;
	}
}

void RoverLidarGuard::update_autonomous_state_machine()
{
	// AUTONOMOUS MODE: Full navigation with encoder feedback and steering
	// This function is ONLY called when ARV_AUTO_MODE=1
	// Uses ARV_* parameters (not RLG_* which are for legacy mode)

	hrt_abstime now = hrt_absolute_time();

	// Read wheel_encoders data
	wheel_encoders_s wheel_data;
	if (_wheel_encoders_sub.copy(&wheel_data)) {
		_current_steering_angle = math::degrees(wheel_data.wheel_angle[1]); // Front wheel angle
		_current_speed = wheel_data.wheel_speed_m_s[0]; // Rear wheel speed
		_total_distance = wheel_data.distance_m[0]; // Total distance

		// Safety: Check steering angle limits (±max_steer)
		if (fabsf(_current_steering_angle) > _param_max_steer.get()) {
			PX4_WARN("ARV: Steering angle (%.1f°) exceeded limit (±%.1f°)!",
				(double)_current_steering_angle, (double)_param_max_steer.get());
			// Force stop steering motor
			set_front_motor_gpio(false, false);
			// Set target to current (stop trying to move)
			_steering_controller.set_target_angle(_current_steering_angle);
		}
	}

	// Read obstacle_distance data
	obstacle_distance_s obstacle_data;
	bool obstacle_updated = _obstacle_distance_sub.copy(&obstacle_data);

	// Analyze obstacles and determine maneuver (uses ARV_SAFE_DIST, ARV_SIDE_DIST)
	ManeuverType maneuver = ManeuverType::NONE;
	if (obstacle_updated) {
		maneuver = analyze_obstacle_maneuver(obstacle_data);
	}

	// State machine transitions
	switch (_state) {
	case RLGState::DISABLED:
		// Check if armed
		if (_armed) {
			_state = RLGState::IDLE;
			_state_change_time = now;
			PX4_INFO("ARV: DISABLED -> IDLE");
		}
		break;

	case RLGState::IDLE:
		// Wait for start command or auto-start
		if (!_armed) {
			_state = RLGState::DISABLED;
			_state_change_time = now;
			PX4_INFO("ARV: IDLE -> DISABLED");
		} else {
			// Auto-start cruise
			_state = RLGState::CRUISE;
			_state_change_time = now;
			_steering_controller.set_target_angle(0.0f);
			PX4_INFO("ARV: IDLE -> CRUISE");
		}
		break;

	case RLGState::CRUISE:
		// Normal cruise - check for obstacles
		if (!_armed) {
			_state = RLGState::EMERGENCY_STOP;
			_state_change_time = now;
			PX4_INFO("ARV: CRUISE -> EMERGENCY_STOP (disarmed)");
		} else if (maneuver != ManeuverType::NONE) {
			// Obstacle detected
			_state = RLGState::OBSTACLE_DETECT;
			_state_change_time = now;
			_maneuver_start_time = now;
			PX4_INFO("ARV: CRUISE -> OBSTACLE_DETECT");
		} else {
			// Continue cruise
			execute_maneuver(ManeuverType::NONE);
		}
		break;

	case RLGState::OBSTACLE_DETECT:
		// Analyze and decide maneuver
		if (maneuver == ManeuverType::STUCK) {
			_state = RLGState::EMERGENCY_STOP;
			_state_change_time = now;
			PX4_INFO("ARV: OBSTACLE_DETECT -> EMERGENCY_STOP (stuck)");
		} else if (maneuver == ManeuverType::TURN_LEFT) {
			_state = RLGState::TURN_LEFT;
			_state_change_time = now;
			_maneuver_start_time = now;
			PX4_INFO("ARV: OBSTACLE_DETECT -> TURN_LEFT");
		} else if (maneuver == ManeuverType::TURN_RIGHT) {
			_state = RLGState::TURN_RIGHT;
			_state_change_time = now;
			_maneuver_start_time = now;
			PX4_INFO("ARV: OBSTACLE_DETECT -> TURN_RIGHT");
		} else if (maneuver == ManeuverType::NONE) {
			// Obstacle cleared - return to cruise
			_state = RLGState::CRUISE;
			_state_change_time = now;
			PX4_INFO("ARV: OBSTACLE_DETECT -> CRUISE (clear)");
		}
		break;

	case RLGState::TURN_LEFT:
	case RLGState::TURN_RIGHT:
		// Execute turn maneuver
		execute_maneuver(maneuver);

		// Check if steering angle reached AND obstacle cleared
		if (_steering_controller.is_at_target() || !_obstacle_ahead) {
			// Turn complete or obstacle cleared
			_state = RLGState::FORWARD_CLEAR;
			_state_change_time = now;
			_maneuver_start_time = now;
			PX4_INFO("ARV: TURN -> FORWARD_CLEAR");
		}
		break;

	case RLGState::FORWARD_CLEAR:
		// Move forward after turn
		_target_speed = _param_bypass_speed.get();
		_steering_controller.set_target_angle(0.0f); // Gradually return to center

		hrt_abstime forward_duration = now - _maneuver_start_time;
		if (forward_duration > 1_s) {
			// Return to center steering
			_state = RLGState::RETURN_CENTER;
			_state_change_time = now;
			_maneuver_start_time = now;
			PX4_INFO("ARV: FORWARD_CLEAR -> RETURN_CENTER");
		}
		break;

	case RLGState::RETURN_CENTER:
		// Gradually return steering to center
		_target_speed = _param_cruise_speed.get();
		_steering_controller.set_target_angle(0.0f);

		// Check if centered (encoder-based)
		if (_steering_controller.is_at_target() && fabsf(_current_steering_angle) < _param_steer_deadband.get()) {
			_state = RLGState::CRUISE;
			_state_change_time = now;
			PX4_INFO("ARV: RETURN_CENTER -> CRUISE");
		}
		break;

	case RLGState::EMERGENCY_STOP:
		// Stop all motors
		_target_speed = 0.0f;
		_steering_controller.set_target_angle(0.0f);

		// Can only exit by re-arming or reset
		if (_armed && maneuver == ManeuverType::NONE) {
			_state = RLGState::IDLE;
			_state_change_time = now;
			PX4_INFO("ARV: EMERGENCY_STOP -> IDLE");
		}
		break;

	default:
		break;
	}

	// Update steering controller (GPIO-based encoder feedback)
	float dt = 0.02f; // Assume ~50Hz for now
	bool aux1_enable = false;
	bool aux4_direction = false;
	_steering_controller.update(_current_steering_angle, dt, aux1_enable, aux4_direction);
	set_front_motor_gpio(aux1_enable, aux4_direction);

	// Update rear motor speed control (PID-based)
	set_rear_motor_speed_control(_target_speed, _current_speed);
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
	PRINT_MODULE_USAGE_COMMAND_DESCR("watch", "Live monitoring (Ctrl+C, q, Enter, or ESC to exit)");
	PRINT_MODULE_USAGE_PARAM_INT('r', 5, 1, 20, "Watch rate (Hz)", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int rover_lidar_guard_main(int argc, char *argv[])
{
	return RoverLidarGuard::main(argc, argv);
}

