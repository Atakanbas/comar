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
 * @file encoder_reader.cpp
 * @brief Encoder reader module with proper quadrature decoding
 */

#include "encoder_reader.h"
#include <inttypes.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <poll.h>
#include <unistd.h>
#include <fcntl.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/px4_config.h> // px4_enter_critical_section
#include <lib/parameters/param.h> // param_find, param_set
#include <math.h> // for fmodf

// Gray code quadrature decode table
// State encoding: (A<<1)|B, where A and B are 0 or 1
// Valid transitions for forward (+1) and reverse (-1):
//  00->01 (+1), 01->11 (+1), 11->10 (+1), 10->00 (+1)
//  Reverse: 00->10 (-1), 10->11 (-1), 11->01 (-1), 01->00 (-1)
// Invalid transitions (e.g., 00->11) = noise, return 0
static const int8_t quadrature_decode_table[4][4] = {
	// From state 0 (00) to: 0(00), 1(01), 2(10), 3(11)
	{0, +1, -1, 0},  // 00 -> 00 (no change), 01 (+1), 10 (-1), 11 (invalid)
	// From state 1 (01) to: 0(00), 1(01), 2(10), 3(11)
	{-1, 0, 0, +1},  // 01 -> 00 (-1), 01 (no change), 10 (invalid), 11 (+1)
	// From state 2 (10) to: 0(00), 1(01), 2(10), 3(11)
	{+1, 0, 0, -1},  // 10 -> 00 (+1), 01 (invalid), 10 (no change), 11 (-1)
	// From state 3 (11) to: 0(00), 1(01), 2(10), 3(11)
	{0, -1, +1, 0}   // 11 -> 00 (invalid), 01 (-1), 10 (+1), 11 (no change)
};

EncoderReader::EncoderReader() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

EncoderReader::~EncoderReader()
{
	// Disable GPIO interrupts
	px4_arch_gpiosetevent(GPIO_ENC_A, false, false, false, nullptr, nullptr);
	px4_arch_gpiosetevent(GPIO_ENC_B, false, false, false, nullptr, nullptr);

	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);
	perf_free(_interrupt_perf);
}

bool EncoderReader::stable_gpio_read(uint32_t gpio, int samples)
{
	// Majority vote: read GPIO multiple times and return most common value
	int high_count = 0;

	for (int i = 0; i < samples; i++) {
		if (px4_arch_gpioread(gpio)) {
			high_count++;
		}
		// Small delay between samples (helps with noisy/floating lines)
		// Busy-wait is OK here: we keep it tiny (2us) and only do a few samples.
		if (i + 1 < samples) {
			px4_udelay(2);
		}
	}

	return (high_count > (samples / 2));
}

void EncoderReader::configure_gpio_events(int32_t quad_mode)
{
	// Disable first (idempotent)
	px4_arch_gpiosetevent(GPIO_ENC_A, false, false, false, nullptr, nullptr);
	px4_arch_gpiosetevent(GPIO_ENC_B, false, false, false, nullptr, nullptr);

	// NOTE: We intentionally support 3 modes:
	// 0: A rising only (x1)     -> A interrupt only, rising
	// 1: A both edges (x2)      -> A interrupt only, rising+falling
	// 2: A+B both edges (x4)    -> A and B interrupts, rising+falling
	int ret_a = 0;
	int ret_b = 0;

	if (quad_mode == 0) {
		ret_a = px4_arch_gpiosetevent(GPIO_ENC_A, true, false, true, gpio_interrupt_callback, this);
		ret_b = 0; // disabled

	} else if (quad_mode == 1) {
		ret_a = px4_arch_gpiosetevent(GPIO_ENC_A, true, true, true, gpio_interrupt_callback, this);
		ret_b = 0; // disabled

	} else { // default: mode 2
		ret_a = px4_arch_gpiosetevent(GPIO_ENC_A, true, true, true, gpio_interrupt_callback, this);
		ret_b = px4_arch_gpiosetevent(GPIO_ENC_B, true, true, true, gpio_interrupt_callback, this);
	}

	if (ret_a != 0 || ret_b != 0) {
		PX4_ERR("GPIO event setup failed (mode=%" PRIi32 "): A=%d, B=%d", quad_mode, ret_a, ret_b);
	}

	_configured_quad_mode = quad_mode;
}

bool EncoderReader::init()
{
	// Ensure we start with up-to-date params before configuring IRQs
	updateParams();

	// Configure GPIO pins as input with pull-up
	// A channel (AUX5/PD13) - interrupt for quadrature
	px4_arch_configgpio(GPIO_ENC_A);
	// B channel (AUX6/PD14) - interrupt for quadrature
	px4_arch_configgpio(GPIO_ENC_B);
	// FR signal (AUX7/PH6) - optional direction detection
	px4_arch_configgpio(GPIO_MOTOR_FR);

	PX4_INFO("Encoder wiring (with MAX3490 differential receiver):");
	PX4_INFO("  MAX3490 #1: A+ (Yellow) and A- (Green) -> A output -> AUX5 (PD13)");
	PX4_INFO("  MAX3490 #2: B+ (Blue) and B- (White) -> B output -> AUX6 (PD14)");
	PX4_INFO("  MAX3490 GND -> GND");
	PX4_INFO("  MAX3490 VCC -> 3.3V or 5V");
	PX4_INFO("  Encoder: A+, A-, B+, B- -> MAX3490 inputs");
	PX4_INFO("  Encoder GND -> GND");
	PX4_INFO("  Encoder VCC -> 12V (with voltage divider if needed)");
	PX4_INFO("");
	PX4_INFO("NOTE: GPIO pins configured with pull-up for MAX3490 TTL/CMOS output");
	PX4_INFO("NOTE: Using quadrature decode (Gray code) for direction detection");
	PX4_INFO("NOTE: encoder_reader QUAD v2 (check monitor header has DELTA_Q)");

	// Configure IRQs based on ENC_QUAD_MODE
	configure_gpio_events(_param_quad_mode.get());

	// Read initial quadrature state
	bool a_state = stable_gpio_read(GPIO_ENC_A, 3);
	bool b_state = stable_gpio_read(GPIO_ENC_B, 3);
	_last_quad_state = (static_cast<uint8_t>(a_state) << 1) | static_cast<uint8_t>(b_state);
	_last_a_state = static_cast<uint8_t>(a_state);

	// Reset all state variables at startup
	_integrated_angle_motor = 0.0f;
	_integrated_angle_wheel = 0.0f;
	_total_distance_m = 0.0f;
	_edge_count = 0;
	_signed_edge_count = 0;
	_quadrature_count = 0;
	_last_edge_time = 0;
	_last_valid_edge_time = 0;
	_last_period_us = 0;
	_filtered_hz = 0.0f;
	_rpm_filtered = 0.0f;
	_last_update_time = 0;
	_last_publish_time = 0;
	_last_edge_count = 0;
	_last_signed_edge_count = 0;
	_last_quadrature_count = 0;
	_current_direction = 1;
	_error_count = 0;
	_glitch_count = 0;
	_invalid_transition_count = 0;
	_direction_change_count = 0;
	_last_direction_change_time = 0;
	_use_motor_fr_signal = false;
	_rpm_window.counts = 0;
	_rpm_window.window_start = 0;
	_rpm_window.window_size_us = 100000; // 100ms

	// Reset calibration (auto-calibration is disabled)
	_first_calibration_angle = 0.0f;
	_last_calibration_angle = 0.0f;
	_first_calibration_edge_count = 0;
	_last_calibration_edge_count = 0;
	_calibrated_ppr = 0;
	_calibration_count = 0;
	_last_calibration_time = 0;

	// Schedule periodic execution at 10ms interval (100 Hz)
	ScheduleOnInterval(10_ms);

	return true;
}

int EncoderReader::gpio_interrupt_callback(int irq, void *context, void *arg)
{
	// MINIMAL ISR - no loops, no delays, no float math
	// All calculations done in Run()

	EncoderReader *instance = static_cast<EncoderReader *>(arg);

	if (instance == nullptr) {
		return PX4_ERROR;
	}

	const hrt_abstime now = hrt_absolute_time();

	// Glitch filter: minimum edge interval
	const hrt_abstime last_valid = instance->_last_valid_edge_time;
	if (last_valid > 0 && (now - last_valid) < instance->_min_edge_us_isr) {
		instance->_glitch_count++;
		return PX4_OK;
	}

	// Direct GPIO read - NO loops, NO delays
	bool a_state = px4_arch_gpioread(GPIO_ENC_A);
	bool b_state = px4_arch_gpioread(GPIO_ENC_B);

	// Apply swap if enabled
	if (instance->_swap_ab_isr) {
		bool temp = a_state;
		a_state = b_state;
		b_state = temp;
	}

	// Direction multiplier (ENC_DIR) + inversion (ENC_DIR_INV)
	int32_t dir_mul = instance->_dir_param_isr;
	dir_mul = (dir_mul < 0) ? -1 : 1; // clamp to +/-1

	if (instance->_dir_inv_isr) {
		dir_mul = -dir_mul;
	}

	const int32_t quad_mode = instance->_quad_mode_isr;
	int8_t delta = 0;

	if (quad_mode == 0) {
		// x1: A rising only (configured), direction fixed by ENC_DIR/ENC_DIR_INV
		delta = static_cast<int8_t>(dir_mul);

	} else if (quad_mode == 1) {
		// x2: A both edges, direction from (A==B) relationship at A edge.
		// With our decode table forward sequence (00->01->11->10->00), at A edges:
		// forward => A==B, reverse => A!=B.
		const int8_t step = (a_state == b_state) ? +1 : -1;
		delta = static_cast<int8_t>(step * dir_mul);

	} else {
		// x4: Full Gray-code decode on A+B both edges
		const uint8_t current_state = (static_cast<uint8_t>(a_state) << 1) | static_cast<uint8_t>(b_state);
		const uint8_t last_state = instance->_last_quad_state;

		delta = quadrature_decode_table[last_state][current_state];

		if (delta == 0) {
			// Invalid transition (noise) or no change
			if (current_state != last_state) {
				instance->_invalid_transition_count++;
			}
			// Resync state
			instance->_last_quad_state = current_state;
			return PX4_OK;
		}

		delta = static_cast<int8_t>(delta * dir_mul);

		// Track last state for x4
		instance->_last_quad_state = current_state;
	}

	// Update counts (integers only - fast)
	instance->_quadrature_count += delta;
	instance->_signed_edge_count += delta;
	instance->_edge_count++;
	instance->_current_direction = (delta > 0) ? 1 : -1;

	// Store period for frequency calculation
	if (last_valid > 0) {
		instance->_last_period_us = static_cast<uint32_t>(now - last_valid);
	}

	// Track last state for x1/x2 as well (debug/resync)
	if (quad_mode != 2) {
		instance->_last_quad_state = (static_cast<uint8_t>(a_state) << 1) | static_cast<uint8_t>(b_state);
		instance->_last_a_state = static_cast<uint8_t>(a_state);
	}
	instance->_last_valid_edge_time = now;
	instance->_last_edge_time = now;

	// Increment perf counter (fast)
	perf_count(instance->_interrupt_perf);

	return PX4_OK;
}

void EncoderReader::Run()
{
	if (should_exit()) {
		px4_arch_gpiosetevent(GPIO_ENC_A, false, false, false, nullptr, nullptr);
		px4_arch_gpiosetevent(GPIO_ENC_B, false, false, false, nullptr, nullptr);
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);
	perf_count(_loop_interval_perf);

	// Check for parameter updates
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}

	const hrt_abstime now = hrt_absolute_time();

	// Update parameter copies for ISR (atomic write)
	_ppr_isr = _param_ppr.get();
	_gear_ratio_isr = _param_gear_ratio.get();
	_radius_m_isr = _param_radius_m.get();
	_min_edge_us_isr = _param_min_edge_us.get();
	_quad_mode_isr = _param_quad_mode.get();
	_swap_ab_isr = _param_swap_ab.get();
	_dir_inv_isr = _param_dir_inv.get();
	_dir_param_isr = _param_dir.get();

	// Reconfigure IRQs if quad mode changed
	if (_configured_quad_mode != _param_quad_mode.get()) {
		PX4_INFO("Reconfig IRQ mode: %" PRIi32 " -> %" PRIi32, _configured_quad_mode, _param_quad_mode.get());
		configure_gpio_events(_param_quad_mode.get());

		// Resync states
		const bool a_state = stable_gpio_read(GPIO_ENC_A, 3);
		const bool b_state = stable_gpio_read(GPIO_ENC_B, 3);
		_last_quad_state = (static_cast<uint8_t>(a_state) << 1) | static_cast<uint8_t>(b_state);
		_last_a_state = static_cast<uint8_t>(a_state);
	}

	// Atomically snapshot ISR-updated state (64-bit reads must be protected)
	hrt_abstime last_valid_edge = 0;
	int64_t current_quad_count = 0;
	int64_t current_signed_edge_count = 0;

	{
		irqstate_t flags = px4_enter_critical_section();
		last_valid_edge = _last_valid_edge_time;
		current_quad_count = _quadrature_count;
		current_signed_edge_count = _signed_edge_count;
		px4_leave_critical_section(flags);
	}

	// Check for timeout
	const int timeout_ms = _param_timeout_ms.get();
	const bool timed_out = (last_valid_edge == 0) || ((now - last_valid_edge) > static_cast<hrt_abstime>(timeout_ms * 1000));

	// Calculate dt (time since last update)
	float dt = 0.0f;
	if (_last_update_time > 0) {
		dt = static_cast<float>(now - _last_update_time) / 1e6f;
	}

	// Calculate delta counts
	const int64_t delta_quad_counts = current_quad_count - _last_quadrature_count;

	// Calculate RPM using sliding window
	const float ppr = _param_ppr.get();
	const int32_t quad_mode = _param_quad_mode.get();
	float multiplier = 1.0f;

	if (quad_mode == 0) {
		multiplier = 1.0f;
	} else if (quad_mode == 1) {
		multiplier = 2.0f;
	} else if (quad_mode == 2) {
		multiplier = 4.0f;
	}

	const float cpr = ppr * multiplier;

	// Update RPM sliding window
	if (_rpm_window.window_start == 0 || (now - _rpm_window.window_start) > _rpm_window.window_size_us) {
		// Reset window
		_rpm_window.window_start = now;
		_rpm_window.counts = 0;
	}

	// Add delta counts to window
	_rpm_window.counts += delta_quad_counts;

	// Calculate RPM from window
	float rpm_raw = 0.0f;
	if (!timed_out && cpr > 0.0f && dt > 1e-6f) {
		const float window_sec = static_cast<float>(now - _rpm_window.window_start) / 1e6f;
		if (window_sec > 0.01f) { // At least 10ms window
			rpm_raw = (static_cast<float>(_rpm_window.counts) / cpr) * (60.0f / window_sec);
		} else {
			// Fallback to instant calculation if window too small
			rpm_raw = (static_cast<float>(delta_quad_counts) / cpr) * (60.0f / dt);
		}

		// Clamp RPM to maximum
		const float rpm_max = _param_rpm_max.get();
		if (rpm_raw > rpm_max) {
			rpm_raw = rpm_max;
		} else if (rpm_raw < -rpm_max) {
			rpm_raw = -rpm_max;
		}
	}

	// Apply EMA filter to RPM
	if (timed_out) {
		_rpm_filtered *= 0.95f;
		if (fabsf(_rpm_filtered) < 0.1f) {
			_rpm_filtered = 0.0f;
		}
	} else {
		const float alpha = _param_rpm_alpha.get();
		_rpm_filtered = alpha * rpm_raw + (1.0f - alpha) * _rpm_filtered;
	}

	// Get gear ratio and radius for calculations
	const float gear_ratio = _param_gear_ratio.get();
	const float radius_m = _param_radius_m.get();

	// ============================================================
	// ANGLE/DISTANCE FROM COUNTS (linear & robust)
	// ============================================================
	if (cpr > 0.0f) {
		const float angle_per_count = 2.0f * M_PI_F / cpr;

		// Absolute angle (unwrapped) directly from count
		_integrated_angle_motor = static_cast<float>(static_cast<double>(current_quad_count) * static_cast<double>(angle_per_count));

		if (gear_ratio > 0.0f) {
			_integrated_angle_wheel = _integrated_angle_motor / gear_ratio;
		}

		// Monotonic distance (always positive): integrate abs(delta counts)
		if (gear_ratio > 0.0f && radius_m > 0.0f && delta_quad_counts != 0) {
			const float delta_angle_wheel = (angle_per_count * static_cast<float>(llabs(delta_quad_counts))) / gear_ratio;
			_total_distance_m += delta_angle_wheel * radius_m;
		}
	}

	// Calculate motor angular velocity from filtered RPM
	float omega_motor = 0.0f;
	if (fabsf(_rpm_filtered) > 1e-6f) {
		omega_motor = (_rpm_filtered / 60.0f) * 2.0f * M_PI_F;
	}
	float omega_wheel = 0.0f;
	float v_m_s = 0.0f;

	if (!timed_out && gear_ratio > 0.0f && radius_m > 0.0f && fabsf(omega_motor) > 1e-6f) {
		omega_wheel = omega_motor / gear_ratio;
		v_m_s = omega_wheel * radius_m;
	}

	// Prepare wheel encoders message
	wheel_encoders_s wheel_encoders{};
	wheel_encoders.timestamp = now;

	// Get wheel index
	const int wheel_index = _param_wheel_index.get();
	const int other_index = (wheel_index == 0) ? 1 : 0;

	// Determine which angle to publish (wrapped or unwrapped)
	float angle_wheel_for_message = _integrated_angle_wheel;
	if (_param_wrap_angle.get() == 1) {
		angle_wheel_for_message = fmodf(_integrated_angle_wheel, 2.0f * M_PI_F);
		if (angle_wheel_for_message < 0.0f) {
			angle_wheel_for_message += 2.0f * M_PI_F;
		}
	}

	if (timed_out) {
		// Timeout: set speed to zero
		wheel_encoders.wheel_speed[wheel_index] = 0.0f;
		wheel_encoders.wheel_angle[wheel_index] = angle_wheel_for_message;
		wheel_encoders.wheel_speed_m_s[wheel_index] = 0.0f;
		wheel_encoders.distance_m[wheel_index] = _total_distance_m;
	} else {
		wheel_encoders.wheel_speed[wheel_index] = omega_wheel;
		wheel_encoders.wheel_angle[wheel_index] = angle_wheel_for_message;
		wheel_encoders.wheel_speed_m_s[wheel_index] = v_m_s;
		wheel_encoders.distance_m[wheel_index] = _total_distance_m;
	}

	// Set other wheel to zero
	wheel_encoders.wheel_speed[other_index] = 0.0f;
	wheel_encoders.wheel_angle[other_index] = 0.0f;
	wheel_encoders.wheel_speed_m_s[other_index] = 0.0f;
	wheel_encoders.distance_m[other_index] = 0.0f;

	// Publish wheel encoders
	_wheel_encoders_pub.publish(wheel_encoders);

	_last_update_time = now;
	_last_quadrature_count = current_quad_count;
	_last_signed_edge_count = current_signed_edge_count;
	_last_publish_time = now;

	perf_end(_loop_perf);
}

int EncoderReader::print_status()
{
	// Read current values (atomic)
	uint64_t edge_count = _edge_count;
	uint32_t period_us = _last_period_us;
	uint32_t error_count = _error_count;
	uint32_t glitch_count = _glitch_count;
	uint32_t invalid_transition_count = _invalid_transition_count;
	hrt_abstime last_valid_edge = _last_valid_edge_time;
	int32_t current_dir_status = _current_direction;
	int64_t quad_count = _quadrature_count;

	// Calculate motor values
	const float ppr = _param_ppr.get();
	const int32_t quad_mode = _param_quad_mode.get();
	float multiplier = 1.0f;

	if (quad_mode == 0) {
		multiplier = 1.0f;
	} else if (quad_mode == 1) {
		multiplier = 2.0f;
	} else if (quad_mode == 2) {
		multiplier = 4.0f;
	}

	const float cpr = ppr * multiplier;

	// Check timeout
	const hrt_abstime now = hrt_absolute_time();
	const int timeout_ms = _param_timeout_ms.get();
	const bool timed_out_status = (last_valid_edge == 0) || ((now - last_valid_edge) > static_cast<hrt_abstime>(timeout_ms * 1000));

	// Calculate wheel values
	const float gear_ratio = _param_gear_ratio.get();
	const float radius_m = _param_radius_m.get();
	float omega_wheel = 0.0f;
	float v_m_s = 0.0f;

	if (!timed_out_status && gear_ratio > 0.0f && radius_m > 0.0f && fabsf(_rpm_filtered) > 1e-6f) {
		const float omega_motor = (_rpm_filtered / 60.0f) * 2.0f * M_PI_F;
		omega_wheel = omega_motor / gear_ratio;
		v_m_s = omega_wheel * radius_m;
	}

	// Convert angles from radians to degrees
	float angle_tot_deg = _integrated_angle_motor * 180.0f / M_PI_F;
	float angle_mod_deg = fmodf(angle_tot_deg, 360.0f);
	if (angle_mod_deg < 0.0f) {
		angle_mod_deg += 360.0f;
	}

	PX4_INFO("Status:");
	PX4_INFO("  Edge count: %" PRIu64, edge_count);
	PX4_INFO("  Quadrature count: %" PRIi64, quad_count);
	PX4_INFO("  Last period: %" PRIu32 " us", period_us);
	PX4_INFO("  RPM (filtered): %.2f", static_cast<double>(_rpm_filtered));
	PX4_INFO("  Current Direction: %" PRIi32, current_dir_status);
	PX4_INFO("");
	PX4_INFO("Motor (encoder on motor shaft):");
	PX4_INFO("  CPR: %.1f (PPR=%.1f, mode=%" PRIi32 ", mult=%.1f)", static_cast<double>(cpr), static_cast<double>(ppr), quad_mode, static_cast<double>(multiplier));
	PX4_INFO("  Angle (total): %.2f deg", static_cast<double>(angle_tot_deg));
	PX4_INFO("  Angle (mod 360): %.2f deg", static_cast<double>(angle_mod_deg));
	PX4_INFO("");
	PX4_INFO("Wheel (after gear ratio):");
	PX4_INFO("  Omega: %.4f rad/s", static_cast<double>(omega_wheel));
	PX4_INFO("  Speed: %.4f m/s", static_cast<double>(v_m_s));
	PX4_INFO("  Angle: %.4f rad (%.2f deg)", static_cast<double>(_integrated_angle_wheel), static_cast<double>(_integrated_angle_wheel * 180.0f / M_PI_F));
	PX4_INFO("  Distance: %.4f m", static_cast<double>(_total_distance_m));
	PX4_INFO("");
	PX4_INFO("Parameters:");
	PX4_INFO("  PPR: %.1f", static_cast<double>(ppr));
	PX4_INFO("  Quad mode: %" PRIi32 " (0=x1, 1=x2, 2=x4)", quad_mode);
	PX4_INFO("  Gear ratio: %.2f", static_cast<double>(gear_ratio));
	PX4_INFO("  Wheel radius: %.3f m", static_cast<double>(radius_m));
	PX4_INFO("  Min edge interval: %" PRIu32 " us", _param_min_edge_us.get());
	PX4_INFO("  Swap A/B: %s", _param_swap_ab.get() ? "ON" : "OFF");
	PX4_INFO("  Invert direction: %s", _param_dir_inv.get() ? "ON" : "OFF");
	PX4_INFO("  Wrap angle: %s", _param_wrap_angle.get() == 1 ? "ON" : "OFF");
	PX4_INFO("");
	PX4_INFO("System:");
	PX4_INFO("  Error count: %" PRIu32, error_count);
	PX4_INFO("  Glitch count: %" PRIu32, glitch_count);
	PX4_INFO("  Invalid transitions: %" PRIu32, invalid_transition_count);
	PX4_INFO("  Direction changes: %" PRIi32, _direction_change_count);
	PX4_INFO("  Timeout: %s", timed_out_status ? "YES" : "NO");

	perf_print_counter(_loop_perf);
	perf_print_counter(_loop_interval_perf);
	perf_print_counter(_interrupt_perf);

	return 0;
}

int EncoderReader::task_spawn(int argc, char *argv[])
{
	EncoderReader *instance = new EncoderReader();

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

int EncoderReader::custom_command(int argc, char *argv[])
{
	if (argc > 0 && !strcmp(argv[0], "monitor")) {
		return monitor();
	}

	if (argc > 0 && !strcmp(argv[0], "calibrate")) {
		return calibrate();
	}

	return print_usage("unknown command");
}

int EncoderReader::monitor()
{
	EncoderReader *instance = EncoderReader::_object.load();

	if (instance == nullptr) {
		PX4_ERR("encoder_reader not running");
		return PX4_ERROR;
	}

	PX4_INFO("Monitoring encoder data (Press Ctrl+C, ESC, 'q' or 'Q' to stop)...");
	PX4_INFO("");

	// Print header
	printf("%-8s %-6s %-12s %-12s %-10s %-8s\n",
	       "TIME", "DIR", "ANGLE_TOT", "ANGLE_MOD", "RPM", "DELTA_Q");
	printf("----------------------------------------------------------------\n");

	// Setup stdin polling for user input
	struct pollfd fds;
	fds.fd = 0; // stdin
	fds.events = POLLIN;

	hrt_abstime last_print = 0;
	const hrt_abstime print_interval = 100_ms; // Print every 100ms

	bool should_exit_monitor = false;
	int64_t last_quad_count_local = 0;
	bool have_last = false;

	while (instance != nullptr && !instance->should_exit() && !should_exit_monitor) {
		// Check for user input (Ctrl+C, ESC, q, Q, etc.)
		int poll_ret = poll(&fds, 1, 0);
		if (poll_ret > 0) {
			char c;
			if (read(0, &c, 1) > 0) {
				// Exit on Ctrl+C (0x03), ESC (0x1b), q, Q, Enter, or Return
				if (c == 0x03 || c == 0x1b || c == 'q' || c == 'Q' || c == '\n' || c == '\r') {
					should_exit_monitor = true;
					break;
				}
			}
		}

		hrt_abstime now = hrt_absolute_time();

		if (now - last_print >= print_interval) {
			// Atomically snapshot values (avoid torn 64-bit reads)
			hrt_abstime last_valid_edge = 0;
			float rpm_filtered = 0.f;
			float integrated_angle_motor = 0.f;
			int64_t quad_count = 0;
			int32_t current_dir = 0;

			{
				irqstate_t flags = px4_enter_critical_section();
				last_valid_edge = instance->_last_valid_edge_time;
				rpm_filtered = instance->_rpm_filtered;
				integrated_angle_motor = instance->_integrated_angle_motor;
				quad_count = instance->_quadrature_count;
				current_dir = instance->_current_direction;
				px4_leave_critical_section(flags);
			}

			// Check timeout
			const int timeout_ms = instance->_param_timeout_ms.get();
			bool timed_out = (last_valid_edge == 0) || ((now - last_valid_edge) > static_cast<hrt_abstime>(timeout_ms * 1000));

			// True delta since last print
			if (!have_last) {
				last_quad_count_local = quad_count;
				have_last = true;
			}

			const int64_t delta_quad = quad_count - last_quad_count_local;

			// If timed out, clear RPM for display
			if (timed_out) {
				rpm_filtered = 0.0f;
			}

			// Convert angle from radians to degrees
			float angle_tot_deg = integrated_angle_motor * 180.0f / M_PI_F;
			float angle_mod_deg = fmodf(angle_tot_deg, 360.0f);
			if (angle_mod_deg < 0.0f) {
				angle_mod_deg += 360.0f;
			}

			// Print data: TIME, DIR, ANGLE_TOT, ANGLE_MOD, RPM, DELTA_Q
			printf("%-8llu %-6" PRIi32 " %-12.2f %-12.2f %-10.2f %-8" PRIi64,
			       (unsigned long long)(now / 1000), // time in ms
			       current_dir, // direction: +1 forward, -1 reverse
			       (double)angle_tot_deg, // total angle in degrees
			       (double)angle_mod_deg, // wrapped angle in degrees (0-360°)
			       (double)rpm_filtered, // filtered RPM
			       (int64_t)delta_quad); // quadrature delta since last print

			// Show status
			if (timed_out) {
				printf(" [TIMEOUT]");
			}

			printf("\n");

			last_quad_count_local = quad_count;
			last_print = now;
		}

		px4_usleep(10_ms); // Small sleep to avoid busy loop
	}

	return PX4_OK;
}

int EncoderReader::calibrate()
{
	EncoderReader *instance = EncoderReader::_object.load();

	if (instance == nullptr) {
		PX4_ERR("encoder_reader not running");
		return PX4_ERROR;
	}

	PX4_INFO("=== PPR Calibration ===");
	PX4_INFO("Instructions:");
	PX4_INFO("1. Rotate the motor shaft EXACTLY 1 full rotation (360 degrees)");
	PX4_INFO("2. You can rotate forward or backward, doesn't matter");
	PX4_INFO("3. Press Enter when you've completed 1 full rotation");
	PX4_INFO("4. The system will calculate PPR from the quadrature counts");
	PX4_INFO("");
	PX4_INFO("Starting calibration in 2 seconds...");
	px4_usleep(2_s);

	// Read initial count (atomic)
	int64_t start_count = 0;
	int32_t quad_mode = instance->_param_quad_mode.get();
	{
		irqstate_t flags = px4_enter_critical_section();
		start_count = instance->_quadrature_count;
		px4_leave_critical_section(flags);
	}

	PX4_INFO("Initial count: %" PRIi64, start_count);
	PX4_INFO("Rotate motor 1 full turn now... (Press Enter when done)");

	// Setup stdin polling
	struct pollfd fds;
	fds.fd = 0; // stdin
	fds.events = POLLIN;

	hrt_abstime last_print = 0;
	const hrt_abstime print_interval = 200_ms; // Print every 200ms

	bool calibration_done = false;
	int64_t last_count = start_count;

	while (!calibration_done && instance != nullptr && !instance->should_exit()) {
		// Check for Enter key
		int poll_ret = poll(&fds, 1, 0);
		if (poll_ret > 0) {
			char c;
			if (read(0, &c, 1) > 0) {
				if (c == '\n' || c == '\r') {
					calibration_done = true;
					break;
				}
			}
		}

		hrt_abstime now = hrt_absolute_time();

		if (now - last_print >= print_interval) {
			// Read current count (atomic)
			int64_t current_count = 0;
			{
				irqstate_t flags = px4_enter_critical_section();
				current_count = instance->_quadrature_count;
				px4_leave_critical_section(flags);
			}

			const int64_t delta_count = current_count - start_count;
			const int64_t delta_since_last = current_count - last_count;

			PX4_INFO("Count: %" PRIi64 " | Delta from start: %" PRIi64 " | Delta since last: %" PRIi64,
			         current_count, delta_count, delta_since_last);

			last_count = current_count;
			last_print = now;
		}

		px4_usleep(10_ms);
	}

	if (!calibration_done) {
		PX4_ERR("Calibration cancelled");
		return PX4_ERROR;
	}

	// Read final count (atomic)
	int64_t end_count = 0;
	{
		irqstate_t flags = px4_enter_critical_section();
		end_count = instance->_quadrature_count;
		px4_leave_critical_section(flags);
	}

	const int64_t total_counts = end_count - start_count;
	const int64_t abs_counts = (total_counts < 0) ? -total_counts : total_counts;

	PX4_INFO("");
	PX4_INFO("Calibration complete!");
	PX4_INFO("  Start count: %" PRIi64, start_count);
	PX4_INFO("  End count: %" PRIi64, end_count);
	PX4_INFO("  Total counts: %" PRIi64, total_counts);
	PX4_INFO("  Absolute counts: %" PRIi64, abs_counts);

	if (abs_counts < 10) {
		PX4_ERR("Too few counts detected (%" PRIi64 "). Did you rotate the motor?", abs_counts);
		return PX4_ERROR;
	}

	// Calculate multiplier based on quad mode
	float multiplier = 1.0f;
	if (quad_mode == 1) {
		multiplier = 2.0f;
	} else if (quad_mode == 2) {
		multiplier = 4.0f;
	}

	// PPR = absolute_counts / multiplier
	// (because we're counting quadrature edges, not raw encoder pulses)
	const float calculated_ppr = static_cast<float>(abs_counts) / multiplier;

	PX4_INFO("  Quad mode: %" PRIi32 " (multiplier: %.1f)", quad_mode, static_cast<double>(multiplier));
	PX4_INFO("  Calculated PPR: %.1f", static_cast<double>(calculated_ppr));

	if (calculated_ppr < 1.0f || calculated_ppr > 100000.0f) {
		PX4_ERR("Calculated PPR (%.1f) seems invalid. Check your rotation.", static_cast<double>(calculated_ppr));
		return PX4_ERROR;
	}

	// Update parameter
	param_t ppr_param = param_find("ENC_PPR");
	if (ppr_param != PARAM_INVALID) {
		float ppr_value = calculated_ppr;
		int ret = param_set(ppr_param, &ppr_value);
		if (ret == PX4_OK) {
			PX4_INFO("  PPR parameter updated to %.1f", static_cast<double>(calculated_ppr));
			PX4_INFO("  Run 'param save' to make it permanent");
		} else {
			PX4_ERR("Failed to update ENC_PPR parameter: %d", ret);
			return PX4_ERROR;
		}
	} else {
		PX4_ERR("ENC_PPR parameter not found");
		return PX4_ERROR;
	}

	PX4_INFO("");
	PX4_INFO("Calibration successful! PPR = %.1f", static_cast<double>(calculated_ppr));
	PX4_INFO("Note: If you rotated more or less than 1 turn, the PPR will be incorrect.");
	PX4_INFO("      For best accuracy, rotate exactly 1 full rotation.");

	return PX4_OK;
}

int EncoderReader::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Encoder reader module that reads quadrature encoder signals from AUX5 (A channel) and AUX6 (B channel)
and converts them to wheel encoder data using proper Gray code quadrature decoding.

### Implementation
- Uses GPIO interrupts on both A and B channels for 4x resolution
- Implements Gray code transition table for robust direction detection
- Stable GPIO read with majority vote to filter noise
- Sliding window RPM calculation for smooth output
- Configurable glitch filtering and direction inversion

### Examples
$ encoder_reader start
$ encoder_reader status
$ encoder_reader monitor
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("encoder_reader", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("status", "Print status information");
	PRINT_MODULE_USAGE_COMMAND_DESCR("monitor", "Monitor encoder data continuously");
	PRINT_MODULE_USAGE_COMMAND_DESCR("calibrate", "Calibrate PPR by rotating motor 1 full turn");

	return 0;
}

extern "C" __EXPORT int encoder_reader_main(int argc, char *argv[])
{
	return EncoderReader::main(argc, argv);
}
