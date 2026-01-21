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
 * @file encoder_reader.h
 * @brief Encoder reader module that reads PWM input from AUX5 and converts to wheel encoder data
 */

#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>

#include <uORB/Publication.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/wheel_encoders.h>
#include <uORB/topics/parameter_update.h>
// Note: encoder_status.h will be available after first build
// For now, encoder_status publishing is commented out
#include <px4_arch/io_timer.h>

using namespace time_literals;

extern "C" __EXPORT int encoder_reader_main(int argc, char *argv[]);

class EncoderReader : public ModuleBase<EncoderReader>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	EncoderReader();
	~EncoderReader() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** Monitor mode - continuously print status */
	static int monitor();

	/** Calibrate PPR - measure counts over 1 full rotation */
	static int calibrate();

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

	// GPIO interrupt callback
	static int gpio_interrupt_callback(int irq, void *context, void *arg);

private:
	void Run() override;
	void configure_gpio_events(int32_t quad_mode);

	// GPIO pin configuration
	// AUX5 = PD13 (A channel - interrupt for quadrature)
	// AUX6 = PD14 (B channel - interrupt for quadrature)
	// AUX7 = PH6 (Optional: FR signal from motor controller for direction)
	static constexpr uint32_t GPIO_ENC_A = (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | GPIO_PORTD | GPIO_PIN13);
	static constexpr uint32_t GPIO_ENC_B = (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | GPIO_PORTD | GPIO_PIN14); // Now also has interrupt
	static constexpr uint32_t GPIO_MOTOR_FR = (GPIO_INPUT | GPIO_PULLUP | GPIO_PORTH | GPIO_PIN6); // Optional: FR signal from motor controller

	// Helper function for stable GPIO read (majority vote)
	static bool stable_gpio_read(uint32_t gpio, int samples = 3);

	// Publications
	uORB::Publication<wheel_encoders_s> _wheel_encoders_pub{ORB_ID(wheel_encoders)};
	// uORB::Publication<encoder_status_s> _encoder_status_pub{ORB_ID(encoder_status)}; // Will be enabled after first build

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Performance counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};
	perf_counter_t _interrupt_perf{perf_alloc(PC_COUNT, MODULE_NAME": interrupts")};

	// Parameters
	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::ENC_PPR>) _param_ppr,              /**< Encoder pulses per revolution */
		(ParamInt<px4::params::ENC_DIR>) _param_dir,                /**< Direction multiplier (+1 or -1) */
		(ParamInt<px4::params::ENC_TIMEOUT_MS>) _param_timeout_ms,  /**< Timeout for zero speed (ms) */
		(ParamInt<px4::params::ENC_WHEEL_INDEX>) _param_wheel_index, /**< Wheel index (0=right, 1=left) */
		(ParamFloat<px4::params::ENC_FILTER_ALPHA>) _param_filter_alpha, /**< EMA filter alpha (0..1) */
		(ParamFloat<px4::params::ENC_GEAR_RATIO>) _param_gear_ratio, /**< Gear ratio (motor to wheel) */
		(ParamFloat<px4::params::ENC_RADIUS_M>) _param_radius_m, /**< Wheel radius (meters) */
		(ParamInt<px4::params::ENC_WRAP_ANGLE>) _param_wrap_angle,   /**< Wrap angle (0=disabled, 1=enabled) */
		(ParamInt<px4::params::ENC_PULSE_MODE>) _param_pulse_mode,   /**< Pulse mode (DEPRECATED) */
		(ParamInt<px4::params::ENC_MIN_EDGE_US>) _param_min_edge_us, /**< Minimum edge interval (us) */
		(ParamInt<px4::params::ENC_QUAD_MODE>) _param_quad_mode,     /**< Quadrature mode (0=x1, 1=x2, 2=x4) */
		(ParamInt<px4::params::ENC_SWAP_AB>) _param_swap_ab,         /**< Swap A and B channels */
		(ParamInt<px4::params::ENC_DIR_INV>) _param_dir_inv,         /**< Invert direction */
		(ParamFloat<px4::params::ENC_RPM_ALPHA>) _param_rpm_alpha,   /**< RPM filter alpha (0..1) */
		(ParamFloat<px4::params::ENC_RPM_MAX>) _param_rpm_max         /**< Maximum RPM clamp */
	)

	// State variables (protected by atomic operations)
	volatile uint64_t _edge_count{0};
	volatile int64_t _signed_edge_count{0}; // Signed edge counter: +1 for forward, -1 for reverse
	volatile int64_t _quadrature_count{0}; // Quadrature count (increments/decrements based on Gray code transitions)
	volatile uint8_t _last_quad_state{0}; // Last quadrature state (2-bit: A<<1|B)
	volatile uint8_t _last_a_state{0};     // Last A state (for x1/x2 modes)
	volatile hrt_abstime _last_edge_time{0};
	volatile hrt_abstime _last_valid_edge_time{0}; // Last valid edge time (after bounce filter)
	volatile hrt_abstime _last_period_us{0};
	volatile uint32_t _error_count{0};
	volatile uint32_t _glitch_count{0}; // Count of glitches (edges too close together)
	volatile uint32_t _invalid_transition_count{0}; // Count of invalid Gray code transitions
	volatile int32_t _current_direction{1}; // Current direction: +1 forward, -1 reverse
	volatile int32_t _direction_change_count{0}; // Count direction changes for debugging
	volatile hrt_abstime _last_direction_change_time{0}; // Last time direction changed
	volatile float _ppr_isr{1024.0f}; // PPR value for ISR (updated in Run())
	volatile float _gear_ratio_isr{100.0f}; // Gear ratio for ISR (updated in Run())
	volatile float _radius_m_isr{0.05f}; // Wheel radius for ISR (updated in Run())
	volatile uint32_t _min_edge_us_isr{50}; // Minimum edge interval for ISR (updated in Run())
	volatile int32_t _quad_mode_isr{2}; // Quadrature mode for ISR (updated in Run())
	volatile int32_t _swap_ab_isr{0}; // Swap A/B for ISR (updated in Run())
	volatile int32_t _dir_inv_isr{0}; // Invert direction for ISR (updated in Run())
	volatile int32_t _dir_param_isr{1}; // ENC_DIR parameter copy for ISR (updated in Run())
	bool _use_motor_fr_signal{false}; // If true, use motor FR signal instead of quadrature B channel

	// Non-volatile state
	hrt_abstime _last_update_time{0};
	hrt_abstime _last_publish_time{0};
	float _filtered_hz{0.0f};
	volatile float _integrated_angle_motor{0.0f}; // Motor integrated angle (rad) - updated in ISR
	volatile float _integrated_angle_wheel{0.0f}; // Wheel integrated angle (rad) - updated in ISR
	volatile float _total_distance_m{0.0f}; // Total distance traveled in meters - updated in ISR
	uint64_t _last_edge_count{0};
	int64_t _last_signed_edge_count{0}; // Last signed edge count for delta calculation
	int64_t _last_quadrature_count{0}; // Last quadrature count for delta calculation

	// RPM sliding window
	struct {
		int64_t counts{0};
		hrt_abstime window_start{0};
		hrt_abstime window_size_us{100000}; // 100ms default
	} _rpm_window;

	float _rpm_filtered{0.0f}; // Filtered RPM value

	// IRQ configuration tracking
	int32_t _configured_quad_mode{-1};

	// PPR auto-calculation from angle
	float _first_calibration_angle{0.0f}; // Angle at first calibration
	float _last_calibration_angle{0.0f};
	uint64_t _first_calibration_edge_count{0}; // Edge count at first calibration
	uint64_t _last_calibration_edge_count{0};
	uint32_t _calibrated_ppr{0};
	uint32_t _calibration_count{0}; // Number of full rotations detected
	hrt_abstime _last_calibration_time{0};
};

