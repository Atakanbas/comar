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
 * @file dir_out.h
 *
 * Direction Output Module - Header file
 *
 * This module converts RC input to PWM direction output.
 * It reads RC channels (RC1=steer, RC2=throttle, RC5=gear, RC_MAP_AUX2=brake)
 * and outputs MAIN6 PWM (motor speed) and AUX GPIO pins (direction, brake, steer).
 */

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/posix.h>

#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/parameter_update.h>

#include <drivers/drv_hrt.h>
#include <drivers/drv_pwm_output.h>
#include <px4_arch/io_timer.h>

#include <lib/perf/perf_counter.h>

using namespace time_literals;

extern "C" __EXPORT int dir_out_main(int argc, char *argv[]);

/**
 * @brief Direction Output Module
 *
 * Converts RC input to PWM direction output for ground rovers.
 */
class DirOut : public ModuleBase<DirOut>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	DirOut();
	~DirOut() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::print_status() */
	int print_status() override;

	/**
	 * Initialize the module
	 * @return true on success, false on failure
	 */
	bool init();

private:
	/**
	 * Main run function - called periodically by ScheduledWorkItem
	 */
	void Run() override;

	/**
	 * Initialize hardware (PWM and GPIO)
	 * @return true on success, false on failure
	 */
	bool hw_init();

	/**
	 * Update parameters
	 */
	void parameters_update();

	/**
	 * Process RC input and update outputs
	 * @param input_rc RC input data
	 */
	void process_rc_input(const input_rc_s &input_rc);

	/**
	 * Get RC channel value
	 * @param input_rc RC input data
	 * @param channel_index Channel index (0-based)
	 * @param default_value Default value if channel not available
	 * @return Channel value in microseconds (1000-2000)
	 */
	uint16_t get_rc_channel(const input_rc_s &input_rc, int channel_index, uint16_t default_value);

	/**
	 * Set PWM output value
	 * @param pwm_us PWM value in microseconds (800-2000)
	 */
	void set_pwm_output(uint16_t pwm_us);

	/**
	 * Set GPIO pin state
	 * @param gpio_pin GPIO pin definition
	 * @param value GPIO value (0 or 1)
	 */
	void set_gpio_output(uint32_t gpio_pin, bool value);

	// Gear states
	enum class GearState : uint8_t {
		NEUTRAL = 0,
		FORWARD = 1,
		REVERSE = 2
	};

	// Current state
	GearState _gear_state{GearState::NEUTRAL};
	hrt_abstime _gear_change_time{0};
	hrt_abstime _direction_change_time{0};
	hrt_abstime _steer_change_time{0};

	// PWM control
	uint16_t _current_pwm{800};

	// GPIO states
	bool _gpio_movement{false};      // AUX1: Movement flag
	bool _gpio_brake{false};         // AUX2: Brake control
	bool _gpio_direction{false};     // AUX3: Direction control
	bool _gpio_steer{false};         // AUX4: Steer direction

	// Hardware initialization flags
	bool _pwm_initialized{false};
	bool _gpio_initialized{false};

	// Last RC values
	uint16_t _last_rc_values[input_rc_s::RC_INPUT_MAX_CHANNELS] {};
	hrt_abstime _last_rc_time{0};

	// Subscriptions
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Performance counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _rc_lost_perf{perf_alloc(PC_COUNT, MODULE_NAME": rc_lost")};

	// Parameters
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::DIR_RC_MAP_THR>) _param_rc_map_thr,
		(ParamInt<px4::params::DIR_OUT_BUS>) _param_out_bus,
		(ParamInt<px4::params::DIR_OUT_CH>) _param_out_ch,
		(ParamInt<px4::params::DIR_DB_US>) _param_db_us,
		(ParamInt<px4::params::DIR_HIGH_PWM>) _param_high_pwm,
		(ParamInt<px4::params::DIR_LOW_PWM>) _param_low_pwm,
		(ParamInt<px4::params::DIR_SW_DELAY>) _param_sw_delay,
		(ParamInt<px4::params::DIR_POLARITY>) _param_polarity,
		(ParamInt<px4::params::SDIR_RC_MAP>) _param_sdir_rc_map,
		(ParamInt<px4::params::SDIR_OUT_BUS>) _param_sdir_out_bus,
		(ParamInt<px4::params::SDIR_OUT_CH>) _param_sdir_out_ch,
		(ParamInt<px4::params::SDIR_DB_US>) _param_sdir_db_us,
		(ParamInt<px4::params::SDIR_HIGH_PWM>) _param_sdir_high_pwm,
		(ParamInt<px4::params::SDIR_LOW_PWM>) _param_sdir_low_pwm,
		(ParamInt<px4::params::SDIR_SW_DELAY>) _param_sdir_sw_delay,
		(ParamInt<px4::params::SDIR_POLARITY>) _param_sdir_polarity
	)
};

