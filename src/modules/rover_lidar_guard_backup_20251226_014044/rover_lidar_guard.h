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
 * @file rover_lidar_guard.h
 *
 * Rover Lidar Guard Module - Header file
 *
 * This module provides lidar-based obstacle avoidance/guard system for ground rovers.
 * It subscribes to obstacle_distance uORB topic (from ROS2 companion computer via DDS),
 * analyzes 6-sector obstacle data (180° FOV), and controls motor PWM and GPIO outputs
 * based on a state machine: DISABLED → DRIVE → BRAKE → AVOID
 */

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/posix.h>

#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/obstacle_distance.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/parameter_update.h>

#include <drivers/drv_hrt.h>
#include <drivers/drv_pwm_output.h>
#include <px4_arch/io_timer.h>

#include "rover_lidar_guard_pins.h"

#include <lib/perf/perf_counter.h>

using namespace time_literals;

extern "C" __EXPORT int rover_lidar_guard_main(int argc, char *argv[]);

/**
 * State machine states
 */
enum class RLGState : uint8_t {
	DISABLED = 0,  // Module disabled, motor stop
	DRIVE = 1,     // Normal driving, motor active
	BRAKE = 2,     // Brake active, motor stop
	AVOID = 3      // Obstacle avoidance mode (if RLG_MODE=1)
};

/**
 * @brief Rover Lidar Guard Module
 *
 * Provides lidar-based obstacle avoidance/guard system for ground rovers.
 */
class RoverLidarGuard : public ModuleBase<RoverLidarGuard>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	RoverLidarGuard();
	~RoverLidarGuard() override;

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
	 * Analyze obstacle data and determine state transitions
	 * @param obstacle_data Obstacle distance data
	 * @return true if obstacle detected in center window
	 */
	bool analyze_obstacles(const obstacle_distance_s &obstacle_data);

	/**
	 * Update state machine
	 * @param center_obstacle_detected True if obstacle detected in center window
	 * @param side_obstacle_detected True if obstacle detected on sides
	 * @param data_valid True if obstacle data is valid
	 * @param obstacle_data Obstacle distance data (for hysteresis check)
	 */
	void update_state_machine(bool center_obstacle_detected, bool side_obstacle_detected, bool data_valid, const obstacle_distance_s &obstacle_data);

	/**
	 * Update PWM and GPIO outputs based on current state
	 */
	void update_outputs();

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

	/**
	 * Get center window bins from obstacle data
	 * @param obstacle_data Obstacle distance data
	 * @param center_bins Output array for center bin distances
	 * @param num_bins Number of valid bins found
	 * @return true if enough valid bins found
	 */
	bool get_center_window_bins(const obstacle_distance_s &obstacle_data, uint16_t center_bins[], int &num_bins);

	/**
	 * Check for side obstacles
	 * @param obstacle_data Obstacle distance data
	 * @return true if side obstacle detected
	 */
	bool check_side_obstacles(const obstacle_distance_s &obstacle_data);

	// State machine
	RLGState _state{RLGState::DISABLED};
	RLGState _prev_state{RLGState::DISABLED};
	hrt_abstime _state_change_time{0};
	hrt_abstime _last_obstacle_data_time{0};

	// PWM control
	uint16_t _current_pwm{800};
	uint16_t _target_pwm{800};
	hrt_abstime _pwm_ramp_start_time{0};
	bool _pwm_ramping{false};

	// GPIO states
	bool _gpio_movement{false};      // AUX1: Movement flag
	bool _gpio_brake{false};         // AUX2: Brake control
	bool _gpio_direction{false};     // AUX3: Direction control
	bool _gpio_steer{false};         // AUX4: Steer direction

	// Hardware initialization flags
	bool _pwm_initialized{false};
	bool _gpio_initialized{false};

	// Subscriptions
	uORB::Subscription _obstacle_distance_sub{ORB_ID(obstacle_distance)};
	uORB::Subscription _actuator_armed_sub{ORB_ID(actuator_armed)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Performance counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _state_change_perf{perf_alloc(PC_COUNT, MODULE_NAME": state_changes")};

	// Parameters
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::RLG_ENABLE>) _param_enable,
		(ParamInt<px4::params::RLG_PWM_DRIVE_US>) _param_pwm_drive_us,
		(ParamInt<px4::params::RLG_PWM_STOP_US>) _param_pwm_stop_us,
		(ParamInt<px4::params::RLG_STOP_CM_CNT>) _param_stop_cm_cnt,
		(ParamInt<px4::params::RLG_CLR_CM_CNT>) _param_clr_cm_cnt,
		(ParamInt<px4::params::RLG_STOP_CM_SIDE>) _param_stop_cm_side,
		(ParamInt<px4::params::RLG_TIMEOUT_MS>) _param_timeout_ms,
		(ParamInt<px4::params::RLG_DEBOUNCE_MS>) _param_debounce_ms,
		(ParamInt<px4::params::RLG_FAIL_NO_DATA>) _param_fail_no_data,
		(ParamInt<px4::params::RLG_DEBUG>) _param_debug,
		(ParamInt<px4::params::RLG_MODE>) _param_mode,
		(ParamInt<px4::params::RLG_BRK_ACT_LVL>) _param_brk_act_lvl,
		(ParamInt<px4::params::RLG_PWM_RAMP_MS>) _param_pwm_ramp_ms,
		(ParamInt<px4::params::RLG_CNTR_HALF_AN>) _param_cntr_half_an,
		(ParamInt<px4::params::RLG_MIN_VAL_BIN>) _param_min_val_bin
	)
};

